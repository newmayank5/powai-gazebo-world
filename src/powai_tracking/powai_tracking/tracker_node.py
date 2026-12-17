"""TAKEOFF -> SEARCH -> TRACK -> RENDEZVOUS. Publishes /uav/cmd_vel and /uav/tracker_state."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from . import control, detectors, predictors


class Tracker(Node):
    def __init__(self):
        super().__init__('tracker')
        param = lambda n, d: self.declare_parameter(n, d).value
        model_path = param('model_path', '')
        self.detector = detectors.load(param('detector', 'color'), detectors.BUILTIN, model_path)
        self.predictor = detectors.load(param('predictor', 'velocity'), predictors.BUILTIN,
                                        param('predictor_model_path', ''))
        self.altitude = param('search_altitude', 65.0)
        self.standoff = param('standoff', 6.0)
        self.lead = param('lead_time', 0.3)

        self.position = self.depth = self.intrinsics = None
        self.yaw = 0.0
        self.rotation = np.eye(3)
        self.last_seen = None
        self.airborne = False
        self.state = ''

        self.cmd_pub = self.create_publisher(Twist, '/uav/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/uav/tracker_state', 10)
        sub = lambda t, n, cb: self.create_subscription(t, n, cb, qos_profile_sensor_data)
        sub(Odometry, '/uav/odometry', self.on_odometry)
        sub(CameraInfo, '/uav/camera/camera_info', self.on_info)
        sub(Image, '/uav/depth/image', self.on_depth)
        sub(Image, '/uav/camera/image', self.on_image)
        self.create_timer(0.05, self.control_step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.position = np.array([p.x, p.y, p.z])
        self.rotation = control.rotation_matrix(q.w, q.x, q.y, q.z)
        self.yaw = math.atan2(self.rotation[1, 0], self.rotation[0, 0])

    def on_info(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg):
        self.depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def on_image(self, msg):
        if self.depth is None or self.intrinsics is None or self.position is None:
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        found = self.detector.detect(rgb)
        if not found:
            return
        body = control.target_in_body(found[0], self.depth, *self.intrinsics)
        if body is None:
            return
        self.last_seen = self.now()
        self.predictor.update(self.last_seen,
                              control.body_to_world(body, self.position, self.rotation))

    def control_step(self):
        if self.position is None:
            return
        cmd = Twist()
        climb = float(np.clip(self.altitude - self.position[2], -3.0, 4.0))
        self.airborne = self.airborne or abs(self.altitude - self.position[2]) < 1.0
        if not self.airborne:
            state, cmd.linear.z = 'TAKEOFF', climb
        elif self.last_seen is None or self.now() - self.last_seen > 2.0:
            state, cmd.linear.z, cmd.angular.z = 'SEARCH', climb, 0.5
        else:
            goal = self.predictor.predict(self.now() - self.last_seen + self.lead)
            v, yaw_rate = control.follow_command(
                goal, self.predictor.velocity(), self.position, self.yaw, self.standoff)
            cmd.linear.x, cmd.linear.y, cmd.linear.z = (float(a) for a in v)
            cmd.angular.z = yaw_rate
            gap = np.linalg.norm(goal - self.position)
            state = 'RENDEZVOUS' if abs(gap - self.standoff) < 1.5 else 'TRACK'
        if state != self.state:
            self.state = state
            self.get_logger().info(f'state: {state}')
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=state))


def main():
    rclpy.init()
    try:
        rclpy.spin(Tracker())
    except KeyboardInterrupt:
        pass
