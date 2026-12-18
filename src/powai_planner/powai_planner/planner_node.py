"""TAKEOFF -> SEARCH -> TRACK -> RENDEZVOUS.

Reads the target position from the detector and publishes a velocity on
/planner/command: linear in the world frame (ENU), angular.z as yaw rate.
"""
import importlib
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from . import follow, predictors


def load_predictor(name, model_path):
    if name in predictors.BUILTIN:
        return predictors.BUILTIN[name](model_path)
    module, _, cls = name.partition(':')
    return getattr(importlib.import_module(module), cls)(model_path)


class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner')
        param = lambda n, d: self.declare_parameter(n, d).value
        self.predictor = load_predictor(param('predictor', 'velocity'),
                                        param('predictor_model_path', ''))
        self.altitude = param('search_altitude', 24.0)
        self.standoff = param('standoff', 4.5)
        self.lead = param('lead_time', 0.3)
        self.position = None
        self.yaw = 0.0
        self.last_seen = None
        self.doubts = []  # recent detections that did not fit the track
        self.airborne = False
        self.state = ''
        self.command = self.create_publisher(Twist, '/planner/command', 10)
        self.state_pub = self.create_publisher(String, '/uav/tracker_state', 10)
        self.create_subscription(Odometry, '/uav/odometry', self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/perception/target_position', self.on_target, 10)
        self.create_timer(0.05, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.position = np.array([p.x, p.y, p.z])
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_target(self, msg):
        now = self.now()
        seen = np.array([msg.point.x, msg.point.y, msg.point.z])
        history = self.predictor.history
        if self.last_seen is not None and now - self.last_seen < 1.0 and len(history) >= 3:
            expected = self.predictor.predict(now - history[-1][0])
            if follow.is_outlier(expected, seen, now - self.last_seen):
                # Probably a mistake (a window, a shadow). Believe it only if the same
                # spot keeps being reported, which means the old track was the wrong one.
                self.doubts = (self.doubts + [seen])[-10:]
                spread = max(np.linalg.norm(a - b) for a in self.doubts for b in self.doubts)
                if len(self.doubts) < 10 or spread > 2.0:
                    return
                history.clear()
        self.doubts = []
        self.last_seen = now
        self.predictor.update(now, seen)

    def step(self):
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
            # Whatever the detector says, stay in the height band: never dive at the ground.
            goal[2] = np.clip(goal[2], self.altitude - 2.0, self.altitude + 3.0)
            v, yaw_rate = follow.follow_command(
                goal, np.clip(self.predictor.velocity(), -2.0, 2.0), self.position, self.yaw, self.standoff,
                max_speed=2.5)
            cmd.linear.x, cmd.linear.y, cmd.linear.z = (float(a) for a in v)
            cmd.angular.z = yaw_rate
            gap = np.linalg.norm(goal - self.position)
            state = 'RENDEZVOUS' if abs(gap - self.standoff) < 1.5 else 'TRACK'
        if state != self.state:
            self.state = state
            self.get_logger().info(f'state: {state}')
        self.command.publish(cmd)
        self.state_pub.publish(String(data=state))


def main():
    rclpy.init()
    try:
        rclpy.spin(PlannerNode())
    except KeyboardInterrupt:
        pass
