"""The only tracking program that commands the drone: /planner/command -> /uav/cmd_vel.

Press a movement key (W A S D R F Q E) to fly it yourself; X hands it back to the
autopilot; M shows or hides the metrics panel. Hovers if the planner goes quiet. A PX4 version of this file is what
would replace Gazebo's flight controller.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String

from .convert import takeover, to_body
from .teleop import command_from_keys, read_keyboard


class FlightNode(Node):
    def __init__(self, keyboard=None):
        super().__init__('flight')
        if keyboard is None:  # keyboard takeover is Windows only
            keyboard = read_keyboard if sys.platform == 'win32' else lambda: (set(), False)
        self.keyboard = keyboard
        self.manual = False
        self.metrics = False
        self.m_was_down = False
        self.metrics_pub = self.create_publisher(Bool, '/ui/metrics', 10)
        self.mode = self.create_publisher(String, '/uav/pilot_mode', 10)
        self.yaw = None
        self.command = None
        self.received = 0.0
        self.publisher = self.create_publisher(Twist, '/uav/cmd_vel', 10)
        self.create_subscription(Twist, '/planner/command', self.on_command, 10)
        self.create_subscription(Odometry, '/uav/odometry', self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.step)
        self.get_logger().info('flight ready')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odometry(self, msg):
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_command(self, msg):
        self.command, self.received = msg, self.now()

    def step(self):
        keys, fast = self.keyboard()
        if ('m' in keys) and not self.m_was_down:  # M toggles the metrics panel in Gazebo
            self.metrics = not self.metrics
        self.m_was_down = 'm' in keys
        self.metrics_pub.publish(Bool(data=self.metrics))
        manual = takeover(self.manual, keys)
        if manual != self.manual:
            self.manual = manual
            self.get_logger().info('you are flying, X hands back' if manual
                                   else 'autopilot is following again')
        self.mode.publish(String(data='manual' if manual else 'auto'))
        out = Twist()
        c = self.command
        if manual:
            out.linear.x, out.linear.y, out.linear.z, out.angular.z = (
                float(v) for v in command_from_keys(keys, fast))
        elif c is not None and self.yaw is not None and self.now() - self.received < 0.5:
            out.linear.x, out.linear.y, out.linear.z, out.angular.z = to_body(
                c.linear.x, c.linear.y, c.linear.z, c.angular.z, self.yaw)
        self.publisher.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(FlightNode())
    except KeyboardInterrupt:
        pass
