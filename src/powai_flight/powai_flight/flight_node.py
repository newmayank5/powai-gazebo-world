"""The only tracking program that commands the drone: /planner/command -> /uav/cmd_vel.

Hovers if the planner goes quiet. A PX4 version of this file is what would
replace Gazebo's flight controller.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .convert import to_body


class FlightNode(Node):
    def __init__(self):
        super().__init__('flight')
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
        out = Twist()
        c = self.command
        if c is not None and self.yaw is not None and self.now() - self.received < 0.5:
            out.linear.x, out.linear.y, out.linear.z, out.angular.z = to_body(
                c.linear.x, c.linear.y, c.linear.z, c.angular.z, self.yaw)
        self.publisher.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(FlightNode())
    except KeyboardInterrupt:
        pass
