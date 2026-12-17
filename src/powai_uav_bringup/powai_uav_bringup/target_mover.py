"""Flies the target drone in a horizontal circle."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('target_mover')
    speed = node.declare_parameter('speed', 1.5).value
    radius = node.declare_parameter('radius', 20.0).value
    publisher = node.create_publisher(Twist, '/target/cmd_vel', 10)

    def step():
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = speed, speed / radius
        publisher.publish(cmd)

    node.create_timer(0.1, step)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
