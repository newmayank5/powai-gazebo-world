"""Flies the target drone in a gentle circle, once the other drone is up at its height."""
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = Node('target_mover')
    speed = node.declare_parameter('speed', 0.6).value
    radius = node.declare_parameter('radius', 8.0).value
    altitude = node.declare_parameter('altitude', 24.0).value
    publisher = node.create_publisher(Twist, '/target/cmd_vel', 10)
    state = {'go': False, 'height': None}

    def on_uav(msg):
        state['go'] = state['go'] or msg.pose.pose.position.z > altitude - 1.5

    def on_target(msg):
        state['height'] = msg.pose.pose.position.z

    def step():
        cmd = Twist()
        if state['go']:
            cmd.linear.x, cmd.angular.z = speed, speed / radius
        if state['height'] is not None:
            cmd.linear.z = max(-1.0, min(1.0, altitude - state['height']))
        publisher.publish(cmd)

    node.create_subscription(Odometry, '/uav/odometry', on_uav, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/target/odometry', on_target, qos_profile_sensor_data)
    node.create_timer(0.1, step)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
