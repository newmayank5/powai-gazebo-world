"""Take off, fly a square, land - with progress printed in the terminal."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = Node('pilot')
    altitude = node.declare_parameter('altitude', 65.0).value
    side = node.declare_parameter('side', 20.0).value
    publisher = node.create_publisher(Twist, '/uav/cmd_vel', 10)
    pose = {}
    plan = []  # (label, x, y, z)
    ticks = [0]

    def on_odometry(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose['p'] = np.array([p.x, p.y, p.z])
        pose['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if not plan:
            x, y, z = pose['p']
            plan.extend([('take-off', x, y, altitude),
                         ('corner 1', x + side, y, altitude),
                         ('corner 2', x + side, y + side, altitude),
                         ('corner 3', x, y + side, altitude),
                         ('back above the helipad', x, y, altitude),
                         ('landed', x, y, z)])

    def step():
        cmd = Twist()
        if plan:
            label, *goal = plan[0]
            error = np.array(goal) - pose['p']
            if np.linalg.norm(error) < (0.15 if label == 'landed' else 0.4):
                node.get_logger().info(f'reached: {label}')
                plan.pop(0)
                if not plan:
                    publisher.publish(cmd)
                    raise SystemExit
            else:
                v = 1.0 * error
                v *= min(1.0, 5.0 / np.linalg.norm(v))
                c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
                cmd.linear.x = float(c * v[0] + s * v[1])
                cmd.linear.y = float(-s * v[0] + c * v[1])
                cmd.linear.z = float(v[2])
                ticks[0] += 1
                if ticks[0] % 20 == 0:
                    node.get_logger().info(f'height {pose["p"][2]:.1f} m, heading to {label}')
        publisher.publish(cmd)

    node.create_subscription(Odometry, '/uav/odometry', on_odometry, qos_profile_sensor_data)
    node.create_timer(0.05, step)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
