"""Keeps the third-person camera behind the drone. A small program of its own so that
nothing else can delay it."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from . import chase, localise


def heading(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ChaseCamera(Node):
    def __init__(self):
        super().__init__('chase_camera')
        self.drone = None
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.command = self.create_publisher(Twist, '/chase/cmd_vel', 1)
        self.create_subscription(Odometry, '/uav/odometry', self.on_drone, latest)
        self.create_subscription(Odometry, '/chase/odometry', self.on_camera, latest)

    def on_drone(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        velocity = localise.rotation_matrix(q.w, q.x, q.y, q.z) @ np.array([v.x, v.y, v.z])
        self.drone = (np.array([p.x, p.y, p.z]), velocity, heading(q))

    def on_camera(self, msg):
        if self.drone is None:
            return
        p = msg.pose.pose.position
        v, turn = chase.follow(*self.drone, np.array([p.x, p.y, p.z]),
                               heading(msg.pose.pose.orientation))
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = v
        cmd.angular.z = turn
        self.command.publish(cmd)


def main():
    rclpy.init()
    try:
        rclpy.spin(ChaseCamera())
    except KeyboardInterrupt:
        pass
