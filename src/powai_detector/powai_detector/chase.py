"""Steering for the third-person camera, free of ROS so it can be unit tested."""
import math

import numpy as np

BEHIND = np.array([-2.4, 0.0, 0.8])  # where the camera wants to be, seen from the drone
GAIN = 4.0
MAX_TURN = 3.0  # rad/s; a late command must never set the camera spinning


def follow(drone, drone_velocity, drone_yaw, camera, camera_yaw):
    """Velocity in the camera's own frame (forward, left, up) and turn rate."""
    c, s = math.cos(drone_yaw), math.sin(drone_yaw)
    goal = drone + np.array([c * BEHIND[0], s * BEHIND[0], BEHIND[2]])
    v = drone_velocity + GAIN * (goal - camera)
    speed = np.linalg.norm(v)
    if speed > 20.0:
        v *= 20.0 / speed
    c, s = math.cos(camera_yaw), math.sin(camera_yaw)
    turn = math.atan2(math.sin(drone_yaw - camera_yaw), math.cos(drone_yaw - camera_yaw))
    return ((float(c * v[0] + s * v[1]), float(-s * v[0] + c * v[1]), float(v[2])),
            max(-MAX_TURN, min(MAX_TURN, GAIN * turn)))
