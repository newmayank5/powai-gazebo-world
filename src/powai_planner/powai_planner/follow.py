"""Following logic, free of ROS so it can be unit tested. World frame: ENU."""
import math

import numpy as np


def follow_command(goal, goal_velocity, position, yaw, standoff=6.0,
                   kp=0.8, kyaw=1.5, max_speed=6.0, max_yaw_rate=1.2):
    """World-frame velocity and yaw rate that hold `standoff` metres from the goal."""
    delta = goal - position
    flat = math.hypot(delta[0], delta[1])
    keep = np.zeros(3)
    if flat > 1e-3:
        keep = np.array([delta[0], delta[1], 0.0]) / flat * standoff
    v = kp * (delta - keep) + goal_velocity
    speed = np.linalg.norm(v)
    if speed > max_speed:
        v *= max_speed / speed
    error = math.atan2(delta[1], delta[0]) - yaw
    error = math.atan2(math.sin(error), math.cos(error))
    return v, float(np.clip(kyaw * error, -max_yaw_rate, max_yaw_rate))


def is_outlier(expected, measured, seconds_since_last, limit=2.5, speed=2.0):
    """True if a detection is too far from where the target should be to be believed.

    A drone cannot jump: allow `limit` metres of error plus `speed` m/s of travel.
    """
    return float(np.linalg.norm(np.asarray(measured, float) - np.asarray(expected, float))) > limit + speed * seconds_since_last
