"""Geometry and control, free of ROS so it can be unit tested.

Body frame: x forward, y left, z up. World frame: ENU.
"""
import math

import numpy as np

CAMERA_OFFSET = np.array([0.3, 0.0, 0.0])


def target_in_body(detection, depth, fx, fy, cx, cy):
    """3D target position from a detection and the aligned depth image, or None."""
    half_w, half_h = max(int(detection.w / 2), 1), max(int(detection.h / 2), 1)
    u, v = int(round(detection.u)), int(round(detection.v))
    patch = depth[max(v - half_h, 0):v + half_h + 1, max(u - half_w, 0):u + half_w + 1]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if valid.size == 0:
        return None
    z = float(np.percentile(valid, 20))  # nearest surfaces belong to the drone
    return CAMERA_OFFSET + np.array([z, -(detection.u - cx) / fx * z, -(detection.v - cy) / fy * z])


def rotation_matrix(w, x, y, z):
    """Body-to-world rotation from a unit quaternion."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def body_to_world(body, position, rotation):
    return position + rotation @ body


def follow_command(goal, goal_velocity, position, yaw, standoff=6.0,
                   kp=0.8, kyaw=1.5, max_speed=6.0, max_yaw_rate=1.2):
    """Velocity (body frame) and yaw rate that hold `standoff` metres from the goal."""
    delta = goal - position
    flat = math.hypot(delta[0], delta[1])
    keep = np.zeros(3)
    if flat > 1e-3:
        keep = np.array([delta[0], delta[1], 0.0]) / flat * standoff
    v = kp * (delta - keep) + goal_velocity
    speed = np.linalg.norm(v)
    if speed > max_speed:
        v *= max_speed / speed
    c, s = math.cos(yaw), math.sin(yaw)
    body = np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])
    error = math.atan2(delta[1], delta[0]) - yaw
    error = math.atan2(math.sin(error), math.cos(error))
    return body, float(np.clip(kyaw * error, -max_yaw_rate, max_yaw_rate))
