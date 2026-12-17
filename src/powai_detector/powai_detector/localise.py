"""Turns a detection plus depth into a world position.

Body frame: x forward, y left, z up. World frame: ENU.
"""
import numpy as np

# Where the sensors sit on the drone, see model.sdf.
CAMERA_OFFSET = np.array([0.152, 0.0, -0.02])
LIDAR_OFFSET = np.array([0.0, 0.0, 0.135])


def lidar_to_camera(points):
    """LiDAR points (Nx3) in camera-centred coordinates."""
    return points + (LIDAR_OFFSET - CAMERA_OFFSET)


def range_in_box(camera_points, box, fx, cx, cy):
    """Distance to whatever the LiDAR hits inside an image box (u, v, w, h), or None."""
    ahead = camera_points[camera_points[:, 0] > 0.5]
    if not len(ahead):
        return None
    u = cx - fx * ahead[:, 1] / ahead[:, 0]
    v = cy - fx * ahead[:, 2] / ahead[:, 0]
    inside = (np.abs(u - box[0]) <= box[2] / 2) & (np.abs(v - box[1]) <= box[3] / 2)
    if not inside.any():
        return None
    distance = np.linalg.norm(ahead[inside], axis=1)
    return float(np.percentile(distance, 20))  # the drone is in front of what is behind it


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
