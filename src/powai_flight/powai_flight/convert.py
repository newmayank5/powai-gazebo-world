"""Command conversion, free of ROS so it can be unit tested."""
import math


def to_body(vx, vy, vz, yaw_rate, yaw, max_speed=6.0, max_yaw_rate=1.2):
    """World-frame (ENU) velocity -> (forward, left, up, yaw rate), limited."""
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    scale = min(1.0, max_speed / speed) if speed > 0 else 1.0
    c, s = math.cos(yaw), math.sin(yaw)
    return ((c * vx + s * vy) * scale, (-s * vx + c * vy) * scale, vz * scale,
            max(-max_yaw_rate, min(max_yaw_rate, yaw_rate)))


def takeover(manual, keys):
    """Who flies: any movement key makes it you, X hands back to the autopilot."""
    if 'x' in keys:
        return False
    return manual or bool(set(keys) & set('wasdqerf'))
