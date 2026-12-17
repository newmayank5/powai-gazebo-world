"""Window showing what the drone's camera sees, what YOLO makes of it, and the LiDAR.

Left: camera picture with detection boxes and LiDAR points laid over it.
Right: LiDAR seen from above, drone in the middle, facing up.
"""
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32
from vision_msgs.msg import Detection2DArray

from . import localise

WINDOW = 'Powai camera'
FX_HALF_ANGLE = 1.22 / 2  # camera horizontal field of view, see model.sdf
VIEW = (960, 540)
MAP = 540
MAP_RANGE = 40.0  # metres from the centre to the edge of the LiDAR view
GREEN, WHITE, YELLOW = (60, 230, 60), (255, 255, 255), (0, 220, 255)


def text(image, line, where, colour=WHITE, size=0.55):
    (w, h), below = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, size, 1)
    x, y = where
    cv2.rectangle(image, (x - 3, y - h - 4), (x + w + 3, y + below), (20, 20, 20), -1)
    cv2.putText(image, line, where, cv2.FONT_HERSHEY_SIMPLEX, size, colour, 1, cv2.LINE_AA)


class Viewer(Node):
    def __init__(self):
        super().__init__('viewer')
        self.image = None
        self.points = np.zeros((0, 3))
        self.detections = []
        self.inference = 0.0
        self.poses = {}
        self.frames = deque(maxlen=20)
        self.scans = deque(maxlen=10)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/uav/camera/image', self.on_image, latest)
        self.create_subscription(PointCloud2, '/uav/lidar/points', self.on_cloud, latest)
        self.create_subscription(Detection2DArray, '/perception/detections', self.on_detections, 10)
        self.create_subscription(Float32, '/perception/inference_ms', self.on_inference, 10)
        for name in ('uav', 'target'):
            self.create_subscription(Odometry, f'/{name}/odometry',
                                     lambda m, n=name: self.on_odometry(n, m),
                                     qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        self.image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)

    def on_cloud(self, msg):
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        self.points = xyz[np.isfinite(xyz).all(axis=1)]
        self.scans.append(self.now())

    def on_detections(self, msg):
        self.detections = msg.detections
        self.frames.append(self.now())

    def on_inference(self, msg):
        self.inference = msg.data

    def on_odometry(self, name, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.poses[name] = (np.array([p.x, p.y, p.z]),
                            localise.rotation_matrix(q.w, q.x, q.y, q.z))

    @staticmethod
    def rate(times):
        return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0

    def draw(self):
        h, w = self.image.shape[:2]
        scale = VIEW[0] / w
        view = cv2.resize(self.image[..., ::-1], VIEW)
        fx = VIEW[0] / 2 / math.tan(FX_HALF_ANGLE)
        cam = localise.lidar_to_camera(self.points)

        ahead = cam[cam[:, 0] > 0.5]
        if len(ahead):
            u = VIEW[0] / 2 - fx * ahead[:, 1] / ahead[:, 0]
            v = VIEW[1] / 2 - fx * ahead[:, 2] / ahead[:, 0]
            inside = (u >= 0) & (u < VIEW[0]) & (v >= 0) & (v < VIEW[1])
            near = np.clip(255 * (1 - ahead[inside, 0] / MAP_RANGE), 0, 255).astype(np.uint8)
            if near.size:
                colours = cv2.applyColorMap(near.reshape(-1, 1), cv2.COLORMAP_TURBO)[:, 0]
                for x, y, c in zip(u[inside].astype(int), v[inside].astype(int), colours):
                    cv2.circle(view, (int(x), int(y)), 1, tuple(int(k) for k in c), -1)

        camera_range = lidar_range = None
        for d in self.detections:
            cx, cy = d.bbox.center.position.x * scale, d.bbox.center.position.y * scale
            bw, bh = d.bbox.size_x * scale, d.bbox.size_y * scale
            best = d.results[0]
            cv2.rectangle(view, (int(cx - bw / 2), int(cy - bh / 2)),
                          (int(cx + bw / 2), int(cy + bh / 2)), GREEN, 2)
            text(view, f'{best.hypothesis.class_id} {best.hypothesis.score:.2f}',
                 (int(cx - bw / 2), max(int(cy - bh / 2) - 8, 16)), GREEN)
            if camera_range is None and lidar_range is None:
                p = best.pose.pose.position
                if p.x or p.y or p.z:
                    camera_range = float(np.linalg.norm([p.x, p.y, p.z]))
                lidar_range = localise.range_in_box(cam, (cx, cy, bw, bh), fx, VIEW[0] / 2, VIEW[1] / 2)

        true_range = None
        if 'uav' in self.poses and 'target' in self.poses:
            (own, rotation), (other, _) = self.poses['uav'], self.poses['target']
            true_range = float(np.linalg.norm(other - (own + rotation @ localise.CAMERA_OFFSET)))
        show = lambda r: '--' if r is None else f'{r:.2f} m'
        text(view, f'YOLO: {len(self.detections)} detection(s) | {self.inference:.0f} ms | '
                   f'{self.rate(self.frames):.1f} per second', (10, 26))
        text(view, f'Range to target   camera {show(camera_range)}   LiDAR {show(lidar_range)}'
                   f'   true {show(true_range)}', (10, 52), YELLOW)
        text(view, f'LiDAR: {len(self.points)} returns per scan | {self.rate(self.scans):.1f} scans per second',
             (10, VIEW[1] - 12))
        return np.hstack([view, self.map()])

    def map(self):
        plan = np.full((MAP, MAP, 3), 18, np.uint8)
        centre, per_metre = MAP // 2, MAP / 2 / MAP_RANGE

        def pixel(x, y):  # forward is up, left is left
            return (centre - y * per_metre).astype(int), (centre - x * per_metre).astype(int)

        for r in (5, 10, 20, 30, 40):
            cv2.circle(plan, (centre, centre), int(r * per_metre), (60, 60, 60), 1)
            text(plan, f'{r} m', (centre + 4, centre - int(r * per_metre) + 14), (140, 140, 140), 0.4)
        if len(self.points):
            u, v = pixel(self.points[:, 0], self.points[:, 1])
            ok = (u >= 0) & (u < MAP) & (v >= 0) & (v < MAP)
            height = np.clip((self.points[ok, 2] + 10) / 20 * 255, 0, 255).astype(np.uint8)
            if height.size:
                plan[v[ok], u[ok]] = cv2.applyColorMap(height.reshape(-1, 1), cv2.COLORMAP_TURBO)[:, 0]
        cv2.drawMarker(plan, (centre, centre), WHITE, cv2.MARKER_TRIANGLE_UP, 14, 2)
        if 'uav' in self.poses and 'target' in self.poses:
            (own, rotation), (other, _) = self.poses['uav'], self.poses['target']
            rel = rotation.T @ (other - own)
            u, v = pixel(np.array(rel[0]), np.array(rel[1]))
            cv2.circle(plan, (int(u), int(v)), 9, GREEN, 2)
            text(plan, 'target', (int(u) + 12, int(v) + 4), GREEN, 0.45)
        text(plan, 'LiDAR from above (colour = height)', (10, 22))
        return plan


def main():
    rclpy.init()
    node = Viewer()
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    drawn = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.image is not None and node.now() - drawn > 0.1:
                drawn = node.now()
                cv2.imshow(WINDOW, node.draw())
            cv2.waitKey(1)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
