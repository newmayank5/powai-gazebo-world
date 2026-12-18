"""Camera images in; boxes on /perception/detections and the target's position on
/perception/target_position. Range comes from the depth camera, or the LiDAR beyond it.
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from . import detectors, localise


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector')
        param = lambda n, d: self.declare_parameter(n, d).value
        name = param('detector', 'yolo')
        self.detector = detectors.load(name, detectors.BUILTIN, param('model_path', ''))
        self.detector.target_class = param('target_class', '')
        self.position = self.rotation = self.depth = self.intrinsics = None
        self.seeing = False
        self.last = None  # (u, v, time) of the last accepted box
        self.points = np.zeros((0, 3))
        self.boxes = self.create_publisher(Detection2DArray, '/perception/detections', 10)
        self.timing = self.create_publisher(Float32, '/perception/inference_ms', 10)
        self.publisher = self.create_publisher(PointStamped, '/perception/target_position', 10)
        sub = lambda t, n, cb: self.create_subscription(t, n, cb, qos_profile_sensor_data)
        sub(Odometry, '/uav/odometry', self.on_odometry)
        sub(CameraInfo, '/uav/camera/camera_info', self.on_info)
        sub(Image, '/uav/depth/image', self.on_depth)
        sub(PointCloud2, '/uav/lidar/points', self.on_cloud)
        # Only the newest picture: a slow network must not fall further behind.
        self.create_subscription(Image, '/uav/camera/image', self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(f'detector ready: {name}')

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.position = np.array([p.x, p.y, p.z])
        self.rotation = localise.rotation_matrix(q.w, q.x, q.y, q.z)

    def on_info(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg):
        self.depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def on_cloud(self, msg):
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        self.points = xyz[np.isfinite(xyz).all(axis=1)]

    def locate(self, d, width):
        """Target in the body frame, from the depth picture or else the LiDAR."""
        fx, fy, cx, cy = self.intrinsics
        if self.depth is not None:
            k = self.depth.shape[1] / width  # the depth picture is smaller
            small = detectors.Detection(d.u * k, d.v * k, d.w * k, d.h * k, d.score)
            body = localise.target_in_body(small, self.depth, fx * k, fy * k, cx * k, cy * k)
            if body is not None:
                return body
        r = localise.range_in_box(localise.lidar_to_camera(self.points), (d.u, d.v, d.w, d.h),
                                  fx, cx, cy)
        if r is None:
            return None
        ray = np.array([1.0, -(d.u - cx) / fx, -(d.v - cy) / fy])
        return localise.CAMERA_OFFSET + ray / np.linalg.norm(ray) * r

    def believable(self, d, body, width):
        """Reject boxes that cannot be a drone about half a metre across."""
        if body is None or d.w > 0.4 * width:
            return False
        size = d.w / self.intrinsics[0] * np.linalg.norm(body)
        return 0.15 < size < 1.8

    def look(self, rgb):
        """Around the last box at full resolution first (small drones show up better
        there), then the whole picture."""
        if self.last is not None and time.monotonic() - self.last[2] < 1.5:
            side = int(rgb.shape[1] * 0.4)
            x = int(np.clip(self.last[0] - side / 2, 0, rgb.shape[1] - side))
            y = int(np.clip(self.last[1] - side / 2, 0, rgb.shape[0] - side))
            found = self.detector.detect(np.ascontiguousarray(rgb[y:y + side, x:x + side]))
            if found:
                return [detectors.Detection(d.u + x, d.v + y, d.w, d.h, d.score) for d in found]
        # Searching: look at two overlapping square halves at about twice the scale, which
        # is what lets a small, far drone be seen. (Looking at the whole picture shrinks it.)
        height, width = rgb.shape[:2]
        found = []
        for x in sorted({0, max(width - height, 0)}):
            for d in self.detector.detect(np.ascontiguousarray(rgb[:, x:x + height])):
                found.append(detectors.Detection(d.u + x, d.v, d.w, d.h, d.score))
        return sorted(found, key=lambda d: -d.score)

    def on_image(self, msg):
        if self.intrinsics is None or self.position is None:
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        started = time.perf_counter()
        found = self.look(rgb)
        self.timing.publish(Float32(data=(time.perf_counter() - started) * 1000.0))
        out = Detection2DArray()
        out.header = msg.header
        best = None
        for d in found:
            body = self.locate(d, msg.width)
            if not self.believable(d, body, msg.width):
                continue
            item = Detection2D()
            item.header = msg.header
            item.bbox.center.position.x, item.bbox.center.position.y = d.u, d.v
            item.bbox.size_x, item.bbox.size_y = d.w, d.h
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id, result.hypothesis.score = 'drone', d.score
            if body is not None:
                p = result.pose.pose.position
                p.x, p.y, p.z = (float(v) for v in body)
                if best is None:
                    best, self.last = body, (d.u, d.v, time.monotonic())
            item.results.append(result)
            out.detections.append(item)
        self.boxes.publish(out)
        if (best is not None) != self.seeing:
            self.seeing = best is not None
            self.get_logger().info('target found' if self.seeing else 'target lost')
        if best is None:
            return
        point = PointStamped()
        point.header.stamp, point.header.frame_id = msg.header.stamp, 'world'
        point.point.x, point.point.y, point.point.z = (
            float(v) for v in localise.body_to_world(best, self.position, self.rotation))
        self.publisher.publish(point)


def main():
    rclpy.init()
    try:
        rclpy.spin(DetectorNode())
    except KeyboardInterrupt:
        pass
