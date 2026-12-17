"""Camera images in, target position out on /perception/target_position."""
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from . import detectors, localise


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector')
        param = lambda n, d: self.declare_parameter(n, d).value
        name = param('detector', 'color')
        self.detector = detectors.load(name, detectors.BUILTIN, param('model_path', ''))
        self.detector.target_class = param('target_class', '')
        self.position = self.rotation = self.depth = self.intrinsics = None
        self.seeing = False
        self.publisher = self.create_publisher(PointStamped, '/perception/target_position', 10)
        sub = lambda t, n, cb: self.create_subscription(t, n, cb, qos_profile_sensor_data)
        sub(Odometry, '/uav/odometry', self.on_odometry)
        sub(CameraInfo, '/uav/camera/camera_info', self.on_info)
        sub(Image, '/uav/depth/image', self.on_depth)
        sub(Image, '/uav/camera/image', self.on_image)
        self.get_logger().info(f'detector ready: {name}')

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.position = np.array([p.x, p.y, p.z])
        self.rotation = localise.rotation_matrix(q.w, q.x, q.y, q.z)

    def on_info(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg):
        self.depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def on_image(self, msg):
        if self.depth is None or self.intrinsics is None or self.position is None:
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        found = self.detector.detect(rgb)
        body = localise.target_in_body(found[0], self.depth, *self.intrinsics) if found else None
        if (body is not None) != self.seeing:
            self.seeing = body is not None
            self.get_logger().info('target found' if self.seeing else 'target lost')
        if body is None:
            return
        out = PointStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'world'
        out.point.x, out.point.y, out.point.z = (
            float(v) for v in localise.body_to_world(body, self.position, self.rotation))
        self.publisher.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(DetectorNode())
    except KeyboardInterrupt:
        pass
