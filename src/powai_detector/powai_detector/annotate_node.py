"""Draws the YOLO boxes on the drone camera picture and publishes it as /perception/annotated.

The bridge copies that picture into Gazebo, where an Image Display panel in Gazebo's own window shows it.
The picture is halved in size to keep the bridge light.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, String
from vision_msgs.msg import Detection2DArray

GREEN, WHITE = (60, 230, 60), (255, 255, 255)
SCALE = 0.5


def latest_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class Annotate(Node):
    def __init__(self):
        super().__init__('annotate')
        self.boxes = {}
        self.latest = []
        self.inference = 0.0
        self.speed = 0.0
        self.metrics = False
        self.points = np.zeros((0, 3))
        self.depth_nearest = None
        self.imu = None
        self.pose = None
        self.last_pose = None
        self.mode = '--'
        self.tracker = '--'
        self.create_subscription(Bool, '/ui/metrics', lambda m: setattr(self, 'metrics', m.data), 10)
        self.create_subscription(PointCloud2, '/uav/lidar/points', self.on_cloud, latest_qos())
        self.create_subscription(Image, '/uav/depth/image', self.on_depth, latest_qos())
        self.create_subscription(Imu, '/uav/imu', lambda m: setattr(self, 'imu', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/uav/odometry', self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(String, '/uav/pilot_mode', lambda m: setattr(self, 'mode', m.data), 10)
        self.create_subscription(String, '/uav/tracker_state', lambda m: setattr(self, 'tracker', m.data), 10)
        self.out = self.create_publisher(Image, '/perception/annotated', 2)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/uav/camera/image', self.on_image, latest)
        self.create_subscription(Detection2DArray, '/perception/detections', self.on_detections, 10)
        self.create_subscription(Float32, '/perception/inference_ms',
                                 lambda m: setattr(self, 'inference', m.data), 10)

    def on_cloud(self, msg):
        if self.metrics:  # reading 20,000 points is only worth it while the panel is open
            xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
            self.points = xyz[np.isfinite(xyz).all(axis=1)]

    def on_depth(self, msg):
        if self.metrics:
            depth = np.frombuffer(msg.data, np.float32)
            good = depth[np.isfinite(depth) & (depth > 0)]
            self.depth_nearest = float(good.min()) if good.size else None

    def on_odometry(self, msg):
        p = msg.pose.pose.position
        self.pose = np.array([p.x, p.y, p.z])
        v = msg.twist.twist.linear
        self.speed = float(np.linalg.norm([v.x, v.y, v.z]))

    def metric_lines(self, detections):
        out = ['--- YOLO (per box) ---']
        for d in detections[:3]:
            b = d.results[0]
            out.append(f' {b.hypothesis.class_id} {b.hypothesis.score:.2f}  {d.bbox.size_x:.0f}x{d.bbox.size_y:.0f} px')
        if not detections:
            out.append(' nothing found')
        out.append(f' model {self.inference:.0f} ms per picture')
        out.append('--- LiDAR ---')
        if len(self.points):
            d = np.linalg.norm(self.points, axis=1)
            out.append(f' {len(self.points)} returns, nearest {d.min():.1f} m, farthest {d.max():.1f} m')
        else:
            out.append(' no returns')
        out.append('--- Depth ---')
        out.append(' nearest ' + ('--' if self.depth_nearest is None else f'{self.depth_nearest:.2f} m'))
        if self.imu is not None:
            a, g = self.imu.linear_acceleration, self.imu.angular_velocity
            out += ['--- IMU ---', f' accel {a.x:+.1f} {a.y:+.1f} {a.z:+.1f} m/s2', f' turn  {g.x:+.2f} {g.y:+.2f} {g.z:+.2f} rad/s']
        if self.pose is not None:
            out += ['--- Drone ---', f' pos {self.pose[0]:.1f} {self.pose[1]:.1f} {self.pose[2]:.1f} m, {self.speed:.1f} m/s',
                    f' pilot {self.mode}, tracker {self.tracker}']
        return out

    def on_detections(self, msg):
        self.latest = msg.detections
        self.boxes[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg.detections
        for old in list(self.boxes)[:-16]:
            del self.boxes[old]

    def on_image(self, msg):
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        view = cv2.resize(picture, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
        detections = self.boxes.get((msg.header.stamp.sec, msg.header.stamp.nanosec), self.latest)
        for d in detections:
            u, v = d.bbox.center.position.x * SCALE, d.bbox.center.position.y * SCALE
            w, h = d.bbox.size_x * SCALE, d.bbox.size_y * SCALE
            best = d.results[0]
            cv2.rectangle(view, (int(u - w / 2), int(v - h / 2)), (int(u + w / 2), int(v + h / 2)), GREEN, 2)
            cv2.putText(view, f'{best.hypothesis.class_id} {best.hypothesis.score:.2f}',
                        (int(u - w / 2), max(int(v - h / 2) - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, GREEN, 1,
                        cv2.LINE_AA)
        cv2.putText(view, f'YOLO: {len(detections)} found | {self.inference:.0f} ms', (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, WHITE, 1, cv2.LINE_AA)
        if self.metrics:
            lines = self.metric_lines(detections)
            panel = view.copy()
            cv2.rectangle(panel, (4, 26), (330, 32 + 17 * len(lines)), (20, 20, 20), -1)
            view = cv2.addWeighted(panel, 0.8, view, 0.2, 0)
            for i, line in enumerate(lines):
                cv2.putText(view, line, (8, 42 + 17 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1, cv2.LINE_AA)
        out = Image()
        out.header = msg.header
        out.height, out.width = view.shape[:2]
        out.encoding = msg.encoding
        out.step = view.shape[1] * 3
        out.data = np.ascontiguousarray(view).tobytes()
        self.out.publish(out)


def main():
    rclpy.init()
    rclpy.spin(Annotate())
