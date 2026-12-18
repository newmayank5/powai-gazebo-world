r"""Writes what the sensors and the detector return to files you can open later.

Folder: %GZSIM%\logs\<date and time>\  (C:\gzsim\logs\... on Windows, ~/gzsim/logs/... on Linux, by default)
  detections.csv  one row per detected box: time, class, confidence, box, ranges
  odometry.csv    drone and target position, attitude and speed, 10 a second
  imu.csv         acceleration and turn rate, 100 a second
  lidar\          a LiDAR scan twice a second, as .npy (N x 3 metres, x forward y left z up)
"""
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from vision_msgs.msg import Detection2DArray

from . import localise


def tilt(q):
    r = localise.rotation_matrix(q.w, q.x, q.y, q.z)
    return (math.degrees(math.atan2(r[2, 1], r[2, 2])), math.degrees(-math.asin(max(-1, min(1, r[2, 0])))),
            math.degrees(math.atan2(r[1, 0], r[0, 0])))


class Recorder(Node):
    def __init__(self):
        super().__init__('recorder')
        stamp = time.strftime('%Y-%m-%d_%H-%M-%S')
        root = Path(os.environ.get('GZSIM') or (r'C:\gzsim' if os.name == 'nt' else Path.home() / 'gzsim')) / 'logs' / stamp
        (root / 'lidar').mkdir(parents=True, exist_ok=True)
        self.root, self.scans, self.last_scan, self.last_odom = root, 0, 0.0, 0.0
        self.poses = {}
        self.files = {}
        for name, header in (
                ('detections', 'time_s,class,confidence,centre_u_px,centre_v_px,width_px,height_px,'
                               'camera_range_m,true_range_m'),
                ('odometry', 'time_s,x_m,y_m,z_m,roll_deg,pitch_deg,yaw_deg,speed_mps,target_x_m,target_y_m,target_z_m'),
                ('imu', 'time_s,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z')):
            f = open(root / f'{name}.csv', 'w', buffering=1)
            f.write(header + '\n')
            self.files[name] = f
        self.create_subscription(Detection2DArray, '/perception/detections', self.on_detections, 10)
        self.create_subscription(Imu, '/uav/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/uav/lidar/points', self.on_cloud, qos_profile_sensor_data)
        for name in ('uav', 'target'):
            self.create_subscription(Odometry, f'/{name}/odometry',
                                     lambda m, n=name: self.on_odometry(n, m), qos_profile_sensor_data)
        self.get_logger().info(f'recording to {root}')

    def now(self):
        return time.time()

    def on_odometry(self, name, msg):
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.poses[name] = (p.x, p.y, p.z, tilt(msg.pose.pose.orientation), math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2))
        if name == 'uav' and self.now() - self.last_odom >= 0.1 and 'uav' in self.poses:
            self.last_odom = self.now()
            x, y, z, (roll, pitch, yaw), speed = self.poses['uav']
            t = self.poses.get('target', (float('nan'),) * 3)[:3]
            self.files['odometry'].write(f'{self.now():.3f},{x:.3f},{y:.3f},{z:.3f},{roll:.2f},{pitch:.2f},{yaw:.2f},'
                                         f'{speed:.3f},{t[0]:.3f},{t[1]:.3f},{t[2]:.3f}\n')

    def on_imu(self, msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        self.files['imu'].write(f'{self.now():.3f},{a.x:.4f},{a.y:.4f},{a.z:.4f},{g.x:.4f},{g.y:.4f},{g.z:.4f}\n')

    def on_detections(self, msg):
        truth = ''
        if 'uav' in self.poses and 'target' in self.poses:
            truth = f"{math.dist(self.poses['uav'][:3], self.poses['target'][:3]):.3f}"
        for d in msg.detections:
            r = d.results[0]
            p = r.pose.pose.position
            rng = f'{math.sqrt(p.x ** 2 + p.y ** 2 + p.z ** 2):.3f}' if (p.x or p.y or p.z) else ''
            self.files['detections'].write(
                f'{self.now():.3f},{r.hypothesis.class_id},{r.hypothesis.score:.3f},{d.bbox.center.position.x:.1f},'
                f'{d.bbox.center.position.y:.1f},{d.bbox.size_x:.1f},{d.bbox.size_y:.1f},{rng},{truth}\n')

    def on_cloud(self, msg):
        if self.now() - self.last_scan < 0.5:
            return
        self.last_scan = self.now()
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        np.save(self.root / 'lidar' / f'{self.scans:06d}.npy', xyz[np.isfinite(xyz).all(axis=1)].astype(np.float32))
        self.scans += 1


def main():
    rclpy.init()
    try:
        rclpy.spin(Recorder())
    except KeyboardInterrupt:
        pass
