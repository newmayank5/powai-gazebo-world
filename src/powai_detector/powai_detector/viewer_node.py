"""The "Powai camera" window: drone camera or third person, with a LiDAR map.

V switches view, M full screen, D shows the numbers behind the picture. Receiving data and drawing run in separate
threads, so a slow screen never makes the pictures fall behind.
"""
import ctypes
import math
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32, String
from vision_msgs.msg import Detection2DArray

from . import localise

WINDOW = 'Powai camera'
HALF_ANGLE = 1.22 / 2  # camera horizontal field of view, see model.sdf
MAP_RANGE = 40.0  # metres from the centre to the edge of the LiDAR map
GREEN, WHITE, YELLOW = (60, 230, 60), (255, 255, 255), (0, 220, 255)


def text(image, line, where, colour=WHITE, size=0.55):
    (w, h), below = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, size, 1)
    x, y = where
    cv2.rectangle(image, (x - 3, y - h - 4), (x + w + 3, y + below), (20, 20, 20), -1)
    cv2.putText(image, line, where, cv2.FONT_HERSHEY_SIMPLEX, size, colour, 1, cv2.LINE_AA)


def fill(image, width, height):
    """Scale an RGB picture to cover the whole window (trimming the overflow).

    Returns the BGR picture, the scale used and how much was trimmed (x, y)."""
    h, w = image.shape[:2]
    scale = max(width / w, height / h)
    big = cv2.resize(image, (max(width, round(w * scale)), max(height, round(h * scale))))
    x, y = (big.shape[1] - width) // 2, (big.shape[0] - height) // 2
    return cv2.cvtColor(big[y:y + height, x:x + width], cv2.COLOR_RGB2BGR), scale, x, y


class Viewer(Node):
    def __init__(self):
        super().__init__('viewer')
        self.third_person = False  # what the user asked for (set by the window)
        self.new_picture = threading.Event()  # set when a picture to show arrives
        self.queue = deque(maxlen=8)    # (stamp, picture) waiting to be shown at an even pace
        self.boxes = {}                 # stamp -> detections found in that picture
        self.latest_detections = []
        self.gaps = deque(maxlen=90)    # seconds between pictures actually drawn
        self.image = self.chase_image = self.chase_sub = None
        self.points = np.zeros((0, 3))
        self.detections = []
        self.inference = 0.0
        self.pilot, self.state = 'auto', ''
        self.show_data = False
        self.imu = None
        self.depth_nearest = None
        self.motion = (0.0, 0.0, 0.0, 0.0)  # speed, roll, pitch, yaw
        self.rows = []  # one line per detection, filled in while drawing
        self.poses = {}
        self.frames = deque(maxlen=20)
        self.latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/uav/camera/image', self.on_image, self.latest)
        self.create_subscription(PointCloud2, '/uav/lidar/points', self.on_cloud, self.latest)
        self.create_subscription(Detection2DArray, '/perception/detections', self.on_detections, 10)
        self.create_subscription(Float32, '/perception/inference_ms',
                                 lambda m: setattr(self, 'inference', m.data), 10)
        self.create_subscription(String, '/uav/pilot_mode',
                                 lambda m: setattr(self, 'pilot', m.data), 10)
        self.create_subscription(String, '/uav/tracker_state',
                                 lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(Imu, '/uav/imu', lambda m: setattr(self, 'imu', m), qos_profile_sensor_data)
        self.create_subscription(Image, '/uav/depth/image', self.on_depth, self.latest)
        for name in ('uav', 'target'):
            self.create_subscription(Odometry, f'/{name}/odometry',
                                     lambda m, n=name: self.on_odometry(n, m),
                                     qos_profile_sensor_data)
        self.create_timer(0.1, self.apply_view)

    # ---- data (runs in the receiving thread)
    def apply_view(self):
        """Listen to the third-person camera only while it is on screen, so the
        simulator draws it only then."""
        if self.third_person and self.chase_sub is None:
            self.chase_image = None
            self.chase_sub = self.create_subscription(Image, '/chase/image', self.on_chase_image,
                                                      self.latest)
        elif not self.third_person and self.chase_sub is not None:
            self.destroy_subscription(self.chase_sub)
            self.chase_sub = None

    def on_image(self, msg):
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self.queue.append(((msg.header.stamp.sec, msg.header.stamp.nanosec), picture))
        if self.image is None:
            self.image = picture
        if not self.third_person:
            self.new_picture.set()

    def on_depth(self, msg):
        depth = np.frombuffer(msg.data, np.float32)
        good = depth[np.isfinite(depth) & (depth > 0)]
        self.depth_nearest = float(good.min()) if good.size else None

    def on_chase_image(self, msg):
        self.chase_image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if self.third_person:
            self.new_picture.set()

    def on_cloud(self, msg):
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        self.points = xyz[np.isfinite(xyz).all(axis=1)]

    def on_detections(self, msg):
        self.latest_detections = msg.detections
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.boxes[stamp] = msg.detections
        for old in list(self.boxes)[:-16]:
            del self.boxes[old]
        self.frames.append(time.monotonic())

    def on_odometry(self, name, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.poses[name] = (np.array([p.x, p.y, p.z]),
                            localise.rotation_matrix(q.w, q.x, q.y, q.z))
        if name == 'uav':
            r, v = self.poses[name][1], msg.twist.twist.linear
            self.motion = (math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2),
                           math.degrees(math.atan2(r[2, 1], r[2, 2])),
                           math.degrees(-math.asin(max(-1.0, min(1.0, r[2, 0])))),
                           math.degrees(math.atan2(r[1, 0], r[0, 0])))

    # ---- drawing (runs in the window thread)
    def detections_per_second(self):
        times = list(self.frames)
        return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0

    def lidar_on_camera(self, view, cam, fx, cx, cy):
        height, width = view.shape[:2]
        ahead = cam[cam[:, 0] > 0.5]
        if not len(ahead):
            return
        u = (cx - fx * ahead[:, 1] / ahead[:, 0]).astype(int)
        v = (cy - fx * ahead[:, 2] / ahead[:, 0]).astype(int)
        inside = (u >= 1) & (u < width - 1) & (v >= 1) & (v < height - 1)
        near = np.clip(255 * (1 - ahead[inside, 0] / MAP_RANGE), 0, 255).astype(np.uint8)
        if not near.size:
            return
        colours = cv2.applyColorMap(near.reshape(-1, 1), cv2.COLORMAP_TURBO)[:, 0]
        for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):  # 2x2 dots, without a slow loop
            view[v[inside] + dy - 1, u[inside] + dx - 1] = colours

    def draw_camera(self, width, height):
        view, scale, left, top = fill(self.image, width, height)
        fx = self.image.shape[1] / 2 / math.tan(HALF_ANGLE) * scale
        cx, cy = self.image.shape[1] / 2 * scale - left, self.image.shape[0] / 2 * scale - top
        cam = localise.lidar_to_camera(self.points)
        self.lidar_on_camera(view, cam, fx, cx, cy)
        camera_range = lidar_range = None
        for d in self.detections:
            u, v = d.bbox.center.position.x * scale - left, d.bbox.center.position.y * scale - top
            w, h = d.bbox.size_x * scale, d.bbox.size_y * scale
            best = d.results[0]
            cv2.rectangle(view, (int(u - w / 2), int(v - h / 2)), (int(u + w / 2), int(v + h / 2)), GREEN, 2)
            text(view, f'{best.hypothesis.class_id} {best.hypothesis.score:.2f}',
                 (int(u - w / 2), max(int(v - h / 2) - 8, 16)), GREEN)
            if camera_range is None and lidar_range is None:
                p = best.pose.pose.position
                if p.x or p.y or p.z:
                    camera_range = float(np.linalg.norm([p.x, p.y, p.z]))
                lidar_range = localise.range_in_box(cam, (u, v, w, h), fx, cx, cy)
        show = lambda r: '--' if r is None else f'{r:.2f} m'
        self.rows = [f'{d.results[0].hypothesis.class_id} {d.results[0].hypothesis.score:.2f}   box {d.bbox.size_x:.0f}x{d.bbox.size_y:.0f} px at '
                     f'({d.bbox.center.position.x:.0f}, {d.bbox.center.position.y:.0f})' for d in self.detections]
        yolo = (f'YOLO: {len(self.detections)} found | {self.inference:.0f} ms | '
                f'{self.detections_per_second():.0f} per second') if self.frames else 'YOLO is off (track mode runs it)'
        return view, [(yolo, WHITE), (f'Range   camera {show(camera_range)}   LiDAR {show(lidar_range)}', YELLOW)]

    def draw_third_person(self, width, height):
        if self.chase_image is None:
            view = np.full((height, width, 3), 40, np.uint8)
        else:
            view = fill(self.chase_image, width, height)[0]
        return view, []

    def true_range(self):
        if 'uav' in self.poses and 'target' in self.poses:
            return float(np.linalg.norm(self.poses['target'][0] - self.poses['uav'][0]))
        return None

    def pilot_line(self):
        if self.pilot == 'manual':
            return 'YOU are flying (WASD, R/F up/down, Q/E turn). X = autopilot'
        if 'target' not in self.poses:
            return 'Fly with W A S D, R/F, Q/E'
        doing = {'TAKEOFF': 'taking off', 'SEARCH': 'turning to find the other drone',
                 'TRACK': 'catching up', 'RENDEZVOUS': 'following'}.get(self.state, 'starting')
        return f'AUTOPILOT: {doing}. Press W A S D to take over'

    def draw(self, width, height, shown_per_second=0.0):
        third = self.third_person
        view, lines = (self.draw_third_person if third else self.draw_camera)(width, height)
        distance = self.true_range()
        if distance is not None:
            lines.append((f'Other drone is {distance:.1f} m away', YELLOW))
        lines.append((self.pilot_line(), GREEN))
        lines.append((('THIRD PERSON. V = drone camera' if third else 'DRONE CAMERA. V = third person')
                      + '   M = full screen   D = data', WHITE))
        size = max(0.45, min(height / 1300, 0.8))
        for row, (line, colour) in enumerate(lines):
            text(view, line, (12, int((row + 1) * size * 48)), colour, size)
        gaps = sorted(self.gaps)
        steady = f', gaps {1000 * gaps[len(gaps) // 2]:.0f} ms (worst 5%: {1000 * gaps[int(len(gaps) * 0.95)]:.0f})' if len(gaps) > 20 else ''
        text(view, f'{shown_per_second:.0f} frames per second{steady}', (12, height - 12), WHITE, size * 0.85)
        if self.show_data:
            self.draw_data(view, size, 12, int((len(lines) + 1) * size * 48) + 8, camera_range if False else None)
        side = int(min(height * 0.42, width * 0.3))
        if side > 120:
            view[10:10 + side, width - side - 10:width - 10] = self.map(side)
        return view

    def data_lines(self):
        out = ['--- YOLO output (per box) ---']
        out += [f'  {r}' for r in self.rows[:4]] or ['  nothing found in this picture']
        out.append(f'  model: {self.inference:.0f} ms per picture, {self.detections_per_second():.0f} pictures per second')
        points = self.points
        out.append('--- LiDAR ---')
        if len(points):
            d = np.linalg.norm(points, axis=1)
            out.append(f'  {len(points)} returns per scan, nearest {d.min():.1f} m, farthest {d.max():.1f} m')
        else:
            out.append('  no returns (nothing within 60 m)')
        out.append('--- Depth camera ---')
        out.append('  nearest surface ' + ('--' if self.depth_nearest is None else f'{self.depth_nearest:.2f} m'))
        out.append('--- IMU ---')
        if self.imu is not None:
            a, g = self.imu.linear_acceleration, self.imu.angular_velocity
            out.append(f'  acceleration {a.x:+.2f} {a.y:+.2f} {a.z:+.2f} m/s2')
            out.append(f'  turn rate    {g.x:+.2f} {g.y:+.2f} {g.z:+.2f} rad/s')
        speed, roll, pitch, yaw = self.motion
        out.append('--- Drone ---')
        if 'uav' in self.poses:
            p = self.poses['uav'][0]
            out.append(f'  position {p[0]:.1f} {p[1]:.1f} {p[2]:.1f} m, speed {speed:.1f} m/s')
            out.append(f'  roll {roll:+.0f}  pitch {pitch:+.0f}  heading {yaw:+.0f} deg')
        out.append('(all of this is also saved in the logs folder, see the README)')
        return out

    def draw_data(self, view, size, x, y, _):
        lines = self.data_lines()
        step = int(size * 40)
        cv2.rectangle(view, (x - 6, y - 8), (x + int(size * 640), y + step * len(lines) - 8), (20, 20, 20), -1)
        for i, line in enumerate(lines):
            colour = YELLOW if line.startswith('---') else WHITE
            cv2.putText(view, line, (x, y + (i + 1) * step - 14), cv2.FONT_HERSHEY_SIMPLEX, size * 0.75, colour, 1, cv2.LINE_AA)

    def map(self, side):
        plan = np.full((side, side, 3), 18, np.uint8)
        centre, per_metre = side // 2, side / 2 / MAP_RANGE

        def pixel(x, y):  # forward is up, left is left
            return (centre - y * per_metre).astype(int), (centre - x * per_metre).astype(int)

        for r in (10, 20, 30, 40):
            cv2.circle(plan, (centre, centre), int(r * per_metre), (60, 60, 60), 1)
        points = self.points
        if len(points):
            u, v = pixel(points[:, 0], points[:, 1])
            ok = (u >= 0) & (u < side) & (v >= 0) & (v < side)
            high = np.clip((points[ok, 2] + 10) / 20 * 255, 0, 255).astype(np.uint8)
            if high.size:
                plan[v[ok], u[ok]] = cv2.applyColorMap(high.reshape(-1, 1), cv2.COLORMAP_TURBO)[:, 0]
        cv2.drawMarker(plan, (centre, centre), WHITE, cv2.MARKER_TRIANGLE_UP, 12, 2)
        if 'uav' in self.poses and 'target' in self.poses:
            (own, rotation), (other, _) = self.poses['uav'], self.poses['target']
            rel = rotation.T @ (other - own)
            u, v = pixel(np.array(rel[0]), np.array(rel[1]))
            cv2.circle(plan, (int(u), int(v)), 7, GREEN, 2)
        text(plan, 'LiDAR map, 40 m', (6, side - 8), WHITE, 0.4)
        return plan


def main():
    if sys.platform == 'win32':  # Windows sleeps in 15 ms steps unless asked for 1 ms
        ctypes.windll.winmm.timeBeginPeriod(1)
    cv2.setNumThreads(2)  # drawing is small; more threads only steal time from the simulator
    rclpy.init()
    node = Viewer()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    # GUI_NORMAL: no toolbar or status bar taking up room.
    # FREERATIO: fill the window completely, never pad it with blank strips.
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL | cv2.WINDOW_FREERATIO)
    cv2.resizeWindow(WINDOW, 1280, 720)
    cv2.imshow(WINDOW, np.zeros((720, 1280, 3), np.uint8))
    cv2.waitKey(1)
    full, shown = False, deque(maxlen=30)
    period, due, last_shown = 1 / 18, time.monotonic(), 0.0
    try:
        while rclpy.ok():
            started = time.monotonic()
            _, _, width, height = cv2.getWindowImageRect(WINDOW)
            ok = width >= 320 and height >= 240
            rate = (len(shown) - 1) / (shown[-1] - shown[0]) if len(shown) > 1 else 0.0
            if node.third_person:
                # Gazebo's own window is the smooth third-person view; this one draws on arrival.
                node.new_picture.wait(timeout=0.25)
                node.new_picture.clear()
                if ok and node.image is not None:
                    cv2.imshow(WINDOW, node.draw(width, height, rate))
                    shown.append(started)
            else:
                # A small buffer: the simulator renders in bursts, so show pictures at an even
                # pace, adjusted to how fast they really arrive. Costs about 0.1 s of delay.
                if started >= due:
                    due = max(due + period, started - period)
                    waiting = len(node.queue)
                    if waiting:
                        stamp, node.image = node.queue.popleft() if waiting >= 2 or started - last_shown > 0.3 else (None, None)
                        if node.image is not None:
                            node.detections = node.boxes.get(stamp, node.latest_detections)
                            if last_shown:
                                node.gaps.append(started - last_shown)
                            last_shown = started
                            if ok:
                                cv2.imshow(WINDOW, node.draw(width, height, rate))
                                shown.append(started)
                    period = min(max(period * (0.97 if waiting > 4 else 1.02 if waiting < 2 else 1.0), 1 / 30), 1 / 8)
                else:
                    node.new_picture.wait(timeout=min(0.004, due - started))
                    node.new_picture.clear()
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('v'), ord('V')):
                node.third_person = not node.third_person
            elif key in (ord('d'), ord('D')):
                node.show_data = not node.show_data
            elif key in (ord('m'), ord('M')):
                full = not full
                cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if full else cv2.WINDOW_NORMAL)
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
