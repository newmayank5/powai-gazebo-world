"""Fly the drone with the keyboard (Windows).

Keys count while the Gazebo window, the "Powai camera" window or the "Powai drone" terminal is in front.
"""
import ctypes
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

KEYS = 'wasdqerfxm'  # x hands control back to the autopilot in track mode, m shows the metrics panel
HELP = """
  W / S  forward / back        R / F  up / down
  A / D  left / right          Q / E  turn left / right
  Shift  faster                Ctrl+C here to quit

Click the Gazebo 3D window (or this one) and hold the keys. Press R first to take off.
"""


def command_from_keys(pressed, fast=False):
    """(forward, left, up, turn) for the set of keys being held."""
    axis = lambda plus, minus: (plus in pressed) - (minus in pressed)
    speed = 10.0 if fast else 4.0
    return (speed * axis('w', 's'), speed * axis('a', 'd'),
            speed / 2 * axis('r', 'f'), 0.9 * axis('q', 'e'))


FOCUS_NAMES = ('Gazebo', 'Powai drone', 'Powai camera')


def windows_keyboard():
    """(held keys, shift held) with the Windows keyboard state."""
    user32 = ctypes.windll.user32
    title = ctypes.create_unicode_buffer(256)
    user32.GetWindowTextW(user32.GetForegroundWindow(), title, 256)
    if not any(name in title.value for name in FOCUS_NAMES):
        return set(), False
    down = lambda code: bool(user32.GetAsyncKeyState(code) & 0x8000)
    if down(0x11):  # Ctrl shortcuts are not flying commands
        return set(), False
    return {k for k in KEYS if down(ord(k.upper()))}, down(0x10)


def held_from_keymap(keymap, codes, shift_codes, ctrl_codes):
    """Pure helper for the Linux reader: keymap is X11's 32 bytes of key states."""
    down = lambda code: bool(code) and bool(keymap[code // 8] & (1 << (code % 8)))
    if any(down(c) for c in ctrl_codes):
        return set(), False
    return {k for k, code in codes.items() if down(code)}, any(down(c) for c in shift_codes)


class X11Keyboard:
    """Real keyboard state on Linux (X11 or XWayland), like GetAsyncKeyState on Windows."""

    def __init__(self):
        from Xlib import XK, display
        self.display = display.Display()
        code = lambda name: self.display.keysym_to_keycode(XK.string_to_keysym(name))
        self.codes = {k: code(k) for k in KEYS}
        self.shift = [code('Shift_L'), code('Shift_R')]
        self.ctrl = [code('Control_L'), code('Control_R')]
        self.active = self.display.intern_atom('_NET_ACTIVE_WINDOW')
        self.net_name = self.display.intern_atom('_NET_WM_NAME')

    def title(self):
        root = self.display.screen().root
        prop = root.get_full_property(self.active, 0)
        if prop is None or not len(prop.value):
            return ''
        window = self.display.create_resource_object('window', int(prop.value[0]))
        name = window.get_full_property(self.net_name, 0)
        if name is not None:
            value = name.value
            return value.decode('utf-8', 'replace') if isinstance(value, bytes) else str(value)
        return str(window.get_wm_name() or '')

    def __call__(self):
        try:
            if not any(name in self.title() for name in FOCUS_NAMES):
                return set(), False
            return held_from_keymap(self.display.query_keymap(), self.codes, self.shift, self.ctrl)
        except Exception:
            return set(), False


_reader = None


def read_keyboard():
    """(held keys, shift held); nothing unless one of our windows is in front."""
    global _reader
    if _reader is None:
        if sys.platform == 'win32':
            _reader = windows_keyboard
        else:
            try:
                _reader = X11Keyboard()
            except Exception as error:  # no X display (pure Wayland, SSH), or python-xlib missing
                print(f'Keyboard flying is off: {error}. Use the square or track demos.', flush=True)
                _reader = lambda: (set(), False)
    return _reader()


class Teleop(Node):
    def __init__(self, keyboard=read_keyboard):
        super().__init__('pilot')
        self.keyboard = keyboard
        self.position = None
        self.moving = False
        self.ticks = 0
        self.publisher = self.create_publisher(Twist, '/uav/cmd_vel', 10)
        self.create_subscription(Odometry, '/uav/odometry', self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.step)

    def on_odometry(self, msg):
        if self.position is None:
            print('Drone connected. Ready to fly.', flush=True)
        self.position = msg.pose.pose.position

    def step(self):
        values = command_from_keys(*self.keyboard())
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z, cmd.angular.z = (float(v) for v in values)
        self.publisher.publish(cmd)
        self.ticks += 1
        if any(values) and self.position and (not self.moving or self.ticks % 20 == 0):
            p = self.position
            print(f'x {p.x:7.1f}   y {p.y:7.1f}   height {p.z:5.1f} m', flush=True)
        self.moving = any(values)


def main():
    print(HELP, flush=True)
    rclpy.init()
    try:
        rclpy.spin(Teleop())
    except KeyboardInterrupt:
        pass
