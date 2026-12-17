import math
import sys
import types

import numpy as np

from powai_detector import detectors, localise


def test_color_detector_finds_magenta():
    image = np.zeros((480, 640, 3), np.uint8)
    image[100:120, 300:340] = (200, 0, 200)
    (d,) = detectors.ColorDetector().detect(image)
    assert abs(d.u - 319.5) < 1 and abs(d.v - 109.5) < 1


def test_color_detector_ignores_plain_scene():
    assert detectors.ColorDetector().detect(np.full((48, 64, 3), 120, np.uint8)) == []


def test_target_left_of_centre_is_positive_y():
    depth = np.full((480, 640), 10.0, np.float32)
    body = localise.target_in_body(detectors.Detection(220, 240, 4, 4, 1), depth, 500, 500, 320, 240)
    assert np.allclose(body, [10.152, 2.0, -0.02])


def test_no_depth_gives_none():
    depth = np.full((480, 640), np.inf, np.float32)
    d = detectors.Detection(320, 240, 4, 4, 1)
    assert localise.target_in_body(d, depth, 500, 500, 320, 240) is None


def test_body_to_world_uses_yaw_and_tilt():
    half = math.sqrt(0.5)
    yawed = localise.rotation_matrix(half, 0, 0, half)  # turned 90 degrees left
    assert np.allclose(localise.body_to_world(np.array([1.0, 0, 0]), np.zeros(3), yawed), [0, 1, 0])
    nose_down = localise.rotation_matrix(half, 0, half, 0)  # pitched 90 degrees
    assert np.allclose(localise.body_to_world(np.array([1.0, 0, 0]), np.zeros(3), nose_down), [0, 0, -1])


def test_yolo_adapter_filters_class_and_sorts(monkeypatch):
    """Uses a stand-in for ultralytics: checks our code, not YOLO."""
    tensor = lambda v: types.SimpleNamespace(tolist=lambda: v)
    boxes = types.SimpleNamespace(xywh=tensor([[10, 20, 4, 4], [50, 60, 8, 8], [1, 1, 2, 2]]),
                                  conf=tensor([0.5, 0.9, 0.99]), cls=tensor([0.0, 0.0, 1.0]))
    result = types.SimpleNamespace(boxes=boxes, names={0: 'drone', 1: 'bird'})
    fake = types.SimpleNamespace(YOLO=lambda path: lambda image, **kw: [result], RTDETR=None)
    monkeypatch.setitem(sys.modules, 'ultralytics', fake)
    detector = detectors.load('yolo', detectors.BUILTIN, 'drone.pt')
    detector.target_class = 'drone'
    found = detector.detect(np.zeros((48, 64, 3), np.uint8))
    assert [(d.u, d.score) for d in found] == [(50.0, 0.9), (10.0, 0.5)]


def test_lidar_range_uses_only_points_inside_the_box():
    points = np.array([[5.0, 0, 0], [5.0, 3.0, 0], [-4.0, 0, 0]])  # ahead, far left, behind
    r = localise.range_in_box(points, (320, 240, 20, 20), 500, 320, 240)
    assert abs(r - 5.0) < 1e-9
    assert localise.range_in_box(points, (600, 240, 20, 20), 500, 320, 240) is None


def test_onnx_yolo_decode_undoes_letterbox_and_removes_overlaps():
    detector = detectors.OnnxYoloDetector.__new__(detectors.OnnxYoloDetector)
    detector.names = {0: 'drone'}
    out = np.array([[320, 322, 100], [320, 320, 100], [40, 40, 10], [20, 20, 10], [0.9, 0.8, 0.1]])
    (d,) = detector.decode(out, 0.5, 0, 140)
    assert (round(d.u), round(d.v), round(d.w), round(d.h)) == (640, 360, 80, 40)
