import math

import numpy as np

from powai_tracking import control, detectors, predictors, teleop


def test_color_detector_finds_magenta():
    image = np.zeros((480, 640, 3), np.uint8)
    image[100:120, 300:340] = (200, 0, 200)
    (d,) = detectors.ColorDetector().detect(image)
    assert abs(d.u - 319.5) < 1 and abs(d.v - 109.5) < 1


def test_color_detector_ignores_plain_scene():
    assert detectors.ColorDetector().detect(np.full((48, 64, 3), 120, np.uint8)) == []


def test_target_left_of_centre_is_positive_y():
    depth = np.full((480, 640), 10.0, np.float32)
    body = control.target_in_body(detectors.Detection(220, 240, 4, 4, 1), depth, 500, 500, 320, 240)
    assert np.allclose(body, [10.3, 2.0, 0.0])


def test_no_depth_gives_none():
    depth = np.full((480, 640), np.inf, np.float32)
    d = detectors.Detection(320, 240, 4, 4, 1)
    assert control.target_in_body(d, depth, 500, 500, 320, 240) is None


def test_body_to_world_uses_yaw_and_tilt():
    half = math.sqrt(0.5)
    yawed = control.rotation_matrix(half, 0, 0, half)  # turned 90 degrees left
    assert np.allclose(control.body_to_world(np.array([1.0, 0, 0]), np.zeros(3), yawed), [0, 1, 0])
    nose_down = control.rotation_matrix(half, 0, half, 0)  # pitched 90 degrees
    assert np.allclose(control.body_to_world(np.array([1.0, 0, 0]), np.zeros(3), nose_down), [0, 0, -1])


def test_holds_still_at_standoff():
    v, w = control.follow_command(np.array([6.0, 0, 0]), np.zeros(3), np.zeros(3), 0.0)
    assert np.allclose(v, 0) and w == 0


def test_predictor_extrapolates_line():
    p = predictors.Predictor()
    for i in range(10):
        p.update(i * 0.1, [i * 0.2, 0, 0])
    assert np.allclose(p.velocity(), [2, 0, 0])
    assert np.allclose(p.predict(0.5), [2.8, 0, 0])


def test_keys_map_to_motion():
    assert teleop.command_from_keys(set()) == (0, 0, 0, 0)
    assert teleop.command_from_keys({'w', 'a', 'r', 'e'}) == (4, 4, 2, -0.9)
    assert teleop.command_from_keys({'w', 's'})[0] == 0
    assert teleop.command_from_keys({'w'}, fast=True)[0] == 10
