import math

import numpy as np

from powai_detector import chase


def test_camera_sits_still_behind_a_hovering_drone():
    v, turn = chase.follow(np.array([0, 0, 5.0]), np.zeros(3), 0.0, np.array([-2.4, 0, 5.8]), 0.0)
    assert np.allclose(v, 0) and turn == 0


def test_camera_swings_behind_when_the_drone_faces_north():
    v, turn = chase.follow(np.zeros(3), np.zeros(3), math.pi / 2, np.array([-2.4, 0, 0.8]), 0.0)
    assert v[0] > 0 and v[1] < 0 and turn > 0  # towards south of the drone, turning left


def test_turn_rate_is_capped():
    _, turn = chase.follow(np.zeros(3), np.zeros(3), 3.0, np.array([-2.4, 0, 0.8]), 0.0)
    assert turn == chase.MAX_TURN
