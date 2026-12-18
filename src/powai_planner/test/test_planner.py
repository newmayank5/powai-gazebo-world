import numpy as np

from powai_planner import follow, predictors


def test_holds_still_at_standoff():
    v, w = follow.follow_command(np.array([6.0, 0, 0]), np.zeros(3), np.zeros(3), 0.0)
    assert np.allclose(v, 0) and w == 0


def test_approaches_in_world_frame_whatever_the_heading():
    v, w = follow.follow_command(np.array([0, 10.0, 0]), np.zeros(3), np.zeros(3), 0.0)
    assert v[1] > 0 and abs(v[0]) < 1e-9 and w > 0


def test_predictor_extrapolates_line():
    p = predictors.Predictor()
    for i in range(10):
        p.update(i * 0.1, [i * 0.2, 0, 0])
    assert np.allclose(p.velocity(), [2, 0, 0])
    assert np.allclose(p.predict(0.5), [2.8, 0, 0])


def test_a_detection_that_jumps_is_not_believed():
    expected = np.array([10.0, 0, 24])
    assert follow.is_outlier(expected, [14.0, 0, 24], 0.05)
    assert not follow.is_outlier(expected, [11.0, 0, 24], 0.05)
    assert not follow.is_outlier(expected, [14.0, 0, 24], 1.0)  # a second later it may have moved
