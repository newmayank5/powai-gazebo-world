import math

import numpy as np

from powai_flight import convert, teleop


def test_world_velocity_becomes_body_velocity():
    # Facing north (+y), a northward command is "forward".
    assert np.allclose(convert.to_body(0, 2, 0, 0, math.pi / 2), (2, 0, 0, 0))


def test_speed_and_turn_are_limited():
    assert np.allclose(convert.to_body(60, 0, 0, 9, 0.0), (6, 0, 0, 1.2))


def test_keys_map_to_motion():
    assert teleop.command_from_keys(set()) == (0, 0, 0, 0)
    assert teleop.command_from_keys({'w', 'a', 'r', 'e'}) == (4, 4, 2, -0.9)
    assert teleop.command_from_keys({'w', 's'})[0] == 0
    assert teleop.command_from_keys({'w'}, fast=True)[0] == 10


def test_movement_key_takes_over_until_x():
    assert not convert.takeover(False, set())
    assert convert.takeover(False, {'w'})
    assert convert.takeover(True, set())
    assert not convert.takeover(True, {'x'})
    assert not convert.takeover(True, {'x', 'w'})


def test_m_key_is_not_a_flying_key():
    assert 'm' in teleop.KEYS
    assert not convert.takeover(False, {'m'})
    assert convert.takeover(True, {'m'})


def test_linux_keymap_reading():
    codes = {'w': 25, 'a': 38, 'm': 58}
    keymap = [0] * 32

    def press(code):
        keymap[code // 8] |= 1 << (code % 8)
    press(25)
    press(50)  # a shift key
    assert teleop.held_from_keymap(keymap, codes, [50, 62], [37, 105]) == ({'w'}, True)
    press(37)  # Ctrl: shortcuts are not flying commands
    assert teleop.held_from_keymap(keymap, codes, [50, 62], [37, 105]) == (set(), False)
