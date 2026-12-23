"""Shortest forward way of a car-like robot (curves.py)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
from curves import best_heading, dubins_length  # noqa: E402

R = 0.7


def one(goal, pose=(0.0, 0.0, 0.0)):
    return float(dubins_length(pose, [goal[0]], [goal[1]], [goal[2]], R)[0])


def test_known_ways():
    assert one((3.0, 0.0, 0.0)) == pytest.approx(3.0)
    assert one((0.0, 2 * R, math.pi)) == pytest.approx(math.pi * R)                       # half a circle to the left
    assert one((0.0, -2 * R, math.pi)) == pytest.approx(math.pi * R)                      # and to the right
    assert one((3.0 + R, R, math.pi / 2)) == pytest.approx(3.0 + math.pi / 2 * R)         # straight, then a quarter
    assert one((3.0, 0.0, math.pi)) > 3.0 + math.pi * R                                   # arriving backwards costs a loop


def test_the_place_and_heading_of_the_start_do_not_matter():
    rng = np.random.default_rng(1)
    for _ in range(50):
        g, s = rng.uniform(-4, 4, 3), rng.uniform(-3, 3, 3)
        c, k = math.cos(s[2]), math.sin(s[2])
        moved = (s[0] + c * g[0] - k * g[1], s[1] + k * g[0] + c * g[1], s[2] + g[2])
        assert one(g) == pytest.approx(one(moved, s), abs=1e-6)
        assert one(g) >= math.hypot(g[0], g[1]) - 1e-9


def test_the_word_reaches_the_goal():
    """Driving the length out: no shorter way exists among 20 000 random three-piece drives."""
    rng = np.random.default_rng(2)
    goal = (1.5, 1.0, 2.0)
    want = one(goal)
    for _ in range(20000):
        x = y = h = way = 0.0
        for k in rng.choice([1 / R, 0.0, -1 / R], 3):
            s = rng.uniform(0, 2.5)
            x, y, h, way = x + s * math.cos(h + s * k / 2) * np.sinc(s * k / 2 / math.pi), \
                y + s * math.sin(h + s * k / 2) * np.sinc(s * k / 2 / math.pi), h + s * k, way + s
        if math.dist((x, y), goal[:2]) < 0.05 and abs(math.remainder(h - goal[2], 2 * math.pi)) < 0.05:
            assert way > want - 0.3


def test_a_small_turn_of_the_view_can_save_a_loop():
    yaw, extra = best_heading((0, 0, 0), [2.0, 2.0], [0.0, 1.0], [0.0, -2.0], R, slack=0.35)
    fixed = best_heading((0, 0, 0), [2.0, 2.0], [0.0, 1.0], [0.0, -2.0], R)[1]
    assert yaw[0] == 0.0 and extra[0] == pytest.approx(0.0, abs=1e-6)
    assert abs(yaw[1] + 2.0) <= 0.35 + 1e-9 and extra[1] < fixed[1]
