"""Gyro bias removal (langrobot_mapscale/gyrobias.py). No ROS."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import gyrobias as gb  # noqa: E402

DT = 0.02


def drive(plan, bias, seed=0, wheels=True, noise=0.005):
    """plan [(seconds, speed, yaw rate)] -> (heading error [rad], filter) with a biased, noisy gyro."""
    g, rng, t, err = gb.GyroBias(), np.random.default_rng(seed), 0.0, 0.0
    for seconds, speed, w in plan:
        for _ in range(int(round(seconds / DT))):
            t += DT
            if wheels:
                g.wheels(t, speed)
            err += (g.rate(t, w + bias + rng.normal(0.0, noise)) - w) * DT
    return err, g


MISSION = [(20, 0.0, 0.0)] + [(20, 0.4, 0.5), (5, 0.0, 0.0), (20, 0.4, -0.3), (5, 0.0, 0.0)] * 12      # 10 min


@pytest.mark.parametrize('bias', [0.001, -0.004, 0.02])
def test_heading_of_a_ten_minute_mission(bias):
    raw = abs(math.degrees(bias * sum(p[0] for p in MISSION)))
    err, _ = drive(MISSION, bias)
    assert raw > 30 and abs(math.degrees(err)) < 5


def test_standing_robot_does_not_turn():
    assert abs(math.degrees(drive([(300, 0.0, 0.0)], 0.001)[0])) < 0.2


def test_turned_by_hand_is_followed_and_not_learned():
    err, g = drive([(20, 0.0, 0.0), (3, 0.0, 0.5), (5, 0.0, 0.0)], 0.001)
    assert abs(math.degrees(err)) < 1 and g.bias == pytest.approx(0.001, abs=0.001)


def test_without_wheel_odometry_nothing_is_learned():
    err, g = drive([(10, 0.0, 0.2)], 0.0, wheels=False, noise=0.0)
    assert g.bias == 0.0 and err == pytest.approx(0.0, abs=1e-9)


def test_stale_wheels_do_not_freeze_the_heading():
    g = gb.GyroBias()
    for k in range(100):
        g.wheels(k * DT, 0.0)
    assert g.rate(2.0, 0.03) == 0.0 and g.rate(2.0 + gb.STALE_S + 0.1, 0.03) != 0.0
