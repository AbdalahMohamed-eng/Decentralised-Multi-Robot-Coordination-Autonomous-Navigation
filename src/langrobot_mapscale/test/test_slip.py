"""Slip watch (langrobot_mapscale/slip.py). No ROS."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import slip  # noqa: E402

N, AMIN = 360, -math.pi
INC = 2 * math.pi / N


def scan(x, y, yaw, half=(12.0, 4.0), beams=N, amin=AMIN):
    """Ranges in an empty rectangular hall of half size (12, 4) m."""
    a = yaw + amin + INC * np.arange(beams)
    c, s = np.cos(a), np.sin(a)
    with np.errstate(divide='ignore'):
        return np.minimum(np.where(c > 0, (half[0] - x) / c, (-half[0] - x) / c),
                          np.where(s > 0, (half[1] - y) / s, (-half[1] - y) / s))


def drive(true, claimed, lidar=(0.0, 0.0, 0.0), **kw):
    """First tick (0.5 s) at which SlipWatch reports, or None. true, claimed: t -> (x, y, yaw)."""
    w = slip.SlipWatch(lidar)
    for k in range(40):
        t = 0.5 * k
        x, y, a = true(t)
        sx, sy = x + math.cos(a) * lidar[0], y + math.sin(a) * lidar[0]
        r = scan(sx, sy, a + lidar[2], **kw)
        if w.step(t, claimed(t), r, kw.get('amin', AMIN), INC):
            return k
    return None


def straight(t):
    return -8.0 + 0.45 * t, 0.5, 0.0


def curve(t):
    return -2.0 + 0.7 * math.sin(0.5 * t), 0.7 - 0.7 * math.cos(0.5 * t), 0.5 * t


@pytest.mark.parametrize('way', [straight, curve])
@pytest.mark.parametrize('lidar', [(0.0, 0.0, 0.0), (0.13, 0.0, math.pi)])
def test_normal_driving_is_no_slip(way, lidar):
    assert drive(way, way, lidar) is None


def test_wrong_position_that_moves_along_is_no_slip():
    assert drive(straight, lambda t: (straight(t)[0] + 0.3, 0.9, 0.05)) is None        # constant error, normal for SLAM


def test_robot_held_while_the_position_turns_is_slip():
    """n7_rel_r11: the estimate turned by about 25 deg/s, the robot stood against an obstacle."""
    assert drive(lambda t: (3.0, 1.0, 0.0), lambda t: (3.0 - 0.1 * t, 1.0, 0.45 * t)) <= 7


def test_standing_robot_is_no_slip():
    assert drive(lambda t: (3.0, 1.0, 0.0), lambda t: (3.0, 1.0, 0.0)) is None


def test_narrow_camera_without_common_view_says_nothing():
    kw = {'beams': 87, 'amin': -43 * INC}
    assert drive(straight, straight, **kw) is None
    assert slip.mismatch(scan(0, 0, 0, **kw), (0, 0, 0), scan(0, 0, 2.0, **kw), (0, 0, 2.0), -43 * INC, INC) == 0.0
