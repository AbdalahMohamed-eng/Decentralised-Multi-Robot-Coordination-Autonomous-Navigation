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


def test_the_position_at_the_moment_of_the_scan():
    """Positions 5 times a second and scans in between, 20 to 200 ms old, on the camera robot's tightest curve. With the position of that moment the
    mismatch stays small; with the newest position it is several times as large."""
    def way(t):
        return 0.6 * math.sin(0.75 * t), 0.6 - 0.6 * math.cos(0.75 * t), 0.75 * t
    before, now, track, worst = slip.SlipWatch(), slip.SlipWatch(), slip.PoseTrack(), [0.0, 0.0]
    for k in range(120):
        track.add(0.2 * k, way(0.2 * k))
        if k % 5 or k == 0:
            continue
        t = 0.2 * k - (0.02 if k // 5 % 4 < 2 else 0.20)                 # the two scans of a comparison, 2 s apart, are not equally late
        r = scan(*way(t))
        assert track.at(t) == pytest.approx(way(t), abs=0.02)
        before.step(0.2 * k, way(0.2 * k), r, AMIN, INC)
        now.step(t, track.at(t), r, AMIN, INC)
        worst = [max(worst[0], before.last), max(worst[1], now.last)]
    assert worst[1] < 0.1 and worst[0] > 3 * worst[1]


def test_track_says_nothing_about_other_times():
    track = slip.PoseTrack()
    assert track.at(1.0) is None
    track.add(1.0, (0.0, 0.0, 3.1))
    track.add(1.2, (0.1, 0.0, -3.1))
    assert track.at(0.9) is None and track.at(1.3) is None and abs(track.at(1.1)[2]) == pytest.approx(math.pi, abs=1e-6)
    track.add(3.0, (1.0, 0.0, 0.0))
    assert track.at(2.0) is None                                     # a gap
    track.add(0.5, (0.0, 0.0, 0.0))                                  # a new simulation
    assert track.at(0.5) is None and len(track.poses) == 1
