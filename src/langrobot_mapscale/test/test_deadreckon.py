"""Wheel + gyro odometry (langrobot_mapscale/deadreckon.py). No ROS."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import deadreckon as dr  # noqa: E402

L = dr.REAR_AXLE_M


def drive(plan, late=0.0, lose=0):
    """plan [(seconds, speed, yaw rate)]; wheels 20 Hz, gyro 50 Hz; late: delay [s] of the wheel messages. -> (estimate, truth) of base_footprint."""
    o, t, x, y, h, wx, wy, queue, n, got = dr.WheelGyro(), 0.0, -L, 0.0, 0.0, 0.0, 0.0, [], 0, (0.0, 0.0, 0.0)
    for seconds, v, w in plan:
        for _ in range(int(round(seconds / 0.01))):
            t += 0.01
            h += w * 0.01
            x, y = x + v * 0.01 * math.cos(h - w * 0.005), y + v * 0.01 * math.sin(h - w * 0.005)
            wx, wy = wx + v * 0.01 * math.cos(h), wy + v * 0.01 * math.sin(h)
            n += 1
            if n % 2 == 0:
                o.on_gyro(t, w)
            if n % 5 == 0 and not (lose and n % lose == 0):
                queue.append((t, wx, wy, v))
            while queue and queue[0][0] <= t - late + 1e-9:
                got = o.on_wheels(*queue.pop(0))
    for q in queue:
        got = o.on_wheels(*q)
    return got, (x + L * math.cos(h), y + L * math.sin(h), h)


CURVES = [(2, 0.0, 0.0)] + [(3, 0.45, 0.5), (1, 0.0, 0.0), (4, 0.45, -0.6), (1, 0.0, 0.0), (2, -0.2, 0.3), (1, 0.0, 0.0)] * 20


@pytest.mark.parametrize('late, lose', [(0.0, 0), (0.1, 0), (0.0, 15)])
def test_starts_stops_and_curves_leave_no_error(late, lose):
    got, true = drive(CURVES, late, lose)
    assert math.dist(got[:2], true[:2]) < 0.03 and abs(got[2] - true[2]) < 0.01


def test_the_tracked_point_swings_out_in_a_curve():
    half_turn = [(2, 0.0, 0.0), (math.pi / 0.5, 0.45, 0.5)]
    got, true = drive(half_turn)
    assert got[1] == pytest.approx(true[1], abs=0.02)
    assert true[0] == pytest.approx(-2 * L, abs=0.02), 'the rear axle ends where it began in x; the tracked point 2 L behind its start'


def test_a_restarted_controller_does_not_move_the_robot():
    o = dr.WheelGyro()
    o.on_gyro(0.0, 0.0)
    o.on_wheels(0.0, 10.0, 0.0, 0.4)
    assert o.on_wheels(0.05, 0.0, 0.0, 0.4)[:2] == pytest.approx((0.0, 0.0))


def test_the_same_gyro_message_twice_counts_once():
    o = dr.WheelGyro()
    for t in (0.0, 0.1, 0.1, 0.05, 0.2):
        o.on_gyro(t, 0.5)
    assert o.yaw == pytest.approx(0.1)
