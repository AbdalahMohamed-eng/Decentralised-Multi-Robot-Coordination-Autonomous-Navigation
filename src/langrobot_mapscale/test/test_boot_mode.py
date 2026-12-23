"""boot_mode=scan_limited: the start-up and nudge drives only go as far as the scan shows free (logic.free_along,
logic.creep_length)."""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import logic  # noqa: E402

N = 360
INC = 2 * math.pi / N


def scan_with_wall(dist_ahead_of_base):
    """360-ray scan in the lidar frame (mounted yaw pi) with a wall across the robot's path dist m ahead of
    base_footprint; every other ray has no return."""
    ranges = [math.inf] * N
    lx = logic.LIDAR_IN_BASE[0]
    for k in range(N):
        a = -math.pi + k * INC + logic.LIDAR_IN_BASE[2]       # ray angle in the base frame
        c = math.cos(a)
        if c > 1e-6:
            r = (dist_ahead_of_base - lx) / c
            if abs(r * math.sin(a)) <= 1.0:
                ranges[k] = r
    return ranges


def test_free_along_measures_to_the_front_bumper_and_ignores_the_rear():
    free = logic.free_along(scan_with_wall(1.5), -math.pi, INC)
    assert abs(free - (1.5 - logic.FRONT_OVERHANG)) < 0.01
    assert logic.free_along(scan_with_wall(1.5), -math.pi, INC, direction=-1) == math.inf


def test_obstacle_closer_than_half_a_metre_after_the_margin_means_skip():
    free = logic.free_along(scan_with_wall(0.6), -math.pi, INC)
    assert logic.creep_length(2.0, free) == 0.0


def test_distance_is_capped_at_the_requested_length():
    assert logic.creep_length(2.0, math.inf) == 2.0
    assert logic.creep_length(0.7, logic.free_along(scan_with_wall(8.0), -math.pi, INC)) == 0.7


def test_the_margin_is_applied():
    m = logic.creep_margin()
    assert 0.4 < m < 0.45                       # 0.15 m/s: 0.0225 + 0.0141 + 0.08 stop + 0.3 extra
    free = logic.free_along(scan_with_wall(2.0), -math.pi, INC)
    assert abs(logic.creep_length(2.0, free) - (free - m)) < 1e-9
    assert logic.creep_length(2.0, 1.0, margin=0.6) == 0.0
