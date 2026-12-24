"""Goals for robots with a reverse gear (alloc.rank reverse). hall_test 2026-12-23: a camera robot in an aisle of 1.8 m got no goal, the mission ended."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), os.path.join(HERE, '..', '..', 'langrobot_formation')]
import alloc  # noqa: E402
from langrobot_formation.frontiers import OccGrid  # noqa: E402

RES = 0.05


def fm_of(free_boxes, walls=(), size=(14.0, 10.0)):
    """Frontier map: known free boxes (x0, y0, x1, y1) and walls in an unknown world."""
    g = np.full((int(size[1] / RES), int(size[0] / RES)), -1, np.int16)
    for boxes, value in ((free_boxes, 0), (walls, 100)):
        for x0, y0, x1, y1 in boxes:
            a = [int(round(v / RES)) for v in (y0, y1, x0, x1)]
            g[a[0]:a[1], a[2]:a[3]] = value
    xp = alloc.explore_params()
    grid = OccGrid.from_msg_data(g.ravel().tolist(), g.shape[1], g.shape[0], RES, 0.0, 0.0, xp.free_threshold, xp.occupied_threshold)
    return alloc.extract(grid, xp, None), xp


AISLE = dict(free_boxes=[(2.0, 4.0, 9.0, 5.8)], walls=[(1.9, 3.8, 12.0, 4.0), (1.9, 5.8, 12.0, 6.0), (1.8, 3.8, 2.0, 6.0)])


def test_in_an_aisle_only_a_robot_with_reverse_gear_gets_a_goal():
    fm, xp = fm_of(**AISLE)
    pose = (3.5, 4.9, 0.0)
    assert fm.frontiers and alloc.rank(fm, pose, [], xp, face=True, curve_radius=0.7) == {}
    got = alloc.rank(fm, pose, [], xp, face=True, curve_radius=0.7, reverse=True)
    (_, (x, y, yaw)), = got.values()
    assert x > 4.9 and 4.4 < y < 5.4 and abs(yaw) < math.radians(45)           # ahead in the aisle, looking at its unknown end


def test_a_place_to_turn_is_preferred():
    """The same frontier can be seen from the aisle and, a little farther to drive, from the open floor."""
    fm, xp = fm_of([(1.0, 1.0, 6.0, 9.0)], [(0.8, 0.8, 6.0, 1.0), (0.8, 9.0, 6.0, 9.2), (0.8, 0.8, 1.0, 9.2)])
    pose = (2.0, 5.0, 0.0)
    plain, backward = (alloc.rank(fm, pose, [], xp, face=True, curve_radius=0.7, reverse=r) for r in (False, True))
    assert plain.keys() == backward.keys() and plain
    for i in plain:
        assert backward[i][0] <= plain[i][0] + 1e-9                            # never worse, and here the open floor wins all the same
        assert backward[i][1] == plain[i][1] or backward[i][0] < plain[i][0]
