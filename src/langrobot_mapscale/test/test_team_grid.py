"""logic.team_grid: teammates for the collision check of a robot that does not see all round (Gazebo run n7_rgbd_wedge_w2 2026-12-23: ghosts)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import logic  # noqa: E402

L, W = 0.34, 0.20


def at(grid, origin, x, y):
    return grid[int((y - origin[1]) / logic.TEAM_GRID_RES), int((x - origin[0]) / logic.TEAM_GRID_RES)]


def test_a_teammate_is_where_it_is_now_and_nowhere_else():
    before, o = logic.team_grid((3.2, -1.0, 0.0), [(4.0, -1.0, 0.0)], L, W)
    after, p = logic.team_grid((3.3, -1.0, 0.0), [(4.0, 0.5, math.pi / 2)], L, W)
    assert o == p                                                              # the grid only moves in whole steps
    assert at(before, o, 4.0, -1.0) == 100 and at(after, p, 4.0, -1.0) == 0    # no ghost
    assert at(after, p, 4.0, 0.5) == 100 and at(after, p, 4.0, 0.65) == 100 and at(after, p, 4.15, 0.5) == 0       # it stands across now
    assert 25 <= (after == 100).sum() <= 45                                    # 0.34 x 0.20 m in cells of 5 cm, without holes


def test_the_grid_covers_the_local_costmap_everywhere():
    for x in (-7.49, -0.5, 0.0, 0.49, 0.51, 12.3):
        grid, o = logic.team_grid((x, x, 0.0), [], L, W)
        assert not grid.any()
        assert all(v <= x - 2.0 and v + grid.shape[0] * logic.TEAM_GRID_RES >= x + 2.0 for v in o)


def test_a_far_teammate_changes_nothing():
    assert not logic.team_grid((0.0, 0.0, 0.0), [(9.0, 0.0, 0.0)], L, W)[0].any()
