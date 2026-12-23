"""alloc.find_frontiers (one pass) gives exactly langrobot_formation.frontiers.find_frontiers' output, and the
extract() built on it the same frontier map, on saved warehouse maps.

Fixture test/fixtures/warehouse_n2_maps.npz: merged /map at t = 60, 180, 300 s of
validation_logs/20261219/phase2_final/n2_warehouse_best/coverage_maps (warehouse, spread, n=2, best settings)."""
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import alloc  # noqa: E402
import logic  # noqa: E402
from langrobot_formation import frontiers as lf  # noqa: E402

XP = lf.ExploreParams(min_frontier_size=0.5, goal_clearance=0.6, corridor_clearance=0.35, view_distance=8.0,
                      min_goal_distance=1.5, loop_margin=0.3, loop_max_unknown=0.7, turn_radius=0.8)
MAPS = np.load(os.path.join(HERE, 'fixtures', 'warehouse_n2_maps.npz'))
NAMES = [k for k in MAPS.files if not k.endswith('_info')]


def grid(data, info):
    h, w = data.shape
    return lf.OccGrid.from_msg_data(data.ravel().tolist(), w, h, float(info[0]), float(info[1]), float(info[2]),
                                    XP.free_threshold, XP.occupied_threshold)


@pytest.mark.parametrize('name', NAMES)
def test_one_pass_frontiers_are_identical(name):
    g = grid(MAPS[name], MAPS[name + '_info'])
    old, new = lf.find_frontiers(g, XP.min_frontier_size), alloc.find_frontiers(g, XP.min_frontier_size)
    assert len(old) == len(new) > 0
    for a, b in zip(old, new, strict=False):
        assert np.array_equal(a.cells, b.cells)
        assert a.centroid == b.centroid and a.rep == b.rep and a.size_m == b.size_m


@pytest.mark.parametrize('name', NAMES)
def test_rank_and_assignment_are_unchanged(name, monkeypatch):
    """The whole pipeline: same ranking for robots at the spread-layout starts with the old and the new extractor."""
    data, info = MAPS[name], MAPS[name + '_info']
    g = grid(data, info)
    plan, _ = logic.gap_fill(data, logic.PLAN_MAX_GAP_CELLS, logic.PLAN_OCC_MARGIN_CELLS)
    p = grid(plan, info)
    new = alloc.extract(g, XP, p)
    monkeypatch.setattr(alloc, 'find_frontiers', lf.find_frontiers)
    old = alloc.extract(g, XP, p)
    assert old.keys == new.keys and old.gain_m2 == new.gain_m2
    ranked = 0
    for pose in [(-10.0, 9.0, 0.0), (17.5, -7.0, 1.5708)]:          # start_layouts.yaml warehouse spread 1-2
        r = alloc.rank(new, pose, [], XP)
        assert alloc.rank(old, pose, [], XP) == r
        ranked += len(r)
    assert ranked > 0                                                # not trivially equal (empty rankings)
