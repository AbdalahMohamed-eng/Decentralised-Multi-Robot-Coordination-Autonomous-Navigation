"""Batched line of sight in alloc.rank (approved 2026-12-19): identical rankings to the one-ray-at-a-time version on
recorded merged maps (test/data/rank_maps.npz: the 1/2/7 campaign n7 run at t+600 s and the Phase 2 warehouse n2 check
g2 at t+30 s, see the *_source entries)."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'langrobot_mapscale'))
import alloc  # noqa: E402
from langrobot_formation.frontiers import FREE, ExploreParams, OccGrid, line_of_sight  # noqa: E402

DATA = np.load(os.path.join(HERE, 'data', 'rank_maps.npz'))
XP = ExploreParams(min_frontier_size=0.5, goal_clearance=0.6, corridor_clearance=0.35, view_distance=8.0,
                   min_goal_distance=1.5, loop_margin=0.3, loop_max_unknown=0.7, turn_radius=0.8)   # allocator.py


def grid(tag):
    d, (res, ox, oy) = DATA[tag + '_map'], DATA[tag + '_info']
    return OccGrid.from_msg_data(d.ravel().tolist(), d.shape[1], d.shape[0], float(res), float(ox), float(oy),
                                 XP.free_threshold, XP.occupied_threshold)


def check(tag, robots):
    g = grid(tag)
    fm = alloc.extract(g, XP)
    poses = [tuple(p) for p in DATA[tag + '_poses']]
    assert fm.frontiers
    ranked = 0
    for i in robots:
        mates = [p[:2] for k, p in enumerate(poses) if k != i]
        new = alloc.rank(fm, poses[i], mates, XP)
        assert new == alloc.rank(fm, poses[i], mates, XP, _scalar_los=True), (tag, i)
        ranked += len(new)
    assert ranked > 0


def test_rank_identical_on_the_warehouse_map():
    check('n2_warehouse', range(len(DATA['n2_warehouse_poses'])))


def test_rank_identical_on_the_n7_campaign_map():
    check('n7_factory', [0, 3])


def test_line_of_sight_many_equals_line_of_sight():
    rng = np.random.default_rng(7)
    for tag in ('n7_factory', 'n2_warehouse'):
        g = grid(tag)
        pts = np.argwhere(g.state == FREE)
        a = pts[rng.choice(len(pts), 2000)]
        for b in pts[rng.choice(len(pts), 10)]:
            want = np.array([line_of_sight(g, tuple(x), tuple(b)) for x in a])
            assert (alloc.line_of_sight_many(g.state, a, tuple(b)) == want).all()
            assert want.any() and not want.all()   # both outcomes occur
