"""Overlap reduction (feat/overlap-reduction): discounted gain, claim radius, stale-claim release. ROS-free."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale')]
import alloc  # noqa: E402
from langrobot_formation.frontiers import FREE, UNKNOWN, ExploreParams, OccGrid  # noqa: E402


def unit_grid(size=5):
    """size x size grid, 1 m cells, origin (0, 0): cell (r, c) has its centre at (c + 0.5, r + 0.5)."""
    return OccGrid(np.full((size, size), UNKNOWN, np.uint8), 1.0, 0.0, 0.0)


# ------------------------------------------------------------------ discounted gain
def test_discounted_gain_on_a_hand_counted_grid():
    g = unit_grid()
    unknown = np.ones((5, 5), bool)
    rep = (2, 2)                                   # centre (2.5, 2.5); radius 1 m = 1 cell: a plus of 5 cells
    assert alloc.info_gain_m2(unknown, g, rep, radius=1.0) == 5.0
    assert alloc.discounted_gain_m2(unknown, g, rep, [], 0.6, radius=1.0) == 5.0
    # a claim at the centre of the right-hand cell (3.5, 2.5) with view 0.6 m reveals exactly that one cell
    assert alloc.discounted_gain_m2(unknown, g, rep, [(3.5, 2.5)], 0.6, radius=1.0) == 4.0
    # view 1.1 m from (3.5, 2.5) reaches the centre cell (1.0 m) and the right cell, not the others (>= 1.41 m)
    assert alloc.discounted_gain_m2(unknown, g, rep, [(3.5, 2.5)], 1.1, radius=1.0) == 3.0
    # two claims add up; a claim far away changes nothing
    assert alloc.discounted_gain_m2(unknown, g, rep, [(3.5, 2.5), (1.5, 2.5)], 0.6, radius=1.0) == 3.0
    assert alloc.discounted_gain_m2(unknown, g, rep, [(40.0, 40.0)], 0.6, radius=1.0) == 5.0
    # known cells never count, discounted or not
    unknown[2, 1] = False
    assert alloc.discounted_gain_m2(unknown, g, rep, [(3.5, 2.5)], 0.6, radius=1.0) == 3.0


def test_discounted_gain_without_claims_equals_the_campaign_gain():
    rng = np.random.default_rng(7)
    g = OccGrid(np.zeros((300, 300), np.uint8), 0.05, -3.0, 2.0)
    unknown = rng.random((300, 300)) < 0.4
    for rep in [(150, 150), (5, 290), (299, 0), (100, 30)]:
        assert alloc.discounted_gain_m2(unknown, g, rep, [], 8.0) == alloc.info_gain_m2(unknown, g, rep)


# ------------------------------------------------------------------ claim radius
def test_claim_radius_exclusion_in_the_registry():
    for radius, granted in ((3.0, True), (6.0, False)):
        reg = alloc.ClaimRegistry(radius=radius)
        assert reg.grant('robot1', (0.0, 0.0), (0.0, -2.0, 0.0), 0.0) is not None
        # frontier 5 m from robot1's frontier, goal 5 m from robot1's goal: free at 3 m, owned at 6 m
        c = reg.grant('robot2', (5.0, 0.0), (5.0, -2.0, 0.0), 0.0)
        assert (c is not None) == granted
        assert reg.grant('robot3', (12.0, 0.0), (12.0, -2.0, 0.0), 0.0) is not None     # 7 m away: always free


class _F:
    def __init__(self, centroid):
        self.centroid = centroid


class _FM:
    def __init__(self, centroids):
        self.frontiers = [_F(c) for c in centroids]


def test_claim_radius_exclusion_within_one_assignment_round():
    fm = _FM([(0.0, 0.0), (5.0, 0.0), (20.0, 0.0)])
    cands = {'robot1': {0: (1.0, (0.0, -1.0, 0.0))},
             'robot2': {1: (2.0, (5.0, -1.0, 0.0)), 2: (9.0, (20.0, -1.0, 0.0))}}
    near = {r: i for r, i, *_ in alloc.assign(cands, fm, 3.0)}
    far = {r: i for r, i, *_ in alloc.assign(cands, fm, 6.0)}
    assert near == {'robot1': 0, 'robot2': 1}          # campaign radius: robot2 takes the cheap one 5 m away
    assert far == {'robot1': 0, 'robot2': 2}           # 6 m: the frontier 5 m away is closed, robot2 goes elsewhere
    assert alloc.assign(cands, fm) == alloc.assign(cands, fm, alloc.CLAIM_RADIUS)


# ------------------------------------------------------------------ ranking with the new options
def room():
    """10 x 6 m free room, unknown beyond x = 10 m, walls elsewhere left unknown-free as needed."""
    st = np.full((140, 260), UNKNOWN, np.uint8)
    st[20:120, 20:200] = FREE
    return OccGrid(st, 0.05, 0.0, 0.0)


def test_rank_defaults_and_gain_options():
    xp = ExploreParams(min_frontier_size=0.5, goal_clearance=0.6, corridor_clearance=0.35, view_distance=8.0,
                       min_goal_distance=1.5, loop_margin=0.3, loop_max_unknown=0.7, turn_radius=0.8)
    fm = alloc.extract(room(), xp)
    assert fm.frontiers and fm.open_unknown is not None
    pose = (3.0, 3.5, 0.0)
    base = alloc.rank(fm, pose, [], xp)
    assert base
    assert alloc.rank(fm, pose, [], xp, (), alloc.GAIN_WEIGHT, None) == base          # defaults = campaign
    heavy = alloc.rank(fm, pose, [], xp, (), 0.25)
    for i, (cost, goal) in base.items():
        assert math.isclose(heavy[i][0], cost - 0.15 * fm.gain_m2[i]) and heavy[i][1] == goal
    # every frontier fully inside another robot's view: discounted gain 0, cost = pure path cost
    gains = alloc.discounted_gains(fm, [(6.5, 3.5)], 50.0)
    assert all(v == 0.0 for v in gains)
    flat = alloc.rank(fm, pose, [], xp, (), 0.1, gains)
    assert all(math.isclose(flat[i][0], c + 0.1 * fm.gain_m2[i]) for i, (c, _) in base.items())
    # offered() applies MIN_GAIN_M2 to the gain it is given
    assert alloc.offered(fm, lambda k: False, alloc.ClaimRegistry(), 'robot1', gains) == []


# ------------------------------------------------------------------ stale-claim release
def test_stale_release_needs_three_consecutive_low_ticks():
    mon = alloc.StaleClaimMonitor(min_gain=2.0, ticks=3)
    assert mon.update({1: 1.0, 2: 9.0}) == []
    assert mon.update({1: 1.0, 2: 9.0}) == []
    assert mon.update({1: 5.0, 2: 9.0}) == []          # one good tick resets the count (no thrashing)
    assert mon.update({1: 1.0, 2: 1.9}) == []
    assert mon.update({1: 1.0, 2: 1.9}) == []
    assert sorted(mon.update({1: 1.0, 2: 1.9})) == [1, 2]
    assert mon.update({1: 1.0}) == []                  # released claims start from zero if they were still reported
    mon.update({3: 0.0})
    assert 1 not in mon.low and 3 in mon.low           # counts of claims that ended elsewhere are dropped


def test_claim_gain_follows_the_map_and_the_other_claims():
    xp = ExploreParams(min_frontier_size=0.5, view_distance=8.0)
    fm = alloc.extract(room(), xp)
    f = max(fm.frontiers, key=lambda f: f.size_m)
    reg = alloc.ClaimRegistry()
    c = reg.grant('robot1', f.centroid, (f.centroid[0] - 2.0, f.centroid[1], 0.0), 0.0, fm.grid.to_xy(*f.rep))
    plain = alloc.claim_gain_m2(fm.grid, c, [], 8.0, False)
    assert plain >= alloc.MIN_GAIN_M2
    assert plain == fm.gain_m2[fm.frontiers.index(f)]                  # same cell, same map: the grant-time gain
    assert alloc.claim_gain_m2(fm.grid, c, [], 8.0, True) == plain
    assert alloc.claim_gain_m2(fm.grid, c, [c.rep], 8.0, True) == 0.0  # another claim covers the whole disc
    # the area gets mapped: the same claim on a fully known map has no gain left
    done = OccGrid(np.full_like(fm.grid.state, FREE), fm.grid.res, fm.grid.ox, fm.grid.oy)
    assert alloc.claim_gain_m2(done, c, [], 8.0, False) == 0.0


def test_claim_gain_on_a_crop_equals_the_whole_grid_gain():
    """Regression for the stale-check cost fix: the crop must not change the number (borders included)."""
    rng = np.random.default_rng(3)
    st = rng.choice([UNKNOWN, FREE, 2], size=(260, 300), p=[0.45, 0.45, 0.10]).astype(np.uint8)
    st[40:120, 60:200] = UNKNOWN                     # a large unknown block, so the opening keeps something
    st[150:230, 20:110] = FREE
    g = OccGrid(st, 0.05, -2.0, 1.0)
    _, open_unknown = alloc.effective_free(g)
    others = [(3.0, 4.5), (9.0, 9.0)]
    # (80, 260) and (220, 130): the rim of the 5 m disc cuts through the unknown block, where a crop without the
    # 2-cell margin would erode the rim cells
    for rep in [(80, 100), (0, 0), (259, 299), (5, 150), (130, 2), (200, 60), (45, 290), (80, 260), (220, 130)]:
        claim = alloc.Claim('robot1', g.to_xy(*rep), (0.0, 0.0, 0.0), 0.0, 1.0, 1, g.to_xy(*rep))
        assert alloc.claim_gain_m2(g, claim, [], 8.0, False) == alloc.info_gain_m2(open_unknown, g, rep)
        assert alloc.claim_gain_m2(g, claim, others, 8.0, True) == \
            alloc.discounted_gain_m2(open_unknown, g, rep, others, 8.0)
