"""Regression: after a Nav2 ABORTED the same frontier must not be offered to that robot again (by frontier key).
Data: robot2's aborts in validation_logs/20261219/phase2_rerun/r2_warehouse_spread_n2_planning/exploration_robot2.json
(goal ids 26, 28, 31, 33, 35: one frontier centroid (16.94, 7.63), five different goals)."""
import math
import os
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'langrobot_mapscale'))
import alloc  # noqa: E402

CENTROID = (16.94, 7.63)
GOALS = [(18.88, 4.72), (17.57, 5.67), (19.48, 5.17), (18.52, 4.03), (17.48, 3.38)]
BLACKLIST_RADIUS = 0.75          # frontiers.ExploreParams.blacklist_radius


def frontier_map():
    other = (2.0, 2.0)
    return SimpleNamespace(keys=[alloc.key_of(CENTROID), alloc.key_of(other)])


def test_goal_area_blacklist_alone_lets_the_aborted_frontier_back():
    """Documents the bug: most later goals lie outside the 0.75 m disc of every earlier failed goal."""
    escaped = sum(all(math.dist(g, b) > BLACKLIST_RADIUS - 1e-9 for b in GOALS[:k]) for k, g in enumerate(GOALS) if k)
    assert escaped >= 3


def test_one_abort_blacklists_the_frontier_key_for_that_robot_only():
    fm, bl = frontier_map(), alloc.FrontierBlacklist(enabled=True)
    assert bl.allowed('robot2', fm, [0, 1]) == [0, 1]
    bl.on_result('robot2', alloc.key_of(CENTROID), 'ABORTED')
    assert bl.allowed('robot2', fm, [0, 1]) == [1]          # fails before the fix: frontier 0 was offered again
    assert bl.allowed('robot1', fm, [0, 1]) == [0, 1]       # another robot may still take it


def test_blacklist_lasts_until_that_robots_next_success():
    fm, bl = frontier_map(), alloc.FrontierBlacklist(enabled=True)
    bl.on_result('robot2', alloc.key_of(CENTROID), 'ABORTED')
    bl.on_result('robot2', alloc.key_of((2.0, 2.0)), 'REJECTED')   # a refusal does not black-list the key
    assert bl.allowed('robot2', fm, [0, 1]) == [1]
    bl.on_result('robot2', alloc.key_of((2.0, 2.0)), 'SUCCEEDED')
    assert bl.allowed('robot2', fm, [0, 1]) == [0, 1]


def test_disabled_reproduces_the_old_behaviour():
    fm, bl = frontier_map(), alloc.FrontierBlacklist(enabled=False)
    bl.on_result('robot2', alloc.key_of(CENTROID), 'ABORTED')
    assert bl.allowed('robot2', fm, [0, 1]) == [0, 1]


# ---------------------------------------------------------------- goal-area black-list expiry
# robot2 in validation_logs/20261219/unknown_env/u2_warehouse_spread_n2_plan_bl/exploration_robot2.json: six REJECTED
# goals (t_end, goal), no success; afterwards 48 'no_work' ticks until the run ended at about 346 s.
U2_ROBOT2 = [(53.5, (18.43, -3.67)), (63.0, (18.62, -2.83)), (73.5, (16.38, -6.03)), (89.5, (16.68, -2.98)),
             (100.5, (16.57, -2.23)), (114.5, (18.68, -2.08))]
EXPIRY_S = 120.0


def replay(expiry_s):
    bl = alloc.GoalAreaBlacklist(['robot1', 'robot2'], expiry_s)
    for t, goal in U2_ROBOT2:
        bl.add('robot2', goal, t)
    return bl


def test_without_expiry_robot2_stays_blacklisted_to_the_end_of_u2():
    """Documents the starvation: with no success the six areas are never forgotten."""
    assert len(replay(0.0).active('robot2', 346.0)) == 6


def test_expiry_forgets_failed_areas_so_a_robot_without_success_is_not_starved():
    bl = replay(EXPIRY_S)
    assert len(bl.active('robot2', 114.5)) == 6
    assert len(bl.active('robot2', 53.5 + EXPIRY_S + 0.1)) == 5      # the oldest is gone first
    assert bl.active('robot2', 114.5 + EXPIRY_S + 0.1) == []         # fails before the fix: all six remain
    assert bl.active('robot1', 400.0) == []


def test_success_still_clears_at_once():
    bl = replay(EXPIRY_S)
    bl.clear('robot2')
    assert bl.active('robot2', 115.0) == []
