import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), os.path.join(HERE, '..', 'eval')]
import alloc  # noqa: E402
import logic  # noqa: E402


def canvas():
    return np.full((100, 100), -1, np.int8)


def put(c, data, pose):
    return logic.resample_into(c, np.array(data, np.int8), 0.1, (0.0, 0.0), pose, 0.1, (0.0, 0.0))


def test_spawn_pose_places_the_grid():
    c = put(canvas(), [[100]], (2.0, 3.0, 0.0))
    assert c[30, 20] == 100 and (c >= 0).sum() == 1
    # yaw +90 deg: the local +x axis points to world +y
    c = put(canvas(), [[0, 100]], (5.0, 5.0, math.pi / 2))
    assert c[51, 49] == 100 and c[50, 49] == 0


def test_occupied_over_free_over_unknown():
    c = put(canvas(), [[0, 100, -1]], (1.0, 1.0, 0.0))
    put(c, [[100, 0, -1]], (1.0, 1.0, 0.0))
    assert list(c[10, 10:13]) == [100, 100, -1]


def test_crop_never_shrinks():
    a = logic.grow_crop(np.array([50]), np.array([60]), None)
    b = logic.grow_crop(np.array([55]), np.array([200]), a)
    assert b[0] <= a[0] and b[1] >= a[1] and b[3] > a[3]


def test_scan_filter_removes_only_the_teammate():
    out, n = logic.filter_ranges([2.0, 2.0], 0.0, math.pi / 2, (0.0, 0.0, 0.0), [(2.0, 0.0)], 0.3)
    assert n == 1 and math.isinf(out[0]) and out[1] == 2.0


def test_completion_stop_needs_k_quiet_allocator_reports():
    stop = alloc.CompletionStop(ticks=3)
    quiet = {'extracted': True, 'candidates': 0}
    assert not stop.update(1.0, quiet, 1.0, [False, False])
    assert not stop.update(2.0, quiet, 2.0, [False, False])
    assert stop.update(3.0, quiet, 3.0, [False, False])                        # third quiet tick in a row
    stop = alloc.CompletionStop(ticks=2)
    assert not stop.update(1.0, quiet, 1.0, [False])
    assert not stop.update(2.0, quiet, 2.0, [True])                            # a robot drives: streak reset
    assert not stop.update(3.0, quiet, 3.0, [False])
    assert not stop.update(4.0, {'extracted': True, 'candidates': 2}, 4.0, [False])   # work left
    assert not stop.update(5.0, quiet, 5.0, [False])
    assert not stop.update(9.0, quiet, 5.0, [False])                           # an old report counts only once
    assert not stop.update(10.0, {'extracted': False, 'candidates': None}, 10.0, [False])  # nothing extracted
    assert not stop.update(11.0, None, None, [False])


def test_mission_ends_soon_when_every_region_is_closed():
    """Every mission of 2026-12-22 waited 30 s at its end with all regions closed."""
    for all_done, need in ((True, alloc.ALL_DONE_TICKS), (False, 30)):
        stop, t = alloc.CompletionStop(30), 0
        while not stop.update(float(t), {'extracted': True, 'candidates': 0, 'all_done': all_done}, float(t), [False]):
            t += 1
        assert t + 1 == need
    stop = alloc.CompletionStop(30)
    for t in range(40):                                         # a robot that still drives, or a late frontier, starts it again
        assert not stop.update(float(t), {'extracted': True, 'candidates': int(t % 8 == 0), 'all_done': True}, float(t), [False])


def test_the_time_that_nobody_had_a_goal_counts_for_the_end():
    """n7_ware_v1 (Gazebo 2026-12-25): 17 s without a goal until the picture round was over, then 10 s more."""
    for quiet, need in ((0.0, alloc.ALL_DONE_TICKS), (4.0, alloc.ALL_DONE_TICKS - 4), (17.0, alloc.SETTLED_TICKS)):
        stop, t = alloc.CompletionStop(30), 0
        while not stop.update(float(t), {'extracted': True, 'candidates': 0, 'all_done': True, 'quiet_s': quiet}, float(t), [False]):
            t += 1
        assert t + 1 == need
    stop = alloc.CompletionStop(30)
    assert not any(stop.update(float(t), {'extracted': True, 'candidates': 0, 'quiet_s': 99.0}, float(t), [False]) for t in range(29)), 'work is left'


def test_completion_stop_counts_allocator_reports_not_coordinator_ticks():
    """Regression (g2, validation_logs/20261219/phase2): the allocator took 4.5 s per tick in the warehouse, so a
    report was older than 2.5 s on most 1 Hz coordinator checks; the streak reset every time and the rule could never
    fire although no frontier was assignable for 800 s. The rule counts allocator reports (its ticks)."""
    stop = alloc.CompletionStop(ticks=3)
    quiet = {'extracted': True, 'candidates': 0}
    fired = False
    for k in range(20):                     # coordinator at 1 Hz, a new allocator report every 4.5 s
        t = 30.0 + k
        report_t = 30.0 + 4.5 * int(k / 4.5)
        fired |= stop.update(t, quiet, report_t, [False, False])
        if fired:
            break
    assert fired and t >= 30.0 + 2 * 4.5     # the third report
    stop = alloc.CompletionStop(ticks=2)
    assert not stop.update(1.0, quiet, 1.0, [False])
    assert not stop.update(2.0, quiet, 1.0, [False])            # same report again: not a second tick
    assert stop.update(3.0, quiet, 3.0, [False])


def test_coverage_estimate_ignores_sealed_unknown():
    a = np.full((10, 10), -1, np.int8)
    a[0, :] = a[-1, :] = a[:, 0] = a[:, -1] = 100       # closed walls around 8 x 8 cells
    a[1:9, 1:5] = 0                                     # 32 free cells, 32 unknown cells inside, touching them
    est, free, open_unknown = logic.coverage_estimate(a)
    assert (free, open_unknown) == (32, 32) and est == 0.5
    b = np.full((12, 12), -1, np.int8)                  # the same room inside an unknown band: band is sealed off
    b[1:11, 1:11] = a
    assert logic.coverage_estimate(b)[1:] == (32, 32)
    assert logic.coverage_estimate(np.full((4, 4), -1, np.int8)) == (None, 0, 0)


def test_registration_recovers_a_known_offset():
    import score
    import worldmap as w
    g = w.Grid(np.zeros((200, 200), np.int8), 0.05, (0.0, 0.0))
    g.data[40, 20:180] = 100
    g.data[20:180, 150] = 100
    g.data[120, 40:100] = 100
    rows, cols = np.nonzero(g.data)
    xy = np.stack([(cols + 0.5) * 0.05 - 0.10, (rows + 0.5) * 0.05 + 0.15], axis=1)
    import cv2
    dist = cv2.distanceTransform((g.data != 100).astype(np.uint8), cv2.DIST_L2, 5) * 0.05
    dx, dy, yaw = score.register(xy, np.array([5.0, 5.0]), dist, g)
    assert abs(dx - 0.10) < 0.03 and abs(dy + 0.15) < 0.03 and abs(yaw) < math.radians(0.3)


def test_two_robot_maps_are_compared_with_each_other_and_not_with_the_true_walls():
    """n7_fact_dc4 (Gazebo 2026-12-26): 0.33 m between two maps whose robots were never more than 0.09 m from where they believed to be. The walls count as
    solid blocks there, and one straight wall of 16 m fits at any shift along it."""
    import score
    a = np.zeros((400, 400), bool)
    a[40, 40:360] = a[40:360, 300] = True
    b = np.roll(a, (2, -4), (0, 1))                                          # 0.10 m up, 0.20 m to the left
    dx, dy, yaw, n = score.map_shift(a, b, 0.05, (0.0, 0.0))
    assert (dx, dy) == (pytest.approx(-0.20, abs=0.03), pytest.approx(0.10, abs=0.03)) and abs(yaw) < math.radians(0.3) and n > 600
    wall, piece = np.zeros((400, 400), bool), np.zeros((400, 400), bool)
    wall[40, 40:360], piece[40, 60:346] = True, True                         # the same wall, each robot has seen another part of it
    assert math.hypot(*score.map_shift(wall, piece, 0.05, (0.0, 0.0))[:2]) < 0.03
    piece[40, 150:] = False
    assert score.map_shift(wall, piece, 0.05, (0.0, 0.0)) is None, 'too little in common'


def test_claims_are_exclusive_and_leased():
    reg = alloc.ClaimRegistry(lease=100.0, radius=3.0)
    assert reg.grant('robot1', (10.0, 10.0), (9.0, 10.0, 0.0), 0.0) is not None
    assert reg.grant('robot2', (11.0, 11.0), (12.0, 11.0, 0.0), 1.0) is None      # near robot1's frontier
    assert reg.grant('robot2', (20.0, 10.0), (10.5, 10.0, 0.0), 1.0) is None      # goal inside robot1's area
    assert reg.grant('robot1', (30.0, 3.0), (30.0, 3.0, 0.0), 1.0) is None        # one claim per robot
    assert reg.grant('robot2', (20.0, 10.0), (19.0, 10.0, 0.0), 1.0) is not None
    assert reg.expired(99.0) == [] and set(reg.expired(100.5)) == {'robot1'}
    reg.release('robot1')
    assert reg.grant('robot3', (11.0, 11.0), (12.0, 11.0, 0.0), 2.0) is not None  # free again after release


class _F:
    def __init__(self, c):
        self.centroid = c


class _FM:
    frontiers = [_F((5.0, 5.0)), _F((6.0, 5.0)), _F((20.0, 5.0))]


def test_assignment_gives_each_frontier_to_one_robot():
    cands = {'robot1': {0: (1.0, (5.0, 4.0, 0)), 1: (1.5, (6.0, 4.0, 0)), 2: (9.0, (20.0, 4.0, 0))},
             'robot2': {0: (1.2, (5.0, 4.0, 0)), 1: (1.1, (6.0, 4.0, 0)), 2: (8.0, (20.0, 4.0, 0))}}
    got = {r: i for r, i, _, _ in alloc.assign(cands, _FM())}
    # robot1 takes the cheapest pair; 0 and 1 are 1 m apart, so robot2 must go to the far frontier
    assert got == {'robot1': 0, 'robot2': 2}


def test_plateau_stop_is_size_independent():
    stop = alloc.PlateauStop(eps_m2=2.0, window_s=100.0, min_attempts=3)
    assert not stop.update(0, 10.0, 0)
    assert not stop.update(50, 30.0, 1)               # still growing
    assert not stop.update(149, 30.5, 5)              # 99 s since the last growth above eps
    assert stop.update(151, 31.0, 5)                  # 101 s: stop
    late = alloc.PlateauStop(eps_m2=2.0, window_s=100.0, min_attempts=3)
    assert not late.update(0, 10.0, 0) and not late.update(500, 10.0, 2)   # too few attempts: no stop
    assert late.update(501, 10.0, 3)


def test_frontier_extraction_and_gain():
    import numpy as np
    from langrobot_formation.frontiers import ExploreParams, OccGrid
    data = np.full((120, 120), -1, np.int8)
    data[40:80, 0:60] = 0                              # free room, its right side is open to unknown
    data[39, 0:60] = data[80, 0:60] = 100
    data[40:80, 0] = 100
    g = OccGrid.from_msg_data(data.ravel().tolist(), 120, 120, 0.05, 0.0, 0.0)
    fm = alloc.extract(g, ExploreParams(min_frontier_size=0.5))
    assert len(fm.frontiers) == 1 and fm.gain_m2[0] > alloc.MIN_GAIN_M2
    closed = data.copy()
    closed[40:80, 60] = 100                            # wall the opening: nothing left to explore
    g2 = OccGrid.from_msg_data(closed.ravel().tolist(), 120, 120, 0.05, 0.0, 0.0)
    assert alloc.extract(g2, ExploreParams(min_frontier_size=0.5)).frontiers == []


def test_cluster_filter_removes_a_robot_sized_cluster_whose_published_pose_is_off():
    # a teammate 2 m ahead (rays 8..12 hit it at 2.0 m), a wall 3 m ahead on the rest; published pose 0.6 m off
    n = 21
    rng = [3.0] * n
    for i in range(9, 12):
        rng[i] = 2.0
    inc = math.radians(1.0)
    out, k = logic.filter_ranges(rng, -10 * inc, inc, (0, 0, 0), [(2.0, 0.6)], 0.3)
    assert k == 0                                         # the disc misses: the old filter keeps the teammate
    out2, k2 = logic.filter_clusters(rng, -10 * inc, inc, (0, 0, 0), [(2.0, 0.6)])
    assert k2 == 3 and np.isinf(out2[9:12]).all() and np.isfinite(out2[:9]).all()


def test_cluster_filter_keeps_a_wall_next_to_a_teammate():
    inc = math.radians(1.0)
    rng = [2.0] * 60                                       # a 2 m wall: far longer than a robot
    out, k = logic.filter_clusters(rng, -30 * inc, inc, (0, 0, 0), [(2.0, 0.0)])
    assert k == 0 and np.isfinite(out).all()


def test_cluster_filter_ignores_clusters_far_from_every_published_pose():
    inc = math.radians(1.0)
    rng = [float('inf')] * 21
    rng[10] = 2.0                                          # a pole, 5 m from the only published teammate
    out, k = logic.filter_clusters(rng, -10 * inc, inc, (0, 0, 0), [(2.0, 5.0)])
    assert k == 0
