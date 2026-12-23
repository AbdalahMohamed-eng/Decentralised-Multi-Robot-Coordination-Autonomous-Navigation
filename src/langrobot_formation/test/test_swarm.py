"""Offline tests (no ROS, no Gazebo) for random deployment, assembly planning/tracking and
frontier exploration logic, on the real langrobot_rooms world file.

These check the algorithms with an ideal kinematic model and an ideal 2D ray-cast LiDAR.
They are NOT simulation tests; see docs/SWARM_EXPLORATION.md for the Gazebo results.
"""
import math
import os

import numpy as np
import pytest
import yaml

from langrobot_formation.assembly_planner import AssemblyPlanner, PathTracker, TrackerParams, wrap
from langrobot_formation.frontiers import (FREE, OCCUPIED, UNKNOWN, ExploreParams, OccGrid, coverage,
                                           find_frontiers, frontier_key, path_is_safe, select_goal,
                                           write_map)
from langrobot_formation.prior_map import (column_slots, deployment, load_prior_map, parse_sdf_obstacles,
                                           reachable_mask, validate_rendezvous)

HERE = os.path.dirname(__file__)
BRINGUP = os.path.join(HERE, '..', '..', 'langrobot_bringup')
WORLD = os.path.join(BRINGUP, 'worlds', 'langrobot_rooms.sdf')
CFG = yaml.safe_load(open(os.path.join(BRINGUP, 'config', 'swarm.yaml')))
WHEELBASE, MAX_STEER = 0.23529, 0.373302


@pytest.fixture(scope='module')
def prior():
    pm = CFG['prior_map']
    return load_prior_map(WORLD, pm['bounds'], pm['resolution'])


def test_world_parsed(prior):
    obs = parse_sdf_obstacles(WORLD)
    assert len(obs) == 21                      # 17 walls, 3 crates, 1 pillar
    assert prior.clearance_at(4.0, 7.0) == 0.0  # pillar
    assert prior.clearance_at(11.0, 3.5) > 0.9  # corridor centre (2.2 m wide)
    # 0.6 m door: too narrow for the planner footprint (needs 0.265 m clearance)
    assert prior.clearance_at(8.0, 9.3) < CFG['assembly']['plan_clearance']


@pytest.mark.parametrize('seed', [1, 2, 3, 4, 5, 6, 7, 8])
def test_deployment_valid(prior, seed):
    poses, grid, slots = deployment(CFG, WORLD, seed)
    assert len(poses) == 7
    reach = reachable_mask(grid, slots[0][:2], CFG['assembly']['plan_clearance'])
    for i, (x, y, _yaw) in enumerate(poses):
        assert grid.clearance_at(x, y) >= CFG['deployment']['clearance']
        r, c = grid.world_to_cell(x, y)
        assert reach[r, c], 'spawn not connected to the assembly point'
        for x2, y2, _ in poses[i + 1:]:
            assert math.hypot(x - x2, y - y2) >= CFG['deployment']['min_separation']


def test_deployment_reproducible_and_seed_dependent():
    a, _, _ = deployment(CFG, WORLD, 3)
    b, _, _ = deployment(CFG, WORLD, 3)
    c, _, _ = deployment(CFG, WORLD, 4)
    assert a == b
    assert a != c


def test_rendezvous_validation(prior):
    slots = column_slots((6.6, 3.5, 0.0), 6, 0.8)
    validate_rendezvous(prior, slots, 0.5)
    with pytest.raises(ValueError):            # column would run through the pillar / crate
        validate_rendezvous(prior, column_slots((5.0, 7.0, 0.0), 6, 0.8), 0.5)


def _drive(tracker, pose, dt=0.05, t_max=300.0):
    """Ideal Ackermann kinematics with the real steering limit."""
    x, y, yaw = pose
    t, max_ct, trace = 0.0, 0.0, []
    while not tracker.done and t < t_max:
        v, w = tracker.step((x, y, yaw))
        if abs(v) > 1e-6:
            d = max(-MAX_STEER, min(MAX_STEER, math.atan(w * WHEELBASE / v)))
            w = v * math.tan(d) / WHEELBASE
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = wrap(yaw + w * dt)
        t += dt
        max_ct = max(max_ct, abs(tracker.cross_track))
        trace.append((x, y, yaw))
    return (x, y, yaw), t, max_ct, trace


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_sequential_assembly_reaches_all_slots(seed):
    poses, grid, slots = deployment(CFG, WORLD, seed)
    planner = AssemblyPlanner(grid)
    cur = list(poses)
    for i in range(7):
        others = [(p[0], p[1], CFG['assembly']['teammate_radius']) for j, p in enumerate(cur) if j != i]
        path = planner.plan(cur[i], slots[i], others)
        assert path is not None, f'robot {i}: no path'
        # Every path curvature respects the steering limit.
        for a, b in zip(path, path[1:], strict=False):
            ds = math.hypot(b[0] - a[0], b[1] - a[1])
            if ds > 1e-3:
                assert abs(wrap(b[2] - a[2])) / ds <= 1.0 / planner.p.min_radius + 1e-3
        end, t, max_ct, trace = _drive(PathTracker(path, TrackerParams(v_max=0.35)), cur[i])
        assert math.hypot(end[0] - slots[i][0], end[1] - slots[i][1]) < CFG['assembly']['position_tolerance']
        assert abs(wrap(end[2] - slots[i][2])) < CFG['assembly']['yaw_tolerance']
        assert max_ct < 0.3
        for x, y, _ in trace:                   # never closer than 0.4 m to a parked teammate
            assert min(math.hypot(x - o[0], y - o[1]) for o in others) > 0.4
            assert grid.clearance_at(x, y) > 0.15
        cur[i] = end


def _grid(state, res=0.1):
    return OccGrid(np.array(state, dtype=np.uint8), res, 0.0, 0.0)


def test_frontier_detection():
    st = np.full((40, 60), UNKNOWN, dtype=np.uint8)
    st[5:35, 5:30] = FREE
    st[4, 4:31] = st[35, 4:31] = OCCUPIED
    st[4:36, 4] = OCCUPIED                       # open towards +x at column 30
    fr = find_frontiers(_grid(st), 0.5)
    assert len(fr) == 1
    assert abs(fr[0].centroid[0] - 2.95) < 0.11  # column 29 centre


def test_goal_respects_clearance_and_line_of_sight():
    st = np.full((60, 120), UNKNOWN, dtype=np.uint8)
    st[4:56, 4:51] = OCCUPIED                   # walls of a big room (4.5 m x 5 m) ...
    st[5:55, 5:50] = FREE
    st[26:34, 50:115] = OCCUPIED                # ... and of a 0.6 m wide corridor into unknown
    st[27:33, 50:115] = FREE
    g = _grid(st)
    p = ExploreParams(goal_clearance=0.9, corridor_clearance=0.35, view_distance=6.0, min_goal_distance=0.5)
    sel = select_goal(g, (2.5, 3.0, 0.0), [], p)
    corridor_end = [f for f in sel.frontiers if f.centroid[0] > 9.0]
    assert corridor_end, 'frontier at the corridor end expected'
    # Too narrow to enter (0.6 m) and its end is > view_distance from the room -> no goal for it.
    assert all(f.goal is None for f in corridor_end)
    if sel.goal is not None:
        assert sel.clearance[g.to_cell(*sel.goal[:2])] >= 0.9


def test_teammates_block_the_way_back():
    # Two 6 m x 6 m rooms joined by a 1.2 m wide corridor; both rooms open at their far ends.
    st = np.full((60, 260), UNKNOWN, dtype=np.uint8)
    st[0:60, 5:255] = OCCUPIED
    st[2:58, 6:66] = FREE                        # room W  (x 0.6-6.6)
    st[24:36, 66:190] = FREE                     # corridor (x 6.6-19, y 2.4-3.6)
    st[2:58, 190:250] = FREE                     # room E  (x 19-25)
    st[2:58, 5] = FREE                           # open far walls
    st[2:58, 250:255] = FREE
    g = _grid(st)
    p = ExploreParams(goal_clearance=0.5, corridor_clearance=0.35, view_distance=8.0, min_goal_distance=0.5,
                      teammate_radius=0.4)
    leader = (15.0, 3.0, 0.0)                    # in the corridor heading east, column behind it
    column = [(15.0 - 0.8 * k, 3.0) for k in range(1, 7)]
    sel = select_goal(g, leader, column, p)
    assert sel.goal is not None
    assert sel.goal[0] > 15.0, 'the goal must be ahead of the leader, not through its column'
    without_column = select_goal(g, leader, [], p)
    assert without_column.reachable_mask[g.to_cell(3.0, 3.0)], 'west room reachable without the column'
    assert not sel.reachable_mask[g.to_cell(3.0, 3.0)], 'the column blocks the corridor behind'


def test_path_safety_check():
    st = np.full((30, 30), FREE, dtype=np.uint8)
    st[:, 20:] = UNKNOWN
    g = _grid(st)
    from scipy import ndimage
    clr = ndimage.distance_transform_edt(g.state == FREE) * g.res
    ok, _ = path_is_safe(g, clr, [(0.5 + 0.1 * i, 1.5) for i in range(10)], 0.3)
    assert ok
    ok, bad = path_is_safe(g, clr, [(0.5 + 0.1 * i, 1.5) for i in range(25)], 0.3)
    assert not ok and bad[0] > 1.6


def _raycast(prior, state, x, y, rng=10.0, beams=360):
    for a in np.linspace(-math.pi, math.pi, beams, endpoint=False):
        ca, sa = math.cos(a), math.sin(a)
        for d in np.arange(0.0, rng, prior.res):
            r, c = prior.world_to_cell(x + d * ca, y + d * sa)
            if not prior.inside(r, c):
                break
            if prior.occ[r, c]:
                state[r, c] = OCCUPIED
                break
            if state[r, c] == UNKNOWN:
                state[r, c] = FREE


def test_ideal_exploration_terminates_with_full_reachable_coverage(prior):
    """Ideal LiDAR + ideal motion in the rooms world: exploration ends by itself, covers the
    reachable space, and never sends the leader into the closet or the dead-end corridor."""
    st = np.full(prior.occ.shape, UNKNOWN, dtype=np.uint8)
    g = OccGrid(st, prior.res, prior.ox, prior.oy)
    e = CFG['exploration']
    p = ExploreParams(goal_clearance=e['goal_clearance'], corridor_clearance=e['corridor_clearance'],
                      view_distance=e['view_distance'], min_goal_distance=e['min_goal_distance'])
    pose = tuple(CFG['assembly']['rendezvous'])
    attempts = {}
    goals = []
    max_att = CFG['exploration']['max_observations_per_frontier']
    prev = pose
    for _ in range(60):
        # SLAM integrates scans along the whole drive, not only at the goal: scan every 0.5 m.
        n = max(1, int(math.hypot(pose[0] - prev[0], pose[1] - prev[1]) / 0.5))
        for k in range(1, n + 1):
            _raycast(prior, st, prev[0] + (pose[0] - prev[0]) * k / n, prev[1] + (pose[1] - prev[1]) * k / n)
        prev = pose
        column = [(pose[0] - 0.8 * k * math.cos(pose[2]), pose[1] - 0.8 * k * math.sin(pose[2]))
                  for k in range(1, 7)]
        sel = select_goal(g, pose, column, p, skip=lambda f: attempts.get(frontier_key(f), 0) >= max_att)
        if sel.goal is None:
            break
        attempts[frontier_key(sel.frontier)] = attempts.get(frontier_key(sel.frontier), 0) + 1
        goals.append(sel.goal)
        pose = sel.goal
    else:
        pytest.fail('exploration did not terminate')
    reach = reachable_mask(prior, pose[:2], CFG['assembly']['plan_clearance'])
    assert coverage(g, prior, reach, lambda x, y: (x, y)) > 0.97
    # The closet behind the 0.6 m door (x 8-12, y 8-12) may be looked into, never entered, and no
    # goal is placed in the 1.2 m dead-end corridor (x 10-14, y 6.0-7.2).
    assert not any(8.0 < x < 12.0 and y > 8.0 for x, y, _ in goals)
    assert not any(10.0 < x < 14.0 and 6.0 < y < 7.2 for x, y, _ in goals)


def test_write_map(tmp_path):
    data = [-1] * 6 + [0] * 6 + [100] * 6
    yml = write_map(str(tmp_path / 'm'), data, 6, 3, 0.05, (1.0, 2.0))
    cfg = yaml.safe_load(open(yml))
    assert cfg['resolution'] == 0.05 and cfg['origin'][:2] == [1.0, 2.0] and cfg['mode'] == 'trinary'
    raw = open(tmp_path / 'm.pgm', 'rb').read()
    pix = raw[-18:]
    assert list(pix[:6]) == [0] * 6            # top row of the image = last map row (occupied)
    assert list(pix[12:]) == [205] * 6         # bottom row = first map row (unknown)


def test_goal_outside_turning_circles_and_heading_is_travel_direction():
    """Regression (Gazebo run 2): goals beside the leader inside its turning circles, facing the
    frontier, were infeasible for forward-only Smac Hybrid and caused false completion."""
    st = np.full((80, 80), UNKNOWN, dtype=np.uint8)
    st[1:79, 1:79] = OCCUPIED
    st[2:78, 2:78] = FREE
    st[2:78, 2:5] = UNKNOWN                      # unexplored 0.3 m strip along the left wall
    g = _grid(st)
    p = ExploreParams(goal_clearance=0.5, min_goal_distance=0.5, view_distance=8.0, turn_radius=0.8)
    leader = (4.0, 4.0, math.pi / 2)             # facing +y
    sel = select_goal(g, leader, [], p)
    assert sel.goal is not None
    gx, gy, gyaw = sel.goal
    for side in (1, -1):
        cx = leader[0] - side * 0.8 * math.sin(leader[2])
        cy = leader[1] + side * 0.8 * math.cos(leader[2])
        assert math.hypot(gx - cx, gy - cy) > 0.8 + p.turn_margin - 1e-6
    assert abs(wrap(gyaw - math.atan2(gy - leader[1], gx - leader[0]))) < 1e-6


def test_free_space_at_grid_edge_is_a_frontier():
    """Regression (Gazebo run 3): a corridor reaching the edge of the SLAM grid must be a frontier."""
    w, h = 40, 30
    data = np.full((h, w), 100, dtype=np.int16)
    data[10:20, :] = 0                           # corridor open at both grid edges
    g = OccGrid.from_msg_data(data.ravel().tolist(), w, h, 0.1, 0.0, 0.0)
    fr = find_frontiers(g, 0.5)
    xs = sorted(round(f.centroid[0], 1) for f in fr)
    assert len(fr) == 2 and xs[0] < 0.1 and xs[1] > 3.8
