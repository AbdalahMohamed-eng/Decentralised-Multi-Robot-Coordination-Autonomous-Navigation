"""Offline tests of the coordinated simultaneous assembly (no ROS, no Gazebo).

Execution uses an ideal Ackermann kinematic model with the robot's steering limit and the real
ScheduledTracker + schedule clock; separations are measured on the simulated footprint discs.
These are NOT Gazebo results.
"""
import math
import os

import numpy as np
import pytest
import yaml

from langrobot_formation.assembly_planner import AssemblyPlanner, PlannerParams, wrap
from langrobot_formation.multi_robot_assembly import (MultiParams, ScheduledTracker, TimedPath, _discs,
                                                      _min_disc_distance, assign_slots, clock_rate, plan_assembly)
from langrobot_formation.prior_map import column_slots, deployment, rasterize

HERE = os.path.dirname(__file__)
BRINGUP = os.path.join(HERE, '..', '..', 'langrobot_bringup')
WHEELBASE, MAX_STEER = 0.23529, 0.373302


def _open_grid():
    """Empty 14 m x 10 m hall (walls only)."""
    return rasterize([], (0.0, 0.0, 14.0, 10.0), 0.05)


def execute(planner, starts, slots, leader_id, p=None, dt=0.05, t_max=600.0, lag_robot=None):
    """Plan and execute; returns (schedule, final poses, true min disc distance, max moving, time)."""
    p = p or MultiParams()
    sch = plan_assembly(planner, starts, slots, leader_id, p)
    tr = {r: ScheduledTracker(sch.timed[r], sch.delay[r], p) for r in sch.order}
    st = {r: list(starts[r]) for r in sch.order}
    tau, t, min_sep, max_moving = 0.0, 0.0, math.inf, 0
    while t < t_max and not all(x.done for x in tr.values()):
        cmds = {r: tr[r].step_scheduled(tuple(st[r]), tau) for r in sch.order}
        if lag_robot is not None and t > 2.0:
            v, w = cmds[lag_robot]                 # one robot only manages half the commanded speed
            cmds[lag_robot] = (0.5 * v, 0.5 * w)
        tau += clock_rate([tr[r].lag for r in sch.order], p) * dt
        max_moving = max(max_moving, sum(1 for v, _ in cmds.values() if abs(v) > 0.02))
        for r, (v, w) in cmds.items():
            if abs(v) > 1e-6:
                d = max(-MAX_STEER, min(MAX_STEER, math.atan(w * WHEELBASE / v)))
                w = v * math.tan(d) / WHEELBASE
            x, y, yaw = st[r]
            st[r] = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, wrap(yaw + w * dt)]
        arr = {r: _discs(np.array([st[r]]), p) for r in sch.order}
        for i, a in enumerate(sch.order):
            for b in sch.order[i + 1:]:
                min_sep = min(min_sep, float(_min_disc_distance(arr[a], arr[b])[0]))
        t += dt
    return sch, st, min_sep, max_moving, t


def _check_final(sch, st, slots, tol_xy=0.15, tol_yaw=0.35):
    for r in sch.order:
        sx, sy, syaw = slots[sch.assignment[r]]
        assert math.hypot(st[r][0] - sx, st[r][1] - sy) < tol_xy, r
        assert abs(wrap(st[r][2] - syaw)) < tol_yaw, r


# ------------------------------------------------------------------ progression
def test_two_robots_move_simultaneously():
    pl = AssemblyPlanner(_open_grid())
    slots = column_slots((10.0, 5.0, 0.0), 1, 0.8)
    starts = {1: (5.0, 7.5, 0.0), 2: (4.0, 2.5, 0.0)}
    sch, st, sep, moving, t = execute(pl, starts, slots, 1)
    assert sch.assignment == {1: 0, 2: 1}
    assert max(sch.delay.values()) == 0.0 and moving == 2      # no conflict -> both start at once
    assert sep >= MultiParams().min_disc_distance - 0.05
    assert t < sch.sequential_time                              # faster than one after another
    _check_final(sch, st, slots)


def test_three_robots_move_simultaneously():
    pl = AssemblyPlanner(_open_grid())
    slots = column_slots((10.5, 5.0, 0.0), 2, 0.8)
    starts = {1: (5.5, 8.0, 0.0), 2: (3.0, 5.0, 0.0), 3: (3.5, 2.0, 0.0)}
    sch, st, sep, moving, t = execute(pl, starts, slots, 1)
    assert moving == 3 and sep >= MultiParams().min_disc_distance - 0.05
    _check_final(sch, st, slots)


def test_intersecting_paths_are_time_separated():
    """Two robots whose direct routes cross in the middle of the hall: the schedule must delay one
    of them; executed separation must still respect the reservation distance."""
    pl = AssemblyPlanner(_open_grid())
    slots = column_slots((12.0, 5.0, 0.0), 2, 0.8)
    starts = {1: (2.0, 2.0, 0.6), 2: (2.0, 8.0, -0.6), 3: (1.5, 5.0, 0.0)}
    p = MultiParams()
    sch, st, sep, moving, t = execute(pl, starts, slots, 1, p)
    assert sep >= p.min_disc_distance - 0.05, sep
    assert sch.min_separation >= p.min_disc_distance
    _check_final(sch, st, slots)


def test_leader_always_front_slot_and_assignment_unique():
    pl = AssemblyPlanner(_open_grid())
    slots = column_slots((10.0, 5.0, 0.0), 3, 0.8)
    starts = {7: (2.0, 2.0, 0.0), 1: (2.0, 8.0, 0.0), 3: (5.0, 2.0, 0.0), 5: (5.0, 8.0, 0.0)}
    a = assign_slots(pl, starts, slots, leader_id=1)
    assert a[1] == 0 and sorted(a.values()) == [0, 1, 2, 3]


def test_clock_rate_and_schedule_tracking():
    p = MultiParams()
    assert clock_rate([0.0, 0.05], p) == 1.0
    assert clock_rate([0.0, p.lag_hard + 0.01], p) == 0.0
    assert 0.0 < clock_rate([(p.lag_soft + p.lag_hard) / 2], p) < 1.0
    tp = TimedPath([(0.0, 0.0, 0.0, 1), (1.0, 0.0, 0.0, 1)], p)
    assert tp.ref(-1.0) == (0.0, 0.0) and tp.ref(1e6)[0] == pytest.approx(tp.length)
    tr = ScheduledTracker(tp, delay=5.0, p=p)
    assert tr.step_scheduled((0.0, 0.0, 0.0), tau=1.0) == (0.0, 0.0)   # before its start delay


def test_lagging_robot_slows_the_clock_and_keeps_separation():
    pl = AssemblyPlanner(_open_grid())
    slots = column_slots((10.5, 5.0, 0.0), 2, 0.8)
    starts = {1: (5.5, 8.0, 0.0), 2: (3.0, 5.0, 0.0), 3: (3.5, 2.0, 0.0)}
    sch, st, sep, moving, t = execute(pl, starts, slots, 1, lag_robot=2)
    assert sep >= MultiParams().min_disc_distance - 0.05
    assert t > sch.makespan + 1.0                               # the clock waited for robot 2
    _check_final(sch, st, slots)


# ------------------------------------------------------------------ seven robots, real worlds
@pytest.mark.parametrize('env, seed', [('warehouse', 2), ('rooms', 3)])
def test_seven_robots_real_world(env, seed):
    cfg = yaml.safe_load(open(os.path.join(BRINGUP, 'config', 'swarm_warehouse.yaml' if env == 'warehouse' else 'swarm.yaml')))
    world = (os.path.join(HERE, '..', '..', 'ackermann_simulation', 'worlds', 'warehouse.sdf') if env == 'warehouse'
             else os.path.join(BRINGUP, 'worlds', 'langrobot_rooms.sdf'))
    poses, grid, slots = deployment(cfg, world, seed)
    starts = {i + 1: poses[i] for i in range(7)}
    pl = AssemblyPlanner(grid, PlannerParams(margin=0.15))
    sch, st, sep, moving, t = execute(pl, starts, slots, 1)
    p = MultiParams()
    assert sch.assignment[1] == 0
    assert sep >= p.min_disc_distance - 0.05, sep                # true separation during execution
    assert moving >= 4                                           # real concurrency
    assert sch.makespan < 0.5 * sch.sequential_time              # vs the same paths one by one
    for r in sch.order:                                          # static obstacles: never touched
        assert grid.clearance_at(st[r][0], st[r][1]) > 0.15
    _check_final(sch, st, slots)
