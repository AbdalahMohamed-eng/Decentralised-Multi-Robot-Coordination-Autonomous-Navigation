"""Offline tests (no ROS, no Gazebo): mission completion logic and coordinated column backup.

The reverse tests use an ideal Ackermann kinematic model with the robot's steering limit.
They are NOT simulation tests; Gazebo results are reported separately.
"""
import math

import pytest

from langrobot_formation.mission_logic import COMPLETED, GOAL, RECOVER, STUCK, ExplorationSupervisor
from langrobot_formation.reverse_recovery import DONE, RUNNING, RecoveryParams, ReverseController, plan_reverse
from langrobot_formation.trajectory import Trajectory, wrap_angle

WHEELBASE, MAX_STEER = 0.23529, 0.373302
NAMES = ['leader'] + [f'follower_{i}' for i in range(1, 7)]


# ------------------------------------------------------------------ A / B / G: mission decisions
def test_A_repeated_planning_failures_never_complete():
    sup = ExplorationSupervisor(max_consecutive_failures=4, max_recoveries_in_row=2)
    decisions = []
    for _ in range(20):
        sup.on_plan_rejected((1.0, 2.0, 0.0), 'no Nav2 path')
        # Frontiers still exist when Nav2 failures are ignored -> goal_without_blacklist True.
        d = sup.decide(goal_with_blacklist=True, goal_without_blacklist=True)
        decisions.append(d)
        if d == RECOVER:
            assert sup.on_recovery_finished(success=True) == 'EXPLORING'
    assert COMPLETED not in decisions
    assert RECOVER in decisions
    assert decisions[-1] == STUCK                 # recoveries without progress are limited
    assert sup.recoveries_in_row == 2


def test_A_planning_failures_do_not_exhaust_frontiers():
    sup = ExplorationSupervisor(max_observations=2)
    for _ in range(50):
        sup.on_plan_rejected((0.0, 0.0, 0.0), 'too narrow')
        sup.on_nav_result((0.0, 0.0, 0.0), (3, 4), 'ABORTED')
    assert not sup.is_exhausted((3, 4))
    # All goal areas black-listed -> no goal WITH the blacklist, but frontiers remain without it.
    assert sup.decide(goal_with_blacklist=False, goal_without_blacklist=True) in (RECOVER, STUCK)


def test_B_genuine_exhaustion_completes():
    sup = ExplorationSupervisor()
    assert sup.decide(goal_with_blacklist=False, goal_without_blacklist=False) == COMPLETED
    sup.on_nav_result((0, 0, 0), (1, 1), 'SUCCEEDED')
    sup.on_nav_result((0, 0, 0), (1, 1), 'SUCCEEDED')
    assert sup.is_exhausted((1, 1))               # reached twice and still there -> given up
    assert sup.decide(False, False) == COMPLETED


def test_success_resets_failure_and_recovery_counters():
    sup = ExplorationSupervisor(max_consecutive_failures=2)
    sup.on_plan_rejected((0, 0, 0), 'x')
    sup.on_plan_rejected((1, 0, 0), 'x')
    assert sup.decide(True, True) == RECOVER
    sup.on_recovery_finished(True)
    sup.on_nav_result((2, 0, 0), (0, 0), 'SUCCEEDED')
    assert sup.recoveries_in_row == 0 and sup.consecutive_failures == 0 and sup.plan_blacklist == []
    assert sup.decide(True, True) == GOAL


def test_recovery_disabled_or_failed_gives_stuck():
    sup = ExplorationSupervisor(max_consecutive_failures=1, recovery_enabled=False)
    sup.on_plan_rejected((0, 0, 0), 'x')
    assert sup.decide(True, True) == STUCK
    sup2 = ExplorationSupervisor()
    assert sup2.on_recovery_finished(False) == 'STUCK'      # G at logic level: timeout -> STUCK


# ------------------------------------------------------------------ D / E / F / G: column backup
def _curved_path():
    """6 m straight along +x, then a 90 deg left arc of radius 1.2 m (driven path, oldest first)."""
    xs, ys = [], []
    for i in range(121):
        xs.append(-6.0 + 0.05 * i)
        ys.append(0.0)
    r = 1.2
    for i in range(1, 38):
        a = (math.pi / 2) * i / 37
        xs.append(r * math.sin(a))
        ys.append(r * (1 - math.cos(a)))
    return Trajectory(xs, ys)


def _column(traj, spacing=0.8):
    poses = []
    for k, n in enumerate(NAMES):
        x, y, h = traj.sample(traj.s_end - k * spacing)
        poses.append((n, x, y, h))
    return poses


def _simulate(traj, poses, p, dt=0.05, t_max=60.0, fault=None):
    plan, why = plan_reverse(traj, poses, 0.8, p)
    assert plan is not None, why
    ctl = ReverseController(traj, plan, p)
    state = {n: [x, y, yaw] for n, x, y, yaw in poses}
    age = {n: 0.0 for n in NAMES}
    t, status, history = 0.0, RUNNING, []
    while t < t_max:
        if fault:
            fault(t, age)
        cmds, status = ctl.step({n: (*state[n], age[n]) for n in NAMES}, dt)
        history.append((t, {n: tuple(state[n]) for n in NAMES}, cmds))
        if status != RUNNING:
            break
        for n, (v, w) in cmds.items():
            if abs(v) > 1e-6:
                d = max(-MAX_STEER, min(MAX_STEER, math.atan(w * WHEELBASE / v)))
                w = v * math.tan(d) / WHEELBASE
            x, y, yaw = state[n]
            state[n] = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, wrap_angle(yaw + w * dt)]
        t += dt
    return plan, ctl, status, state, history


def test_D_E_column_reverses_one_metre_and_keeps_spacing():
    traj = _curved_path()
    poses = _column(traj)                          # leader on the arc: a curved column
    p = RecoveryParams()
    plan, ctl, status, state, _ = _simulate(traj, poses, p)
    assert status == DONE
    assert abs(plan.distance - 1.0) < 1e-9
    for i, n in enumerate(NAMES):
        s_end, lat, _ = traj.project(state[n][0], state[n][1])
        assert abs((plan.s0[i] - s_end) - 1.0) < 0.06, n        # D: each robot reversed ~1 m
        assert abs(lat) < 0.08, n                               # on the driven path
    gaps = [g for row in ctl.spacing_log for g in row]
    assert max(abs(g - 0.8) for g in gaps) < 0.1                # E: arc-length spacing kept
    assert ctl.min_pair > 0.6


def test_F_communication_loss_stops_the_whole_column():
    traj = _curved_path()

    def drop_follower_3(t, age):
        if t > 3.0:
            age['follower_3'] = 1.0                 # pose stale for 1 s
    plan, ctl, status, state, hist = _simulate(traj, _column(traj), RecoveryParams(), fault=drop_follower_3)
    assert status.startswith('abort: communication lost (follower_3)')
    last_cmds = hist[-1][2]
    assert set(last_cmds) == set(NAMES) and all(c == (0.0, 0.0) for c in last_cmds.values())
    assert 2.9 < hist[-1][0] < 3.2


def test_G_timeout_aborts():
    traj = _curved_path()
    p = RecoveryParams(timeout=2.0)
    _, _, status, _, hist = _simulate(traj, _column(traj), p)
    assert status == 'abort: timeout'
    assert all(c == (0.0, 0.0) for c in hist[-1][2].values())


def test_separation_abort():
    traj = _curved_path()
    poses = _column(traj)
    plan, why = plan_reverse(traj, poses, 0.8, RecoveryParams())
    assert plan is not None, why
    strict = RecoveryParams(min_separation=0.85)     # spacing 0.8 < 0.85 -> unsafe at runtime
    cmds, status = ReverseController(traj, plan, strict).step({q[0]: (q[1], q[2], q[3], 0.0) for q in poses}, 0.05)
    assert status.startswith('abort: separation')
    assert all(c == (0.0, 0.0) for c in cmds.values())
    # The plan itself also refuses a column that is already too tight.
    assert plan_reverse(traj, poses, 0.8, strict)[0] is None


def test_reverse_unavailable_without_driven_path_behind_tail():
    xs = [0.05 * i for i in range(110)]              # 5.45 m: the tail is only 0.65 m from the start
    traj = Trajectory(xs, [0.0] * len(xs))
    poses = _column(traj)
    plan, why = plan_reverse(traj, poses, 0.8, RecoveryParams(min_distance=0.7))
    assert plan is None and 'driven path behind the tail' in why
    plan, _ = plan_reverse(traj, poses, 0.8, RecoveryParams(min_distance=0.4))
    assert plan is not None and plan.distance < 1.0           # reduced to what is available


def test_robot_off_path_cannot_retrace():
    traj = _curved_path()
    poses = _column(traj)
    n, x, y, yaw = poses[4]
    poses[4] = (n, x, y + 0.5, yaw)
    plan, why = plan_reverse(traj, poses, 0.8, RecoveryParams())
    assert plan is None and 'off the driven path' in why
