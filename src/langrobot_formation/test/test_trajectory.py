"""OFFLINE tests (no ROS, no Gazebo) of the trajectory geometry and follower law.

The closed-loop tests integrate an ideal kinematic bicycle model, so they check the control
law, not the simulated robot.
"""
import math

from langrobot_formation.trajectory import FollowerParams, Trajectory, follower_control


def arc_path(radius, angle, ds=0.05, straight_before=3.0, left=True):
    xs, ys = [], []
    n0 = int(straight_before / ds)
    for i in range(n0 + 1):
        xs.append(-straight_before + i * ds)
        ys.append(0.0)
    sgn = 1.0 if left else -1.0
    n1 = int(radius * angle / ds)
    for i in range(1, n1 + 1):
        th = i * ds / radius
        xs.append(radius * math.sin(th))
        ys.append(sgn * radius * (1 - math.cos(th)))
    return Trajectory(xs, ys)


def test_arc_length_and_sample():
    t = Trajectory([0, 1, 1], [0, 0, 1])
    assert math.isclose(t.s_end, 2.0)
    x, y, h = t.sample(1.5)
    assert math.isclose(x, 1.0) and math.isclose(y, 0.5) and math.isclose(h, math.pi / 2)


def test_project_signed_lateral():
    t = Trajectory([0, 2], [0, 0])
    s, lat, _ = t.project(1.0, 0.3)
    assert math.isclose(s, 1.0) and math.isclose(lat, 0.3)
    s, lat, _ = t.project(1.0, -0.2)
    assert math.isclose(lat, -0.2)


def test_offset_point_left():
    t = Trajectory([0, 2], [0, 0])
    x, y, _ = t.offset_point(1.0, 0.5)
    assert math.isclose(x, 1.0) and math.isclose(y, 0.5)


def test_curvature_of_arc():
    t = arc_path(1.0, math.pi / 2)
    k = t.max_curvature(3.2, 4.4)
    assert 0.8 < k < 1.2


def test_holds_at_slot_when_leader_stopped():
    t = Trajectory([-5 + 0.05 * i for i in range(101)], [0.0] * 101, [-5 + 0.05 * i for i in range(101)])
    p = FollowerParams(path_offset=0.8)
    out = follower_control(t, (-0.8, 0.0, 0.0), 0.0, 0.0, p)
    assert out.v == 0.0 and out.reason == 'hold'


def test_stops_when_robot_ahead_too_close():
    t = Trajectory([0, 5], [0, 0])
    p = FollowerParams(path_offset=0.8)
    out = follower_control(t, (1.0, 0.0, 0.0), 4.0, 0.3, p, v_prev=0.3, gap_ahead=0.4)
    assert out.v == 0.0 and out.reason == 'gap'


def test_never_reverses():
    t = Trajectory([0, 5], [0, 0])
    p = FollowerParams(path_offset=0.8)
    out = follower_control(t, (3.0, 0.0, 0.0), 3.0, 0.0, p, v_prev=0.2)  # ahead of slot
    assert out.v >= 0.0 and out.reason == 'ahead_of_slot'


def test_curvature_respects_steering_limit():
    t = Trajectory([0, 0.01, 0.02], [0, 1, 2])  # path to the far left
    p = FollowerParams()
    out = follower_control(t, (0.0, 0.0, 0.0), 2.0, 0.3, p)
    assert abs(out.curvature) <= p.max_curvature + 1e-9


def _simulate(traj_fn, leader_speed=0.3, T=40.0, dt=0.05, offset=0.8, start=3.0):
    """Leader moves along a fixed path at constant speed; follower closes the loop with an
    ideal bicycle model."""
    full = traj_fn()
    p = FollowerParams(path_offset=offset)
    s_leader = full.s_start + start
    x, y, yaw = full.sample(s_leader - offset)
    v, s_proj = 0.0, None
    max_cross, along = 0.0, []
    for _ in range(int(T / dt)):
        vl = leader_speed if s_leader < full.s_end else 0.0
        s_leader = min(s_leader + vl * dt, full.s_end)
        k = sum(1 for s in full.s if s <= s_leader)
        seen = Trajectory(full.x[:k], full.y[:k], full.s[:k])
        out = follower_control(seen, (x, y, yaw), s_leader, vl, p, s_proj, v, dt)
        s_proj, v = out.s_proj, out.v
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v * out.curvature * dt
        max_cross = max(max_cross, abs(out.cross_error))
        along.append(out.along_error)
    return max_cross, along


def test_closed_loop_left_turn_tracks_path():
    max_cross, along = _simulate(lambda: arc_path(0.9, math.pi, straight_before=3.0), T=25.0)
    assert max_cross < 0.12, max_cross
    assert max(abs(a) for a in along) < 0.35, max(abs(a) for a in along)
    assert abs(along[-1]) < 0.1  # settles at the slot after the leader stops


def test_closed_loop_right_turn_tracks_path():
    max_cross, along = _simulate(lambda: arc_path(0.9, math.pi, straight_before=3.0, left=False), T=25.0)
    assert max_cross < 0.12, max_cross
