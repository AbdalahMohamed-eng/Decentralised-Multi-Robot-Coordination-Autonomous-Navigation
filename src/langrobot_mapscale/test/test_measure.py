"""Unit tests for langrobot_mapscale/measure.py (pure, no ROS). Spec: docs/features/sector-division.md, phase 3.
Scans are synthesised from a rectangular room, so every expected distance is exact geometry."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'langrobot_mapscale'))
import logic  # noqa: E402
import measure  # noqa: E402

N_RAYS = 360
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N_RAYS
MAX_RANGE = 12.0


def room_scan(px, py, yaw, x_lo, x_hi, y_lo, y_hi):
    """Ranges of a 360-ray LiDAR (mounted as logic.LIDAR_IN_BASE) inside an axis-aligned room; inf beyond MAX_RANGE."""
    lx, ly, lyaw = logic.LIDAR_IN_BASE
    sx = px + lx * math.cos(yaw) - ly * math.sin(yaw)
    sy = py + lx * math.sin(yaw) + ly * math.cos(yaw)
    out = []
    for i in range(N_RAYS):
        a = yaw + lyaw + ANGLE_MIN + i * INC
        c, s = math.cos(a), math.sin(a)
        ts = []
        if c > 1e-12:
            ts.append((x_hi - sx) / c)
        if c < -1e-12:
            ts.append((x_lo - sx) / c)
        if s > 1e-12:
            ts.append((y_hi - sy) / s)
        if s < -1e-12:
            ts.append((y_lo - sy) / s)
        r = min(ts)
        out.append(r if r <= MAX_RANGE else math.inf)
    return out


@pytest.mark.parametrize('yaw', [0.0, 0.7, math.pi, -2.0])
def test_extents_in_a_room_any_robot_yaw(yaw):
    # robot at (2, 1) in a room x -3..9, y -2..4; formation heading +x
    ext = measure.extents(room_scan(2.0, 1.0, yaw, -3, 9, -2, 4), ANGLE_MIN, INC, yaw, 0.0)
    assert ext['ahead'] == pytest.approx(7.0, abs=0.05)
    assert ext['behind'] == pytest.approx(5.0, abs=0.05)
    assert ext['left'] == pytest.approx(3.0, abs=0.05)
    assert ext['right'] == pytest.approx(3.0, abs=0.05)


def test_extents_rotated_formation_frame():
    # formation heading +y: ahead = +y wall, left = -x wall
    ext = measure.extents(room_scan(2.0, 1.0, 0.3, -3, 9, -2, 4), ANGLE_MIN, INC, 0.3, 0.5 * math.pi)
    assert ext['ahead'] == pytest.approx(3.0, abs=0.05)
    assert ext['left'] == pytest.approx(5.0, abs=0.05)
    assert ext['behind'] == pytest.approx(3.0, abs=0.05)
    assert ext['right'] == pytest.approx(7.0, abs=0.05)


def test_no_wall_in_range_is_inf_not_a_wall():
    ext = measure.extents(room_scan(0.0, 0.0, 0.0, -30, 30, -2, 2), ANGLE_MIN, INC, 0.0, 0.0)
    assert ext['ahead'] == math.inf and ext['behind'] == math.inf
    assert ext['left'] == pytest.approx(2.0, abs=0.05)


def test_travel_free_uses_the_bumper_that_leads():
    assert measure.travel_free(5.0, 0.0, 0.0, 0.0) == pytest.approx(5.0 - logic.FRONT_OVERHANG)
    assert measure.travel_free(5.0, math.pi, 0.0, 0.0) == pytest.approx(5.0 - logic.REAR_OVERHANG)
    # a rear robot that turned around (yaw pi) drives 'behind' with its front bumper
    assert measure.travel_free(5.0, math.pi, math.pi, 0.0) == pytest.approx(5.0 - logic.FRONT_OVERHANG)
    assert measure.travel_free(math.inf, 0.0, 0.0, 0.0) == math.inf
    assert measure.travel_free(0.1, 0.0, 0.0, 0.0) == 0.0


# ------------------------------------------------------------ runs
def drive(run, walls_at, u0, t_step=10.0, t0=0.0, max_steps=50):
    """Simulate a run in a straight hall: the free distance is |wall - u|; each target is reached in t_step."""
    run.start(t0, u0)
    t, u = t0, u0
    for _ in range(max_steps):
        free = abs(walls_at - u)
        target = run.step(t, u, free)
        if target is None:
            return run.result()
        u, t = target, t + t_step
    raise AssertionError('run did not end')


def test_forward_run_until_space_ends():
    run = measure.MeasureRun(+1)
    res = drive(run, walls_at=20.0, u0=0.0)
    assert res['why'] == 'space_ends' and not res['lower_bound']
    # steps of max 8 m, kept 1.0 m short of the wall: 0 -> 8 -> 16 -> 19, then 1.0 m free < min_step + margin
    assert [s['target_u'] for s in res['steps']] == [8.0, 16.0, 19.0]
    assert res['distance_m'] == pytest.approx(1.0)               # d_front: u_front = 19 + 1 = 20, the wall
    assert 19.0 + res['distance_m'] == pytest.approx(20.0)


def test_backward_run_reports_d_back_from_start():
    run = measure.MeasureRun(-1)
    res = drive(run, walls_at=-12.5, u0=-16.2 + 16.2)            # start at u 0, wall 12.5 m behind
    assert res['why'] == 'space_ends'
    assert res['distance_m'] == pytest.approx(12.5)              # travelled + free behind = the wall
    assert res['travelled_m'] == pytest.approx(11.5)


def test_timeout_gives_lower_bound():
    run = measure.MeasureRun(+1, timeout_s=15.0)
    res = drive(run, walls_at=40.0, u0=0.0, t_step=10.0)
    assert res['why'] == 'timeout' and res['lower_bound']
    # steps at t 0 (u 0 -> 8) and t 10 (u 8 -> 16); at t 20 >= 15 it ends at u 16 with 24 m free ahead
    assert res['distance_m'] == pytest.approx(24.0) and res['travelled_m'] == pytest.approx(16.0)


def test_tick_times_out_while_driving():
    run = measure.MeasureRun(-1, timeout_s=30.0)
    run.start(0.0, 0.0)
    assert run.step(0.0, 0.0, 6.0) == pytest.approx(-5.0)
    assert not run.tick(29.9)
    assert run.tick(30.0) and run.result()['why'] == 'timeout'
    assert run.step(31.0, -5.0, 1.0) is None                     # ended: no more targets


def test_max_run_is_bounded():
    run = measure.MeasureRun(+1, max_run_m=10.0)
    res = drive(run, walls_at=100.0, u0=0.0)
    assert res['why'] == 'max_run' and res['lower_bound']
    assert res['travelled_m'] == pytest.approx(10.0)


def test_cancel_and_nothing_seen():
    run = measure.MeasureRun(+1)
    run.start(0.0, 0.0)
    run.step(0.0, 0.0, math.inf)                                  # open hall: a full step, no wall seen
    run.cancel()
    res = run.result()
    assert res['why'] == 'cancelled' and res['distance_m'] is None and res['lower_bound']


def test_blocked_at_once():
    run = measure.MeasureRun(-1)
    run.start(0.0, 0.0)
    assert run.step(0.0, 0.0, 1.5) is None                        # 1.5 - margin 1.0 = 0.5 < min_step 1.0
    assert run.result()['why'] == 'space_ends' and run.result()['distance_m'] == pytest.approx(1.5)


def test_bad_parameters():
    with pytest.raises(ValueError):
        measure.MeasureRun(0)
    with pytest.raises(ValueError):
        measure.MeasureRun(1, min_step_m=9.0, max_step_m=8.0)
    with pytest.raises(RuntimeError):
        measure.MeasureRun(1).step(0.0, 0.0, 3.0)


def test_scan_points_drop_invalid():
    xs, ys = measure.scan_points([1.0, math.inf, float('nan'), 0.01], 0.0, 0.5, lidar=(0.0, 0.0, 0.0), range_min=0.1)
    assert xs.size == 1 and np.isclose(xs[0], 1.0)


def test_stop_on_sight_ends_without_driving():
    run = measure.MeasureRun(-1, stop_on_sight=True)
    run.start(0.0, -16.2)
    assert run.step(0.0, -16.2, 2.7) is None
    res = run.result()
    assert res['why'] == 'wall_seen' and not res['lower_bound'] and res['distance_m'] == pytest.approx(2.7)
    run = measure.MeasureRun(+1, stop_on_sight=True)
    run.start(0.0, 0.0)
    assert run.step(0.0, 0.0, math.inf) == pytest.approx(8.0)       # nothing in sight: it still drives


def test_no_drive_reports_not_seen():
    run = measure.MeasureRun(-1, stop_on_sight=True, drive=False)
    run.start(0.0, -13.5)
    assert run.step(0.0, -13.5, math.inf) is None
    res = run.result()
    assert res['why'] == 'not_seen' and res['distance_m'] is None and res['lower_bound']


# ------------------------------------------------------------ reverse creep (rear robots' start, owner 2026-12-20)
def test_reverse_creep_backs_up_until_space_ends():
    c = measure.ReverseCreep(margin_m=0.3, hold_s=3.0)
    assert c.step(0.0, 0.0, 2.0) == pytest.approx(-logic.CREEP_SPEED)
    assert c.step(5.0, 1.6, 0.3) == 0.0                                   # no room: hold
    assert c.step(7.9, 1.6, 0.3) == 0.0
    assert c.step(8.0, 1.6, 0.3) is None and c.why == 'space_ends'


def test_reverse_creep_waits_behind_a_teammate_then_follows():
    c = measure.ReverseCreep(margin_m=0.3, hold_s=3.0, timeout_s=60.0)
    for t in range(10):                                                  # robot7 0.5 m behind, not moved yet
        assert c.step(float(t), 0.0, 0.5 - 0.3 + 0.01) == 0.0            # never ends while it has not moved
    assert c.step(10.0, 0.0, 1.5) == pytest.approx(-logic.CREEP_SPEED)   # robot7 has cleared: it follows


def test_reverse_creep_timeout_and_max():
    c = measure.ReverseCreep(margin_m=0.3, timeout_s=60.0)
    assert c.step(0.0, 0.0, 0.1) == 0.0
    assert c.step(60.0, 0.0, 0.1) is None and c.why == 'timeout'
    c = measure.ReverseCreep(max_m=5.0, margin_m=0.3)
    assert c.step(0.0, 5.0, 9.0) is None and c.why == 'max_run'
    with pytest.raises(ValueError):
        measure.ReverseCreep(hold_s=0.0)


# ------------------------------------------------------------ refused steps (r3b depot run, 2026-12-20)
def test_refused_step_is_shortened_not_repeated():
    """r3b: nothing in sight ahead, the 8 m step was refused ('no Nav2 path') and re-sent unchanged."""
    run = measure.MeasureRun(+1, max_step_m=8.0, min_step_m=1.0, margin_m=1.0)
    run.start(0.0, 2.0)
    first = run.step(1.0, 2.0, math.inf)
    assert first == pytest.approx(10.0)
    run.step_result('REJECTED')
    second = run.step(2.0, 2.0, math.inf)
    assert second == pytest.approx(6.0)                      # half of the refused 8 m
    run.step_result('ABORTED')
    assert run.step(3.0, 2.0, math.inf) == pytest.approx(4.0)
    run.step_result('SUCCEEDED')                             # success: back to the full step
    assert run.step(4.0, 4.0, math.inf) == pytest.approx(12.0)


def test_refused_below_min_step_ends_blocked_lower_bound():
    run = measure.MeasureRun(+1, max_step_m=2.0, min_step_m=1.0)
    run.start(0.0, 0.0)
    run.step(1.0, 0.0, math.inf)
    run.step_result('REJECTED')                              # cap 1.0: still allowed
    assert run.step(2.0, 0.0, math.inf) == pytest.approx(1.0)
    run.step_result('REJECTED')                              # cap 0.5 < min step
    assert run.done and run.why == 'blocked' and run.result()['lower_bound']


def test_forward_train_creep_follows_the_robot_in_front():
    c = measure.TrainCreep(margin_m=0.3, hold_s=3.0, direction=+1)
    assert c.step(0.0, 0.0, 0.31) == 0.0                     # robot in front not moved yet: wait
    assert c.step(1.0, 0.0, 0.9) == pytest.approx(logic.CREEP_SPEED)
    assert c.step(5.0, 0.6, 0.3) == 0.0
    assert c.step(8.0, 0.6, 0.3) is None and c.why == 'space_ends'
    with pytest.raises(ValueError):
        measure.TrainCreep(direction=0)


def test_forward_creep_keeps_room_to_turn_before_a_rack_but_not_before_a_teammate():
    """n7_fast3 2026-12-25: robot3 followed straight on until 0.43 m before a rack, needed 35 s and four emergency stops to turn there, and passed its corner
    with 0.05 m."""
    c = measure.TrainCreep(hold_s=3.0, direction=+1, turn_room_m=logic.TURN_ROOM_M)
    assert c.step(0.0, 0.0, 0.8, None, 9.0) == pytest.approx(logic.CREEP_SPEED), 'a teammate 0.8 m ahead: it follows'
    assert c.step(40.0, 7.0, 1.3, None, 1.3) == pytest.approx(logic.CREEP_SPEED)
    assert c.step(41.0, 7.1, 1.2, None, 1.2) == 0.0
    assert c.step(44.0, 7.1, 1.2, None, 1.2) is None and c.why == 'space_ends'
    with pytest.raises(ValueError):
        measure.TrainCreep(turn_room_m=-0.1)


def test_a_robot_that_starts_before_a_wall_does_not_wait_for_it_to_drive_away():
    """Offline 2026-12-25, row in the warehouse: robot7 stood 0.9 m before a wall and waited 25 s, as it would behind a teammate."""
    c = measure.TrainCreep(hold_s=3.0, direction=+1, turn_room_m=logic.TURN_ROOM_M)
    assert c.step(0.0, 0.0, 0.9, None, 0.9) == 0.0 and c.step(2.0, 0.0, 0.9, None, 0.9) == 0.0
    assert c.step(3.0, 0.0, 0.9, None, 0.9) is None and c.why == 'no_room'
    c = measure.TrainCreep(hold_s=3.0, direction=+1, turn_room_m=logic.TURN_ROOM_M)
    for t in range(20):                                       # a teammate stands there; the filter misses it in single scans
        assert c.step(float(t), 0.0, 0.4, None, 0.4 if t % 3 == 0 else 5.0) == 0.0
    assert c.step(20.0, 0.0, 1.0, None, 5.0) == pytest.approx(logic.CREEP_SPEED), 'it has driven on'


@pytest.mark.parametrize('free, fits', [(logic.TURN_ROOM_M, True), (logic.creep_margin(), False)])
def test_the_room_that_is_kept_is_enough_for_a_car(free, fits):
    """A quarter circle with the smallest radius, from a place that far before a wall: the robot's body keeps the planner's distance only with the new rule."""
    a, wall, radius, front, half_width, planner = np.linspace(0, math.pi / 2, 91), free + logic.FRONT_OVERHANG, 0.80, logic.FRONT_OVERHANG, 0.10, 0.10
    corner = radius * np.sin(a) + front * np.cos(a) + half_width * np.sin(a)                      # how far the outer front corner comes towards the wall
    assert (wall - corner.max() >= planner) == fits


# ------------------------------------------------------------ night run 2026-12-21: robot7 boxed in at the rear wall
def test_reverse_creep_keeps_clear_of_the_wall_behind():
    """robot7 reversed to 0.43 m from the rear wall with robot6 0.5 m in front; its nudge needs 0.7 m. With
    keep_clear_m the reverse creep stops with at least that much free behind it."""
    c = measure.TrainCreep(margin_m=0.3, hold_s=3.0, keep_clear_m=1.5)
    assert c.margin_m == 1.5
    assert c.step(0.0, 0.0, 2.93) == -c.speed                 # 2.93 m free behind: reverse
    assert c.step(1.0, 1.0, 1.6) == -c.speed
    assert c.step(2.0, 1.4, 1.5) == 0.0                        # 1.5 m free: hold
    assert c.step(5.5, 1.4, 1.5) is None and c.why == 'space_ends'


def test_keep_clear_applies_to_the_reverse_creep_only():
    assert measure.TrainCreep(margin_m=0.3, direction=+1, keep_clear_m=1.5).margin_m == 0.3
    assert measure.TrainCreep(margin_m=0.3, keep_clear_m=None).margin_m == 0.3
    assert measure.TrainCreep(margin_m=2.0, keep_clear_m=1.5).margin_m == 2.0
    with pytest.raises(ValueError):
        measure.TrainCreep(keep_clear_m=-0.1)
