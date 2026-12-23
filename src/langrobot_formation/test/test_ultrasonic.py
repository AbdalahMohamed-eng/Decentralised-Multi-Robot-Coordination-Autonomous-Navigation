"""Offline tests: robot registry (identity) and ultrasonic safety logic (no ROS, no Gazebo)."""
import math
import os

import pytest

from langrobot_formation.robot_registry import RegistryError, RobotInfo, RobotRegistry, load_registry
from langrobot_formation.ultrasonic_logic import (CLEAR, EMERGENCY_STOP, OBSTACLE_DETECTED, SENSOR_FAILURE,
                                                  SLOWING_DOWN, DEFAULT_SENSORS, REAR_SENSORS, SafetyParams, SafetySupervisor,
                                                   SensorGeometry, virtual_range, virtual_ranges,
                                                  allowed_speed, path_distance, stopping_distance)

REG = os.path.join(os.path.dirname(__file__), '..', '..', 'langrobot_bringup', 'config', 'robots.yaml')


# ------------------------------------------------------------------ A: identity
def test_registry_ids_1_to_7_and_roles():
    reg = load_registry(REG)
    assert [r.id for r in reg.robots] == [1, 2, 3, 4, 5, 6, 7]
    assert reg.leader.namespace == 'leader' and reg.leader.id == 1
    assert [r.namespace for r in reg.followers] == [f'follower_{i}' for i in range(1, 7)]
    assert reg.id_of('follower_3') == 4 and reg.by_id(7).namespace == 'follower_6'


def test_registry_is_stable_across_loads():
    a, b = load_registry(REG), load_registry(REG)
    assert [(r.id, r.namespace) for r in a.robots] == [(r.id, r.namespace) for r in b.robots]


@pytest.mark.parametrize('robots, msg', [
    ([RobotInfo(1, 'leader', 'leader'), RobotInfo(1, 'follower_1', 'follower')], 'duplicate robot id'),
    ([RobotInfo(1, 'leader', 'leader'), RobotInfo(2, 'leader', 'follower')], 'duplicate namespace'),
    ([RobotInfo(1, 'a', 'follower')], 'exactly one leader'),
    ([RobotInfo(1, 'a', 'leader'), RobotInfo(2, 'b', 'leader')], 'exactly one leader'),
    ([RobotInfo(0, 'a', 'leader')], 'integer 1..255'),
    ([RobotInfo(1, 'a', 'boss')], 'role must be'),
    ([RobotInfo(1, '2bad', 'leader')], 'invalid namespace'),
])
def test_registry_rejects_invalid(robots, msg):
    with pytest.raises(RegistryError, match=msg):
        RobotRegistry(robots)


def test_registry_extensible():
    reg = load_registry(REG)
    reg.register(RobotInfo(8, 'follower_7', 'follower'))
    assert [r.id for r in reg.followers][-1] == 8
    with pytest.raises(RegistryError):
        reg.register(RobotInfo(8, 'follower_8', 'follower'))


# ------------------------------------------------------------------ B: ultrasonic logic
def _sup(**kw):
    return SafetySupervisor(DEFAULT_SENSORS, SafetyParams(**kw))


def _feed(s, t, front=math.inf, fl=math.inf, fr=math.inf, n=3):
    for k in range(n):
        tt = t + k * 0.067
        s.on_range('front', front, tt)
        s.on_range('front_left', fl, tt)
        s.on_range('front_right', fr, tt)
    return t + (n - 1) * 0.067


def test_stopping_distance_and_allowed_speed_are_consistent():
    p = SafetyParams()
    for v in (0.05, 0.2, 0.35, 0.45):
        d = stopping_distance(v, p)
        assert allowed_speed(d, p) == pytest.approx(v, rel=1e-6)
    assert stopping_distance(0.0, p) == p.stop_margin and allowed_speed(p.stop_margin, p) == 0.0


def test_clear_when_nothing_detected():
    s = _sup()
    t = _feed(s, 0.0)
    d = s.decide(0.3, 0.0, 0.3, t)
    assert d.status == CLEAR and d.v == 0.3


def test_front_obstacle_slows_then_stops():
    s = _sup()
    t = _feed(s, 0.0, front=0.9)                 # 0.89 m free: d_stop(0.45) = 0.25 m -> no slowing
    assert s.decide(0.45, 0.0, 0.45, t).status == OBSTACLE_DETECTED
    t = _feed(s, t, front=0.22)                  # 0.21 m free < d_stop(0.45)
    d = s.decide(0.45, 0.0, 0.3, t)
    assert d.status == SLOWING_DOWN and 0.03 < d.v < 0.45
    assert stopping_distance(d.v, s.p) == pytest.approx(d.free_distance, abs=1e-6)
    t = _feed(s, t, front=0.1)                   # 0.09 m free <= d_stop(0.2) = 0.13 m
    d = s.decide(0.2, 0.0, 0.2, t)
    assert d.status == EMERGENCY_STOP and d.v == 0.0


@pytest.mark.parametrize('sensor', ['front_left', 'front_right'])
def test_side_sensor_in_path_vs_beside_path(sensor):
    s = _sup()
    kw = {'fl' if sensor == 'front_left' else 'fr': 0.2}
    t = _feed(s, 0.0, **kw)
    d = s.decide(0.3, 0.0, 0.3, t)               # straight: the 30 deg cone at 0.2 m reaches the corridor
    assert d.status in (SLOWING_DOWN, EMERGENCY_STOP) and d.v < 0.3
    s2 = _sup()
    kw = {'fl' if sensor == 'front_left' else 'fr': 1.2}
    t = _feed(s2, 0.0, **kw)
    d = s2.decide(0.3, 0.0, 0.3, t)              # 1.2 m at 30 deg: ~0.6 m to the side -> not in path
    assert d.status == OBSTACLE_DETECTED and d.v == 0.3


def test_turning_brings_side_obstacle_into_path():
    s = _sup()
    t = _feed(s, 0.0, fl=1.0)
    straight = s.decide(0.3, 0.0, 0.3, t)
    left = s.decide(0.3, 0.3 / 1.0, 0.3, t)      # left turn R = 1 m sweeps towards the front-left cone
    right = s.decide(0.3, -0.3 / 1.0, 0.3, t)
    assert straight.free_distance == math.inf and right.free_distance == math.inf
    assert left.free_distance < 1.1              # now in the swept path (~1 m along the arc)
    # 0.25 m at front-left: beside the path when driving straight, in the path on a left turn.
    s2 = _sup(brake_decel=0.6)                   # configurable, more conservative braking
    t = _feed(s2, 0.0, fl=0.25)
    assert s2.decide(0.45, 0.0, 0.45, t).free_distance == math.inf
    d = s2.decide(0.45, 0.45 / 0.8, 0.2, t)      # moving at 0.2 m/s, asked for 0.45 m/s
    assert d.status == SLOWING_DOWN and d.v < 0.45
    assert s2.decide(0.45, 0.45 / 0.8, 0.45, t).status == EMERGENCY_STOP    # too fast to stop in time


def test_curvature_preserved_when_slowing():
    s = _sup()
    t = _feed(s, 0.0, front=0.8)
    d = s.decide(0.4, 0.2, 0.4, t)
    if d.status == SLOWING_DOWN:
        assert d.w / d.v == pytest.approx(0.2 / 0.4)


def test_emergency_stop_latches_and_releases_when_clear():
    s = _sup(release_time=0.5)
    t = _feed(s, 0.0, front=0.07)                # 0.064 m free <= stop margin
    assert s.decide(0.3, 0.0, 0.0, t).status == EMERGENCY_STOP
    t = _feed(s, t + 0.07, front=math.inf)       # obstacle removed
    assert s.decide(0.3, 0.0, 0.0, t).status == EMERGENCY_STOP      # latched
    t2 = _feed(s, t + 0.6, front=math.inf)
    d = s.decide(0.3, 0.0, 0.0, t2)
    assert d.status == CLEAR and d.v == 0.3


def test_stale_and_invalid_readings_fail_safe():
    s = _sup()
    t = _feed(s, 0.0)
    assert s.decide(0.3, 0.0, 0.3, t + 1.0).status == SENSOR_FAILURE         # stale
    s2 = _sup()
    t = _feed(s2, 0.0)
    for k in range(3):
        s2.on_range('front', math.nan, t + 0.07 * (k + 1))
        s2.on_range('front_left', math.inf, t + 0.07 * (k + 1))
        s2.on_range('front_right', math.inf, t + 0.07 * (k + 1))
    d = s2.decide(0.3, 0.0, 0.3, t + 0.21)
    assert d.status == SENSOR_FAILURE and d.v == 0.0
    s3 = SafetySupervisor(DEFAULT_SENSORS, SafetyParams())
    assert s3.decide(0.3, 0.0, 0.0, 0.0).status == SENSOR_FAILURE           # never received


def test_too_close_reading_treated_as_obstacle():
    s = _sup()
    t = _feed(s, 0.0, front=-math.inf)
    assert s.decide(0.2, 0.0, 0.0, t).status == EMERGENCY_STOP


def test_single_noise_spike_is_filtered():
    s = _sup()
    t = _feed(s, 0.0)
    s.on_range('front', 0.15, t + 0.07)          # one spurious echo
    for n in ('front_left', 'front_right'):
        s.on_range(n, math.inf, t + 0.07)
    d = s.decide(0.3, 0.0, 0.3, t + 0.07)
    assert d.status == CLEAR and d.v == 0.3


def test_reverse_refused_without_rear_sensors():
    """Replaces test_reverse_is_flagged_not_blocked, which asserted the pass-through that caused the
    Gazebo reverse collision (B03 behind_while_reversing)."""
    s = _sup()
    t = _feed(s, 0.0)
    d = s.decide(-0.15, 0.0, 0.0, t)
    assert d.reverse_unmonitored and d.v == 0.0 and d.status == SENSOR_FAILURE
    assert s.decide(0.2, 0.0, 0.0, t).v == 0.2               # forward stays available


def _rear_sup():
    return SafetySupervisor(DEFAULT_SENSORS + REAR_SENSORS, SafetyParams())


def _feed_all(s, t, n=3, **over):
    for k in range(n):
        tt = t + k * 0.067
        for g in s.sensors:
            if over.get(g.name) != 'drop':
                s.on_range(g.name, over.get(g.name, math.inf), tt)
    return t + (n - 1) * 0.067


def test_reverse_with_clear_rear_is_allowed_and_speed_capped():
    s = _rear_sup()
    t = _feed_all(s, 0.0)
    assert s.decide(-0.15, 0.03, -0.15, t).v == -0.15
    d = s.decide(-0.6, 0.3, 0.0, t)
    assert d.v == -0.25 and d.w == pytest.approx(0.125)


@pytest.mark.parametrize('sensor', ['rear', 'rear_left', 'rear_right', 'rear_outer_left', 'rear_outer_right'])
def test_reverse_towards_obstacle_stops_and_latches_independently_of_forward(sensor):
    s = _rear_sup()
    t = _feed_all(s, 0.0, **{sensor: 0.08})
    d = s.decide(-0.2, 0.0, -0.2, t)
    assert d.status == EMERGENCY_STOP and d.v == 0.0
    assert s.decide(0.2, 0.0, 0.0, t).v == 0.2               # may drive away from it
    t = _feed_all(s, t + 0.07)
    assert s.decide(-0.2, 0.0, 0.0, t).status == EMERGENCY_STOP      # latched until clear long enough
    t = _feed_all(s, t + 0.6)
    assert s.decide(-0.2, 0.0, 0.0, t).v == -0.2


def test_rear_failure_blocks_only_reverse():
    for bad in ('drop', math.nan):
        s = _rear_sup()
        t = _feed_all(s, 0.0)
        t = _feed_all(s, t + 0.5, rear_left=bad)
        d = s.decide(-0.15, 0.0, 0.0, t)
        assert d.status == SENSOR_FAILURE and d.v == 0.0 and not d.rear_ok and d.front_ok
        assert s.decide(0.2, 0.0, 0.0, t).v == 0.2
        t = _feed_all(s, t + 0.07)                           # three good readings are not enough
        assert s.decide(-0.15, 0.0, 0.0, t).v == 0.0
        t = _feed_all(s, t + 0.07, n=8)                      # verified healthy again
        assert s.decide(-0.15, 0.0, 0.0, t).v == -0.15


def test_reverse_turn_uses_the_swept_side():
    s = _rear_sup()
    t = _feed_all(s, 0.0, rear_left=0.5)
    straight = s.decide(-0.2, 0.0, 0.0, t).free_distance
    # v < 0 with w < 0 -> positive curvature: the arc centre is on the LEFT
    left = s.decide(-0.2, -0.2 / 0.6, 0.0, t).free_distance
    right = s.decide(-0.2, 0.2 / 0.6, 0.0, t).free_distance
    assert straight < math.inf and left <= right


def test_follower_holding_behind_teammate_is_not_stopped():
    """Column spacing 0.8 m -> 0.46 m bumper gap: a follower closing in at 0.45 m/s must not be stopped."""
    s = _sup()
    t = _feed(s, 0.0, front=0.8 - 0.34 + 0.006)   # sensor 0.006 m behind the bumper
    d = s.decide(0.45, 0.0, 0.45, t)
    assert d.status in (OBSTACLE_DETECTED, SLOWING_DOWN) and d.v >= 0.4


def test_path_distance_geometry():
    p = SafetyParams()
    assert path_distance(1.0, 0.0, 0.0, p) == pytest.approx(1.0 - p.front_overhang)
    assert path_distance(1.0, 0.5, 0.0, p) is None
    assert path_distance(-1.0, 0.0, 0.0, p) is None
    # Left arc R = 1: point at 90 deg around the circle (1, 1) is a quarter turn away.
    assert path_distance(1.0, 1.0, 1.0, p) == pytest.approx(math.pi / 2 - p.front_overhang, abs=1e-6)


def test_estop_not_released_by_planner_pause():
    """Gazebo O2 regression: Nav2's Wait recovery sends v = 0; that must not unlatch the stop
    while the obstacle is still close, or the robot creeps on into it when Nav2 resumes."""
    s = _sup(release_time=0.5)
    t = _feed(s, 0.0, front=0.25)                # box 0.25 m from the sensor (~0.24 m from bumper)
    assert s.decide(0.6, 0.0, 0.6, t).status == EMERGENCY_STOP     # d_stop(0.6) = 0.35 m
    for _ in range(30):                          # 3 s of Nav2 waiting (v_nom = 0), box still there
        t = _feed(s, t + 0.1, front=0.25)
        d = s.decide(0.0, 0.0, 0.0, t)
        assert d.status == EMERGENCY_STOP and d.v == 0.0
    t = _feed(s, t + 0.1, front=0.25)
    d = s.decide(0.3, 0.0, 0.0, t)               # Nav2 resumes forward
    assert d.status == EMERGENCY_STOP and d.v == 0.0


def test_estop_latch_survives_sensor_failure():
    s = _sup(release_time=0.5)
    t = _feed(s, 0.0, front=0.25)
    assert s.decide(0.6, 0.0, 0.6, t).status == EMERGENCY_STOP
    assert s.decide(0.3, 0.0, 0.0, t + 1.0).status == SENSOR_FAILURE   # readings stop (stale)
    t = _feed(s, t + 1.1, front=0.25, n=10)                             # verified readings return, box still there
    d = s.decide(0.3, 0.0, 0.0, t)
    assert d.status == EMERGENCY_STOP and d.v == 0.0


def test_estop_releases_at_follower_gap():
    """A follower stopped behind its predecessor must be able to resume at the normal
    0.46 m bumper gap (release_distance 0.30 m < gap)."""
    s = _sup(release_time=0.5)
    t = _feed(s, 0.0, front=0.12)
    assert s.decide(0.3, 0.0, 0.3, t).status == EMERGENCY_STOP
    for _ in range(8):                           # predecessor drives off: gap 0.47 m
        t = _feed(s, t + 0.1, front=0.47)
        d = s.decide(0.2, 0.0, 0.0, t)
    assert d.status != EMERGENCY_STOP and d.v > 0.0


def test_old_repeated_or_future_stamps_are_not_measurements():
    s = _rear_sup()
    for k in range(10):
        for g in s.sensors:
            s.on_range(g.name, math.inf, 0.067 * k, 0.067 * k)
    assert s.decide(-0.2, 0.0, 0.0, 0.6).v == -0.2
    for k in range(1, 12):                                    # messages keep coming, time stamp frozen
        for g in s.sensors:
            s.on_range(g.name, math.inf, 0.6 + 0.067 * k, 0.6)
    d = s.decide(-0.2, 0.0, 0.0, 1.35)
    assert d.status == SENSOR_FAILURE and d.v == 0.0
    s = _rear_sup()
    for k in range(12):
        for g in s.sensors:
            s.on_range(g.name, math.inf, 5.0 + 0.067 * k, 4.0 + 0.067 * k)     # 1 s delayed data
    assert s.decide(0.2, 0.0, 0.0, 5.8).status == SENSOR_FAILURE
    s = _rear_sup()
    for g in s.sensors:
        s.on_range(g.name, math.inf, 1.0, 9.0)                 # far in the future
    assert s.decide(0.2, 0.0, 0.0, 1.0).status == SENSOR_FAILURE


def reverse_trial(sensors, kappa, off, v=0.25, radius=0.015):
    """Closed loop, ideal kinematics: a thin post that the body point ``off`` metres left of centre
    would hit after 0.8 m of reversing on an arc of curvature kappa. True if the supervisor stops
    the robot before the footprint touches it."""
    p = SafetyParams(recover_readings=1)
    sup = SafetySupervisor(sensors, p)

    def pose(s):
        if abs(kappa) < 1e-6:
            return -s, 0.0, 0.0
        th = -s * kappa
        return math.sin(th) / kappa, (1 - math.cos(th)) / kappa, th
    s = 0.8 + p.rear_overhang
    if abs(kappa) < 1e-6:
        ox, oy = -s, off
    else:
        c = 1 / kappa
        r, th = c - off, s * kappa
        ox, oy = -r * math.sin(th), c - r * math.cos(th)
    travelled = speed = t = 0.0
    for _ in range(600):
        t += 0.05
        x, y, yaw = pose(travelled)
        lx = math.cos(yaw) * (ox - x) + math.sin(yaw) * (oy - y)
        ly = -math.sin(yaw) * (ox - x) + math.cos(yaw) * (oy - y)
        if -p.rear_overhang - radius <= lx <= p.front_overhang + radius and \
                abs(ly) <= p.half_width + radius and travelled > 0.3:
            return False
        for g in sup.sensors:
            d = math.hypot(lx - g.x, ly - g.y)
            a = math.atan2(ly - g.y, lx - g.x) - g.yaw
            seen = abs(math.atan2(math.sin(a), math.cos(a))) <= g.fov / 2 + math.atan2(radius, max(d, 1e-3))
            sup.on_range(g.name, max(d - radius, 0.02) if seen else math.inf, t)
        target = abs(sup.decide(-v, -v * kappa, -speed, t).v)
        speed = max(target, speed - 0.05) if target < speed else min(target, speed + 0.03)
        travelled += speed * 0.05
    return True


def reverse_misses(rear, v):
    return [(k, round(-0.11 + 0.01 * i, 2)) for k in (0.0, 0.8, -0.8, 1.6, -1.6) for i in range(23)
            if not reverse_trial(DEFAULT_SENSORS + rear, k, -0.11 + 0.01 * i, v)]


@pytest.mark.parametrize('v', [0.25, 0.15])
def test_rear_layout_stops_before_thin_posts_across_the_swept_footprint(v):
    """Ideal-geometry check only: no acoustics (specular surfaces, soft or very narrow objects)."""
    assert len(reverse_misses(REAR_SENSORS, v)) <= (0 if v == 0.25 else 0)


def test_three_parallel_rear_sensors_would_not_be_enough():
    three = [SensorGeometry(n, -0.175, y, math.pi, 0.5236)
             for n, y in (('rear', 0.0), ('rear_left', 0.065), ('rear_right', -0.065))]
    assert len(reverse_misses(three, 0.25)) > 10


def test_virtual_rear_readings_from_one_beam():
    rear = {g.name: g for g in REAR_SENSORS}
    hit = [(-0.5, 0.0)]
    assert virtual_range(hit, rear['rear']) == pytest.approx(0.325)
    assert virtual_range(hit, rear['rear_outer_left']) == math.inf
    assert virtual_range([(-0.4, 0.22)], rear['rear_outer_left']) < 0.3
    assert virtual_range([], rear['rear']) == math.inf


def test_vectorised_virtual_ranges_match_the_reference():
    import numpy as np
    rng = np.random.default_rng(3)
    for _ in range(50):
        pts = [(float(x), float(y)) for x, y in rng.uniform(-3, 3, size=(int(rng.integers(0, 40)), 2))]
        hx = np.array([p[0] for p in pts]) if pts else np.zeros(0)
        hy = np.array([p[1] for p in pts]) if pts else np.zeros(0)
        fast = virtual_ranges(hx, hy, DEFAULT_SENSORS + REAR_SENSORS)
        for g in DEFAULT_SENSORS + REAR_SENSORS:
            assert fast[g.name] == pytest.approx(virtual_range(pts, g))


def test_front_cones_from_the_front_array_see_what_the_cones_saw():
    """A post straight ahead, at the front-left cone axis and beside the robot (outside every cone)."""
    import numpy as np

    def beam(px, py, x0=0.17):
        a = np.radians(np.arange(-90, 91))
        hit = np.full(a.shape, np.inf)
        rel = math.atan2(py, px - x0)
        k = int(np.argmin(abs(a - rel)))
        hit[k] = math.hypot(px - x0, py)
        ok = np.isfinite(hit)
        return virtual_ranges(x0 + hit[ok] * np.cos(a[ok]), hit[ok] * np.sin(a[ok]), DEFAULT_SENSORS)
    r = beam(1.165, 0.0)
    assert r['front'] == pytest.approx(1.0, abs=0.01) and r['front_left'] == math.inf
    x, y = 0.155 + 0.8 * math.cos(0.5236), 0.055 + 0.8 * math.sin(0.5236)
    assert beam(x, y)['front_left'] == pytest.approx(0.8, abs=0.02)
    assert all(v == math.inf for v in beam(0.4, 0.9).values())
