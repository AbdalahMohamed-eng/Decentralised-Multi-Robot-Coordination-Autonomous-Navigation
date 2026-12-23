"""Ultrasonic safety supervision logic (pure Python, no ROS; unit-tested in test/test_ultrasonic.py).

Pipeline per supervision step:
  1. per-sensor filtering: median of the last ``median_window`` readings; stale / NaN -> failure;
     +inf = nothing detected; -inf (below min range) = obstacle at min range (REP 117).
  2. geometry: an ultrasonic reading only says "something at range r somewhere in the cone", so
     every reading becomes ``cone_samples`` points spread over the cone at range r (worst case).
  3. relevance: a point matters only if it lies in the corridor swept by the robot body along the
     predicted path (circular arc with the commanded curvature, half width + lateral margin).
  4. free distance D = distance along that arc from the front bumper to the nearest relevant point.
  5. stopping distance at speed v:  d_stop(v) = v * t_latency + v^2 / (2 a_brake) + margin
        t_latency = sensor period + processing/communication latency (configurable)
     allowed speed (largest v with d_stop(v) <= D):
        v_allow = a * (-t + sqrt(t^2 + 2 (D - margin) / a))
  6. arbitration of the nominal command (Ackermann curvature kept: omega scales with v):
        SENSOR_FAILURE   any sensor stale/invalid             -> v = 0  (fail-safe)
        EMERGENCY_STOP   D <= d_stop(current speed) or v_allow < v_creep -> v = 0, latched until
                         D >= max(release_distance, d_stop(nominal v)) for ``release_time``.
                         The release test does NOT depend on the nominal command being small:
                         a planner that pauses (Nav2 Wait recovery, v = 0) must not unlatch the
                         stop and then drive on into the same obstacle. A sensor failure keeps
                         the latch.
        SLOWING_DOWN     v_allow < nominal v                  -> v = v_allow
        OBSTACLE_DETECTED a reading within detection range    -> nominal
        CLEAR                                                  -> nominal
REVERSE motion is allowed only with healthy REAR sensors (yaw pointing backwards). The same
geometry, stopping-distance and latch rules are applied to the mirrored path, with their own latch;
reverse speed is capped at ``max_reverse_speed``. No rear sensors configured, or any of them
stale / invalid -> the reverse command is refused (v = 0, SENSOR_FAILURE) while forward motion
stays available. Front sensors are never assumed to protect the rear.
This only slows or stops the robot; it never plans a detour.
"""
import math
from collections import deque
from dataclasses import dataclass

CLEAR, OBSTACLE_DETECTED, SLOWING_DOWN, EMERGENCY_STOP, SENSOR_FAILURE = range(5)
STATUS_NAMES = {CLEAR: 'CLEAR', OBSTACLE_DETECTED: 'OBSTACLE_DETECTED', SLOWING_DOWN: 'SLOWING_DOWN',
                EMERGENCY_STOP: 'EMERGENCY_STOP', SENSOR_FAILURE: 'SENSOR_FAILURE'}


@dataclass
class SensorGeometry:
    name: str
    x: float                 # position in base_footprint [m]
    y: float
    yaw: float               # beam axis [rad]
    fov: float = 0.2618      # full cone angle [rad]
    min_range: float = 0.03
    max_range: float = 2.5

    @property
    def rear(self):
        return math.cos(self.yaw) < 0.0


# base_footprint frame (base_link is 0.13 m behind it): see ackermann_description/urdf/ultrasonic.xacro
DEFAULT_SENSORS = [
    SensorGeometry('front', 0.165, 0.0, 0.0),
    SensorGeometry('front_left', 0.155, 0.055, 0.5236),
    SensorGeometry('front_right', 0.155, -0.055, -0.5236),
]
# Rear: three parallel wide cones plus two angled outward. Chosen with the closed-loop check in
# test/test_ultrasonic.py: three parallel sensors alone miss thin obstacles beside the body in turns.
REAR_SENSORS = [
    SensorGeometry('rear', -0.175, 0.0, math.pi, 0.5236),
    SensorGeometry('rear_left', -0.175, 0.06, math.pi, 0.5236),
    SensorGeometry('rear_right', -0.175, -0.06, math.pi, 0.5236),
    SensorGeometry('rear_outer_left', -0.175, 0.09, math.pi - 0.65, 0.5236),
    SensorGeometry('rear_outer_right', -0.175, -0.09, math.pi + 0.65, 0.5236),
]


@dataclass
class SafetyParams:
    half_width: float = 0.10         # body half width incl. wheels [m]
    lateral_margin: float = 0.05     # extra corridor half width [m]
    front_overhang: float = 0.171    # base_footprint -> front bumper [m]
    rear_overhang: float = 0.175     # base_footprint -> rear bumper / rear sensor faces [m]
    max_reverse_speed: float = 0.25  # [m/s]
    brake_decel: float = 1.0         # [m/s^2] conservative (controller limit 1.5 for followers)
    latency: float = 0.15            # sensor period 0.067 s + processing/communication [s]
    stop_margin: float = 0.08        # [m] kept between bumper and obstacle after stopping
    detection_range: float = 1.5     # [m] report OBSTACLE_DETECTED below this
    stale_timeout: float = 0.3       # [s] (15 Hz -> ~4 periods)
    median_window: int = 3
    max_invalid: int = 3             # consecutive NaN readings -> failure
    release_time: float = 0.5        # [s] path clear before an emergency stop is released
    release_distance: float = 0.30   # [m] free path needed to release an emergency stop; keep it
                                     # below the followers' bumper gap to the robot ahead (0.46 m)
    recover_readings: int = 8        # consecutive good readings before a failed sensor counts again
    future_tolerance: float = 0.5    # [s] measurement stamps further ahead than this are rejected
    creep_speed: float = 0.03        # [m/s] allowed speeds below this count as a stop
    cone_samples: int = 5
    arc_max_angle: float = math.pi   # only the first half turn of the predicted arc is checked


@dataclass
class _SensorState:
    values: deque
    last_rx: float = -math.inf
    invalid: int = 0
    stamp: float = -math.inf     # newest accepted measurement time
    failed: bool = False         # after a failure: needs recover_readings good ones again
    good: int = 0


@dataclass
class Decision:
    v: float
    w: float
    status: int
    ranges: dict
    free_distance: float
    stopping_distance: float
    allowed_speed: float
    reverse_unmonitored: bool       # reverse was requested but rear protection is unavailable
    detail: str = ''
    front_ok: bool = True
    rear_ok: bool = False


def stopping_distance(v, p):
    v = max(v, 0.0)
    return v * p.latency + v * v / (2.0 * p.brake_decel) + p.stop_margin


def allowed_speed(free, p):
    d = free - p.stop_margin
    if d <= 0.0:
        return 0.0
    a, t = p.brake_decel, p.latency
    return a * (-t + math.sqrt(t * t + 2.0 * d / a))


def cone_points(g, r, n):
    pts = []
    for i in range(n):
        a = g.yaw - g.fov / 2 + g.fov * i / max(n - 1, 1)
        pts.append((g.x + r * math.cos(a), g.y + r * math.sin(a)))
    return pts


def path_distance(px, py, kappa, p, overhang=None):
    """Distance along the predicted base_footprint arc from the LEADING BUMPER to point (px, py),
    or None if the point is outside the swept corridor (or behind the robot)."""
    corridor = p.half_width + p.lateral_margin
    overhang = p.front_overhang if overhang is None else overhang
    if abs(kappa) < 1e-3:
        if px <= 0.0 or abs(py) > corridor:
            return None
        return px - overhang
    R = 1.0 / abs(kappa)
    s = 1.0 if kappa > 0 else -1.0                 # centre to the left (+) or right (-)
    cx, cy = 0.0, s * R
    rho = math.hypot(px - cx, py - cy)
    if abs(rho - R) > corridor:
        return None
    # Swept angle from the robot to the point, in the direction of travel.
    phi = math.atan2(py - cy, px - cx)
    phi0 = -s * math.pi / 2                        # robot position seen from the centre
    theta = (s * (phi - phi0)) % (2 * math.pi)
    if theta > p.arc_max_angle:
        return None
    return R * theta - overhang


def virtual_ranges(hx, hy, sensors):
    """Vectorised virtual_range: hit point arrays (base_footprint) -> {sensor name: range}."""
    import numpy as np
    out = {}
    for g in sensors:
        dx, dy = hx - g.x, hy - g.y
        d = np.hypot(dx, dy)
        a = np.arctan2(dy, dx) - g.yaw
        inside = (d <= g.max_range) & (np.abs(np.arctan2(np.sin(a), np.cos(a))) <= g.fov / 2)
        out[g.name] = float(max(d[inside].min(), g.min_range)) if inside.any() else math.inf
    return out


def virtual_range(hits, g):
    """SIMULATION helper: reading of a cone sensor ``g`` given surface hit points (base_footprint)."""
    best = math.inf
    for x, y in hits:
        d = math.hypot(x - g.x, y - g.y)
        a = math.atan2(y - g.y, x - g.x) - g.yaw
        if d <= g.max_range and abs(math.atan2(math.sin(a), math.cos(a))) <= g.fov / 2:
            best = min(best, max(d, g.min_range))
    return best


class SafetySupervisor:
    """One robot's supervisor. Feed readings with ``on_range``; call ``decide`` at the control rate."""

    def __init__(self, sensors=None, params=None):
        self.sensors = list(sensors or DEFAULT_SENSORS)
        self.p = params or SafetyParams()
        self.state = {g.name: _SensorState(deque(maxlen=self.p.median_window)) for g in self.sensors}
        self.front = [g for g in self.sensors if not g.rear]
        self.rear = [g for g in self.sensors if g.rear]
        self.latched = {False: False, True: False}       # per direction: key = reverse
        self.clear_since = {False: None, True: None}

    @property
    def estop_latched(self):
        return self.latched[False]

    def on_range(self, name, value, now, stamp=None):
        st = self.state[name]
        if stamp is not None:
            # A repeated, old or far-future measurement time is not a measurement: the sensor
            # then goes stale instead of old data being read as free space.
            if stamp <= st.stamp or now - stamp > self.p.stale_timeout or stamp - now > self.p.future_tolerance:
                return
            st.stamp = stamp
        if st.failed and st.good == 0:
            st.values.clear()                    # nothing from before the failure is reused
        st.last_rx = now
        if value is None or math.isnan(value):
            st.invalid += 1
            st.good = 0
            if st.invalid >= self.p.max_invalid:
                st.failed = True
            return
        st.invalid = 0
        st.good += 1
        if st.failed and st.good >= self.p.recover_readings:
            st.failed = False
        g = next(s for s in self.sensors if s.name == name)
        if value == -math.inf or value < g.min_range:
            value = g.min_range                    # too close to measure: worst case
        elif value == math.inf or value > g.max_range:
            value = math.inf                       # nothing detected
        st.values.append(value)

    def filtered(self, name):
        vals = sorted(self.state[name].values)
        return vals[len(vals) // 2] if vals else math.nan

    def _failures(self, group, now):
        bad = []
        for g in group:
            st = self.state[g.name]
            if now - st.last_rx > self.p.stale_timeout:
                st.failed, st.good = True, 0
                bad.append(f'{g.name} stale')
            elif st.invalid >= self.p.max_invalid or not st.values:
                bad.append(f'{g.name} invalid')
            elif st.failed:
                bad.append(f'{g.name} recovering')
        return bad

    def _free(self, group, ranges, kappa, reverse):
        free, detected = math.inf, False
        overhang = self.p.rear_overhang if reverse else self.p.front_overhang
        for g in group:
            r = ranges[g.name]
            if not math.isfinite(r):
                continue
            detected |= r < self.p.detection_range
            for x, y in cone_points(g, r, max(self.p.cone_samples, 2 + int(g.fov / 0.07))):
                # Backward motion is forward motion of the mirrored robot (x -> -x, same curvature).
                d = path_distance(-x if reverse else x, y, kappa, self.p, overhang)
                if d is not None:
                    free = min(free, max(d, 0.0))
        return free, detected

    def decide(self, v_nom, w_nom, v_meas, now):
        p = self.p
        ranges = {g.name: self.filtered(g.name) for g in self.sensors}
        reverse = v_nom < -1e-3
        speed = abs(v_nom)
        if reverse and speed > p.max_reverse_speed:
            w_nom *= p.max_reverse_speed / speed
            speed, v_nom = p.max_reverse_speed, -p.max_reverse_speed
        kappa = w_nom / v_nom if speed > 0.02 else 0.0
        front_bad = self._failures(self.front, now)
        rear_bad = self._failures(self.rear, now) if self.rear else ['no rear sensors']
        front_ok, rear_ok = not front_bad, not rear_bad

        def result(v, w, status, free, d_stop, allowed, detail='', unprotected=False):
            return Decision(v, w, status, ranges, free, d_stop, allowed, unprotected, detail, front_ok, rear_ok)

        if front_bad:                              # latches are kept: fail-safe
            self.clear_since = {False: None, True: None}
            return result(0.0, 0.0, SENSOR_FAILURE, math.nan, math.nan, 0.0, ', '.join(front_bad),
                          reverse and not rear_ok)
        if reverse and rear_bad:
            self.clear_since[True] = None
            return result(0.0, 0.0, SENSOR_FAILURE, math.nan, math.nan, 0.0,
                          'reverse refused: ' + ', '.join(rear_bad), True)
        group = self.rear if reverse else self.front
        free, detected = self._free(group, ranges, kappa, reverse)
        sign = -1.0 if reverse else 1.0
        v_cur = max(abs(v_meas), speed if reverse else max(v_nom, 0.0))
        d_stop = stopping_distance(v_cur, p)
        v_allow = allowed_speed(free, p) if math.isfinite(free) else math.inf
        # Emergency stop: cannot stop in time at the current speed, or no meaningful speed allowed.
        if free <= stopping_distance(abs(v_meas), p) or v_allow < p.creep_speed:
            self.latched[reverse], self.clear_since[reverse] = True, None
            return result(0.0, 0.0, EMERGENCY_STOP, free, d_stop, 0.0,
                          f'{"rear " if reverse else ""}free {free:.2f} m <= stopping distance')
        if self.latched[reverse]:
            need = max(p.release_distance, stopping_distance(speed if reverse else max(v_nom, 0.0), p))
            if free >= need:
                self.clear_since[reverse] = now if self.clear_since[reverse] is None else self.clear_since[reverse]
                if now - self.clear_since[reverse] >= p.release_time:
                    self.latched[reverse] = False
            else:
                self.clear_since[reverse] = None
            if self.latched[reverse]:
                return result(0.0, 0.0, EMERGENCY_STOP, free, d_stop, 0.0, 'latched: waiting for a clear path')
        if (speed if reverse else v_nom) > v_allow:
            scale = v_allow / speed
            return result(sign * v_allow, w_nom * scale, SLOWING_DOWN, free, d_stop, v_allow, f'free {free:.2f} m')
        return result(v_nom, w_nom, OBSTACLE_DETECTED if detected else CLEAR, free, d_stop,
                      v_allow if math.isfinite(v_allow) else speed)


def params_from_dict(d):
    return SafetyParams(**{k: type(getattr(SafetyParams, k))(v) for k, v in d.items()
                           if k in SafetyParams.__dataclass_fields__})


__all__ = ['SafetySupervisor', 'SafetyParams', 'SensorGeometry', 'DEFAULT_SENSORS', 'REAR_SENSORS', 'STATUS_NAMES',
           'stopping_distance', 'allowed_speed', 'path_distance', 'cone_points', 'params_from_dict',
           'CLEAR', 'OBSTACLE_DETECTED', 'SLOWING_DOWN', 'EMERGENCY_STOP', 'SENSOR_FAILURE']
