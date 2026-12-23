"""Pure-Python trajectory geometry and follower control law (no ROS imports).

Kept ROS-free so it can be unit-tested offline (see test/test_trajectory.py).

Conventions
-----------
* A trajectory is a polyline of points (x_i, y_i) with an absolute arc length s_i, oldest first.
* The follower's slot is a point at arc length ``s_leader - path_offset`` on the leader's
  *driven* trajectory, optionally shifted ``lateral_offset`` metres to the left of it.
  Spacing is therefore measured along the path, which keeps it correct on curves (a fixed
  body-frame offset from the leader would cut corners).
"""
import math
from bisect import bisect_right
from dataclasses import dataclass


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class Trajectory:
    """Polyline with absolute arc length per point."""

    def __init__(self, xs, ys, ss=None):
        self.x = list(xs)
        self.y = list(ys)
        if ss is None:
            ss = [0.0]
            for i in range(1, len(self.x)):
                ss.append(ss[-1] + math.hypot(self.x[i] - self.x[i - 1], self.y[i] - self.y[i - 1]))
        self.s = list(ss)
        if not (len(self.x) == len(self.y) == len(self.s)):
            raise ValueError('x, y and s must have the same length')

    def __len__(self):
        return len(self.x)

    @property
    def s_start(self):
        return self.s[0]

    @property
    def s_end(self):
        return self.s[-1]

    def _segment_index(self, s):
        """Index i such that s lies on segment [i, i+1] (clamped)."""
        i = bisect_right(self.s, s) - 1
        return min(max(i, 0), len(self.s) - 2)

    def _segment_heading(self, i):
        # Skip zero-length segments by looking at neighbours.
        n = len(self.x)
        for j in list(range(i, n - 1)) + list(range(i - 1, -1, -1)):
            dx = self.x[j + 1] - self.x[j]
            dy = self.y[j + 1] - self.y[j]
            if dx * dx + dy * dy > 1e-12:
                return math.atan2(dy, dx)
        return 0.0

    def sample(self, s):
        """(x, y, heading) at arc length s (clamped to the trajectory)."""
        if len(self.x) == 1:
            return self.x[0], self.y[0], 0.0
        s = min(max(s, self.s[0]), self.s[-1])
        i = self._segment_index(s)
        ds = self.s[i + 1] - self.s[i]
        t = 0.0 if ds <= 1e-12 else (s - self.s[i]) / ds
        x = self.x[i] + t * (self.x[i + 1] - self.x[i])
        y = self.y[i] + t * (self.y[i + 1] - self.y[i])
        return x, y, self._segment_heading(i)

    def offset_point(self, s, lateral):
        """Point at arc length s shifted ``lateral`` metres to the left of the path."""
        x, y, h = self.sample(s)
        return x - lateral * math.sin(h), y + lateral * math.cos(h), h

    def project(self, px, py, s_min=None, s_max=None):
        """Closest point on the polyline (optionally restricted to an arc-length window).

        Returns (s, signed_lateral_distance, heading). Lateral distance is + to the left.
        """
        n = len(self.x)
        if n == 1:
            return self.s[0], math.hypot(px - self.x[0], py - self.y[0]), 0.0
        lo = 0 if s_min is None else self._segment_index(s_min)
        hi = n - 2 if s_max is None else self._segment_index(s_max)
        best = None
        for i in range(lo, hi + 1):
            ax, ay = self.x[i], self.y[i]
            dx, dy = self.x[i + 1] - ax, self.y[i + 1] - ay
            seg2 = dx * dx + dy * dy
            if seg2 <= 1e-12:
                t = 0.0
            else:
                t = ((px - ax) * dx + (py - ay) * dy) / seg2
                t = min(max(t, 0.0), 1.0)
            cx, cy = ax + t * dx, ay + t * dy
            d2 = (px - cx) ** 2 + (py - cy) ** 2
            if best is None or d2 < best[0]:
                best = (d2, i, t, cx, cy)
        d2, i, t, cx, cy = best
        s = self.s[i] + t * (self.s[i + 1] - self.s[i])
        h = self._segment_heading(i)
        cross = math.cos(h) * (py - cy) - math.sin(h) * (px - cx)
        lateral = math.copysign(math.sqrt(d2), cross) if d2 > 0 else 0.0
        return s, lateral, h

    def max_curvature(self, s0, s1, ds=0.25):
        """Max |dheading/ds| over [s0, s1], estimated from chords of length ds."""
        s0 = max(s0, self.s[0])
        s1 = min(s1, self.s[-1])
        if s1 - s0 < ds:
            return 0.0
        kmax = 0.0
        s = s0
        prev = None
        while s + ds <= s1 + 1e-9:
            xa, ya, _ = self.sample(s)
            xb, yb, _ = self.sample(s + ds)
            if math.hypot(xb - xa, yb - ya) > 1e-6:
                h = math.atan2(yb - ya, xb - xa)
                if prev is not None:
                    kmax = max(kmax, abs(wrap_angle(h - prev)) / ds)
                prev = h
            s += ds
        return kmax


@dataclass
class FollowerParams:
    path_offset: float = 0.8        # m of arc length behind the leader
    lateral_offset: float = 0.0     # m, + = left of the leader's path
    wheelbase: float = 0.23529
    max_steering_angle: float = 0.373302
    v_max: float = 0.45             # m/s (wheel limit of this robot is ~0.5 m/s)
    accel_max: float = 0.6          # m/s^2
    decel_max: float = 1.5          # m/s^2
    k_along: float = 0.9            # 1/s, along-track gap correction gain
    lookahead_min: float = 0.35     # m
    lookahead_gain: float = 0.8     # s, lookahead = min + gain * v
    lookahead_max: float = 0.8      # m
    curvature_slowdown: float = 0.25  # v_lim = v_max / (1 + k * kappa_ahead)
    curvature_horizon: float = 1.0  # m of path ahead examined for curvature
    hold_tolerance: float = 0.08    # m; |along error| below this with leader stopped -> hold
    max_cross_track: float = 0.5    # m; larger -> safety stop (cannot track safely)
    min_gap: float = 0.5            # m centre distance to robot ahead -> stop (robot length 0.34 m)
    slow_gap: float = 0.65          # m; between min_gap and slow_gap speed is scaled down

    @property
    def max_curvature(self):
        return math.tan(self.max_steering_angle) / self.wheelbase


@dataclass
class ControlOutput:
    v: float
    curvature: float
    along_error: float
    cross_error: float
    s_proj: float
    reference: tuple
    reason: str  # 'track', 'hold', 'ahead_of_slot', 'gap', 'cross_track'


def follower_control(traj, pose, s_leader, v_leader, p, s_proj_prev=None,
                     v_prev=0.0, dt=0.05, gap_ahead=math.inf):
    """One step of the path-history follower law.

    pose = (x, y, yaw) of the follower in the trajectory frame.
    Returns ControlOutput. Speed is forward-only and rate limited; curvature is limited by
    the Ackermann steering limit.
    """
    x, y, yaw = pose
    # 1) Project onto the trajectory, near the previous projection to stay on the right
    #    branch when the path crosses itself.
    if s_proj_prev is None:
        s_proj, lat, _ = traj.project(x, y)
    else:
        s_proj, lat, _ = traj.project(x, y, s_proj_prev - 0.5, s_proj_prev + 1.5)
    cross_error = lat - p.lateral_offset

    # 2) Slot on the leader's driven path, measured in arc length.
    s_target = s_leader - p.path_offset
    along_error = s_target - s_proj
    ref = traj.offset_point(s_target, p.lateral_offset)

    # 3) Steering: pure pursuit to a lookahead point on the (offset) trajectory ahead.
    ld = min(max(p.lookahead_min + p.lookahead_gain * abs(v_prev), p.lookahead_min), p.lookahead_max)
    s_look = min(s_proj + ld, traj.s_end)
    lx, ly, _ = traj.offset_point(s_look, p.lateral_offset)
    dx, dy = lx - x, ly - y
    xr = math.cos(yaw) * dx + math.sin(yaw) * dy
    yr = -math.sin(yaw) * dx + math.cos(yaw) * dy
    d2 = xr * xr + yr * yr
    kappa = 0.0 if d2 < 1e-6 else 2.0 * yr / d2
    kmax = p.max_curvature
    kappa = max(-kmax, min(kmax, kappa))

    # 4) Speed: leader speed feed-forward + along-track correction, then limits.
    reason = 'track'
    v_des = max(v_leader, 0.0) + p.k_along * along_error
    if along_error < -p.hold_tolerance:
        v_des, reason = 0.0, 'ahead_of_slot'
    elif v_leader < 0.02 and abs(along_error) < p.hold_tolerance:
        v_des, reason = 0.0, 'hold'
    kappa_ahead = traj.max_curvature(s_proj, s_proj + p.curvature_horizon)
    v_curve = p.v_max / (1.0 + p.curvature_slowdown * max(kappa_ahead, abs(kappa)))
    v_des = min(v_des, v_curve, p.v_max)
    # Lateral error: slow proportionally, stop if beyond the safe limit.
    if abs(cross_error) > p.max_cross_track:
        v_des, reason = 0.0, 'cross_track'
    elif abs(cross_error) > 0.5 * p.max_cross_track:
        v_des *= 0.5
    # Gap to the robot ahead.
    if gap_ahead < p.min_gap:
        v_des, reason = 0.0, 'gap'
    elif gap_ahead < p.slow_gap:
        v_des *= (gap_ahead - p.min_gap) / (p.slow_gap - p.min_gap)
    v_des = max(0.0, v_des)

    # 5) Rate limit (hard stops use the larger deceleration).
    if v_des > v_prev:
        v = min(v_des, v_prev + p.accel_max * dt)
    else:
        v = max(v_des, v_prev - p.decel_max * dt)
    if reason in ('gap', 'cross_track'):
        v = 0.0
    return ControlOutput(v, kappa, along_error, cross_error, s_proj, ref, reason)
