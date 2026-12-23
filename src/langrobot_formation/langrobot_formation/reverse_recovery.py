"""Coordinated column backup: all robots retrace the leader's DRIVEN path backwards together.

Pure Python (no ROS), unit-tested offline (test/test_recovery.py).

Why it is safe without rear sensors: every robot only moves backwards along the leader's recorded
trajectory, i.e. over ground the leader (and the column behind it) has already driven over
moments ago. Nothing else is used: no free-space assumption behind the tail beyond that path.

Coordination: one progress variable sigma(t) (0 -> D at ``speed``) drives every robot. Robot i
starts at arc length s_i0 on the trajectory and tracks the target s_i0 - sigma, so all robots
reverse the same distance at the same time and the arc-length spacing of the column is kept.
Steering is a reverse pure pursuit on the path behind each robot, clamped to the Ackermann
curvature limit. Each robot follows its own piece of path, so followers RETRACE the path
(a curved column backs along its curve) instead of copying the leader's velocity.

Abort (the caller then stops ALL robots) on: stale pose of any robot (communication), two robots
closer than ``min_separation``, lateral or along-track error over the limits, or timeout.
"""
import math
from dataclasses import dataclass

from langrobot_formation.trajectory import wrap_angle

RUNNING, DONE = 'running', 'done'


@dataclass
class RecoveryParams:
    distance: float = 1.0            # [m] reverse distance (reduced to the path available)
    min_distance: float = 0.4        # [m] less driven path than this behind the tail -> unavailable
    speed: float = 0.10              # [m/s] progress of the common reference
    max_speed: float = 0.18          # [m/s] per robot, incl. catch-up
    accel: float = 0.3
    k_along: float = 1.0             # [1/s] along-track correction gain
    lookahead: float = 0.35          # [m]
    max_curvature: float = 1.0 / 0.65   # Ackermann limit (R_min 0.60 m) with margin
    min_separation: float = 0.45     # [m] centre distance between any two robots
    max_lateral_error: float = 0.20  # [m]
    max_along_error: float = 0.30    # [m]
    comm_timeout: float = 0.5        # [s] pose age
    timeout: float = 30.0            # [s]
    goal_tolerance: float = 0.04     # [m]
    max_start_lateral: float = 0.30  # [m] a robot further off the path cannot retrace it
    max_start_heading: float = 0.7   # [rad] robot must face along the path


@dataclass
class ReversePlan:
    names: list                      # leader first, then slot order
    s0: list                         # start arc length per robot
    distance: float                  # actual reverse distance
    path_end_s: float                # s_start of the trajectory (nothing behind it is used)


def plan_reverse(traj, poses, spacing, p):
    """(ReversePlan, '') or (None, reason). poses: [(name, x, y, yaw)] leader first, slot order."""
    if len(traj) < 2:
        return None, 'no recorded trajectory'
    s0 = []
    prev = traj.s_end
    for k, (name, x, y, yaw) in enumerate(poses):
        lo = prev - (1.5 if k == 0 else spacing + 1.0)
        hi = prev + (0.1 if k == 0 else -max(spacing - 0.5, 0.0))
        s, lat, heading = traj.project(x, y, max(lo, traj.s_start), max(min(hi, traj.s_end), traj.s_start))
        if abs(lat) > p.max_start_lateral:
            return None, f'{name} is {lat:+.2f} m off the driven path'
        if abs(wrap_angle(yaw - heading)) > p.max_start_heading:
            return None, f'{name} does not face along the driven path'
        if k > 0 and prev - s < p.min_separation:
            return None, f'{name} too close to the robot ahead on the path'
        s0.append(s)
        prev = s
    available = s0[-1] - traj.s_start - 0.05
    d = min(p.distance, available)
    if d < p.min_distance:
        return None, f'only {max(available, 0.0):.2f} m of driven path behind the tail'
    return ReversePlan([q[0] for q in poses], s0, d, traj.s_start), ''


class ReverseController:

    def __init__(self, traj, plan, p):
        self.traj = traj
        self.plan = plan
        self.p = p
        self.sigma = 0.0
        self.t = 0.0
        self.s_est = list(plan.s0)
        self.v = [0.0] * len(plan.names)
        self.max_lateral = 0.0
        self.max_along = 0.0
        self.min_pair = math.inf
        self.spacing_log = []        # arc-length gaps between consecutive robots per step

    def _progress(self, i):
        """Distance reversed so far by robot i (from its start)."""
        return self.plan.s0[i] - self.s_est[i]

    def step(self, poses, dt):
        """poses: {name: (x, y, yaw, age_s)}. Returns ({name: (v, yaw_rate)}, status)."""
        p = self.p
        stop = {n: (0.0, 0.0) for n in self.plan.names}
        self.t += dt
        if self.t > p.timeout:
            return stop, 'abort: timeout'
        for n in self.plan.names:
            if n not in poses or poses[n][3] > p.comm_timeout:
                return stop, f'abort: communication lost ({n})'
        names = self.plan.names
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = poses[names[i]], poses[names[j]]
                d = math.hypot(a[0] - b[0], a[1] - b[1])
                self.min_pair = min(self.min_pair, d)
                if d < p.min_separation:
                    return stop, f'abort: separation {names[i]}-{names[j]} {d:.2f} m'
        self.sigma = min(self.plan.distance, self.sigma + p.speed * dt)
        cmds, all_done = {}, True
        for i, n in enumerate(names):
            x, y, yaw, _ = poses[n]
            s, lat, _ = self.traj.project(x, y, max(self.s_est[i] - 0.4, self.traj.s_start),
                                          min(self.s_est[i] + 0.2, self.traj.s_end))
            self.s_est[i] = s
            s_goal = self.plan.s0[i] - self.plan.distance
            target = self.plan.s0[i] - self.sigma
            e = s - target                     # > 0: behind schedule (must reverse more)
            self.max_lateral = max(self.max_lateral, abs(lat))
            self.max_along = max(self.max_along, abs(e))
            if abs(lat) > p.max_lateral_error:
                return stop, f'abort: {n} lateral error {lat:+.2f} m'
            if abs(e) > p.max_along_error:
                return stop, f'abort: {n} along-track error {e:+.2f} m'
            remaining = s - s_goal
            if remaining <= p.goal_tolerance:
                cmds[n] = (0.0, 0.0)
                self.v[i] = 0.0
                continue
            all_done = False
            v = min(p.max_speed, max(0.0, p.speed + p.k_along * e),
                    math.sqrt(2.0 * p.accel * remaining) + 0.02)
            v = min(v, self.v[i] + p.accel * dt)
            self.v[i] = v
            # Reverse pure pursuit on the path behind the robot (travel heading = yaw + pi).
            tx, ty, _ = self.traj.sample(max(s - p.lookahead, self.traj.s_start))
            if s - p.lookahead < self.traj.s_start:   # extend beyond the path start along its heading
                hx, hy, hh = self.traj.sample(self.traj.s_start)
                ext = self.traj.s_start - (s - p.lookahead)
                tx, ty = hx - ext * math.cos(hh), hy - ext * math.sin(hh)
            hdg = wrap_angle(yaw + math.pi)
            dx, dy = tx - x, ty - y
            lat_r = -math.sin(hdg) * dx + math.cos(hdg) * dy
            kappa = max(-p.max_curvature, min(p.max_curvature, 2.0 * lat_r / max(dx * dx + dy * dy, 1e-6)))
            cmds[n] = (-v, kappa * v)
        self.spacing_log.append([self.s_est[i] - self.s_est[i + 1] for i in range(len(names) - 1)])
        if all_done and self.sigma >= self.plan.distance - 1e-9:
            return stop, DONE
        return cmds, RUNNING
