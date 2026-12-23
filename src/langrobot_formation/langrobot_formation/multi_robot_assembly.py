"""Coordinated SIMULTANEOUS assembly of the column (pure Python + numpy/scipy, no ROS).

Unit-tested offline in test/test_multi_assembly.py. Reuses AssemblyPlanner (Hybrid A*, Ackermann
arcs, forward + reverse, two-disc footprint) and PathTracker (pure pursuit with cusps).

1. ASSIGNMENT    leader (permanent id from the registry) -> slot 0; followers -> slots 1..N by
                 the Hungarian method (scipy linear_sum_assignment) on the obstacle-aware geodesic
                 distance from each robot to each slot's approach pre-pose.
2. PATHS         one Hybrid A* path per robot, in slot order: robots earlier in the order are
                 obstacles at their SLOTS (parked for good), robots later in the order at their
                 START poses (possibly still waiting). Everything else is a TIMING question (step 4).
3. TIMING        each path gets a speed profile per constant-direction segment
                 v(s) = min(v_max/(1+0.5|kappa|), sqrt(2 a s), sqrt(2 a (L - s))) and a pause at
                 every cusp, i.e. a reference pose(t) and arc length s(t).
4. RESERVATION   prioritised planning in space-time: robots are scheduled in slot order (front
                 first, so approach lanes are passed before the slots behind them are occupied).
                 Each robot gets the SMALLEST start delay such that its whole timeline
                 (wait at start -> drive -> stay at the slot forever) keeps every footprint disc
                 at least ``reserve_distance`` (= min_disc_distance + planning_margin) from every
                 disc of every already-scheduled robot
                 at every sampled time (dt), and from the start poses of robots not yet scheduled.
                 Robots without conflicts get delay 0 and move at the same time.
5. EXECUTION     a common schedule clock tau. Each robot tracks its reference arc length
                 s_ref(tau - delay_i): speed = clamp(v_ref + k_s (s_ref - s), 0, ...), never ahead
                 of the schedule. If any robot lags, tau slows down for everybody
                 (rate = 1 below lag_soft, 0 at lag_hard), so the relative timing - and with it the
                 reserved separation - is kept. The coordinator freezes tau on safety stops, stale
                 poses or a runtime separation violation, and replans after a stall.
"""
import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment

from langrobot_formation.assembly_planner import PathTracker, TrackerParams, path_length, split_segments


@dataclass
class MultiParams:
    v_max: float = 0.30
    accel: float = 0.4
    cusp_pause: float = 0.5           # [s] stand still at a cusp
    dt: float = 0.1                   # reservation time step [s]
    disc_radius: float = 0.115        # footprint discs (AssemblyPlanner)
    disc_offsets: tuple = (-0.085, 0.085)
    robot_gap: float = 0.30           # min free gap between footprint discs of two robots [m]
    start_obstacle_radius: float = 0.42
    delay_step: float = 0.5           # [s] start-delay search step
    max_delay: float = 400.0          # [s]
    k_s: float = 1.0                  # schedule tracking gain [1/s]
    ahead_tolerance: float = 0.03     # [m] never run ahead of the schedule by more than this
    lag_soft: float = 0.10            # [m] clock slows down beyond this lag
    lag_hard: float = 0.25            # [m] clock stops at this lag
    planning_margin: float = 0.0      # [m] extra distance used ONLY by the start-delay search (planning_margin_m)

    def __post_init__(self):
        if not 0.0 <= self.planning_margin <= 0.5:
            raise ValueError(f'planning_margin = {self.planning_margin} m is outside 0..0.5 m')

    @property
    def min_disc_distance(self):
        """Safety distance between footprint discs of two robots [m]; plans below it are refused."""
        return 2 * self.disc_radius + self.robot_gap

    @property
    def reserve_distance(self):
        """Distance the start-delay search keeps: the safety distance plus ``planning_margin``."""
        return self.min_disc_distance + self.planning_margin


# ---------------------------------------------------------------------------- 1. assignment
def assign_slots(planner, starts, slots, leader_id):
    """starts {robot_id: (x, y, yaw)} world; slots [(x, y, yaw)] (slot 0 = front).
    Returns {robot_id: slot_index}; raises ValueError if a robot cannot reach any free slot."""
    approach = planner.p.approach
    fields = []
    for sx, sy, syaw in slots:
        pre = (sx - approach * math.cos(syaw), sy - approach * math.sin(syaw))
        fields.append(planner._heuristic_field(planner.grid, pre))

    def cost(rid, k):
        r, c = planner.grid.world_to_cell(*starts[rid][:2])
        if not planner.grid.inside(r, c):
            return 1e6
        v = fields[k][r, c]
        return float(v) if math.isfinite(v) else 1e6

    followers = sorted(r for r in starts if r != leader_id)
    out = {leader_id: 0}
    if followers:
        m = np.array([[cost(f, k) for k in range(1, len(slots))] for f in followers])
        rows, cols = linear_sum_assignment(m)
        for i, j in zip(rows, cols, strict=False):
            if m[i, j] >= 1e6:
                raise ValueError(f'robot {followers[i]} cannot reach slot {j + 1}')
            out[followers[i]] = int(j) + 1
    return out


# ---------------------------------------------------------------------------- 2. paths
def plan_paths(planner, starts, assignment, slots, p):
    """{robot_id: path} (path = [(x, y, yaw, dir)]), planned in slot (priority) order.

    Obstacles for the robot at priority i: robots EARLIER in the order at their SLOTS (they will be
    parked there for good) and robots LATER in the order at their START poses (they may still be
    waiting there). Earlier robots' start poses are left to the timing step (they leave). Approach
    lanes lie behind their slot, so they never need the slots in front. A robot already on its slot
    gets a one-point path. Raises ValueError with the robot id when no path exists."""
    order = sorted(assignment, key=lambda r: assignment[r])
    paths = {}
    for i, rid in enumerate(order):
        k = assignment[rid]
        sx, sy, syaw = starts[rid]
        gx, gy, gyaw = slots[k]
        if math.hypot(sx - gx, sy - gy) < 0.05 and abs(math.atan2(math.sin(syaw - gyaw), math.cos(syaw - gyaw))) < 0.1:
            paths[rid] = [(sx, sy, syaw, 1)]
            continue
        obstacles = [(slots[assignment[o]][0], slots[assignment[o]][1], p.start_obstacle_radius) for o in order[:i]]
        obstacles += [(starts[o][0], starts[o][1], p.start_obstacle_radius) for o in order[i + 1:]]
        path = planner.plan(starts[rid], slots[k], obstacles)
        if path is None:
            raise ValueError(f'no path for robot {rid} to slot {k}')
        paths[rid] = path
    return paths


# ---------------------------------------------------------------------------- 3. timing
class TimedPath:
    """Reference trajectory: arc length s(t), pose(t), speed v(t) for one path."""

    def __init__(self, path, p):
        self.path = path
        self.p = p
        if len(path) < 2:
            self.t = np.array([0.0])
            self.s = np.array([0.0])
            self.xy = np.array([[path[0][0], path[0][1]]])
            self.yaw = np.array([path[0][2]])
            self.v = np.array([0.0])
            self.duration = 0.0
            self.length = 0.0
            return
        ts, ss, xy, yaw, vs = [], [], [], [], []
        t = s0 = 0.0
        for seg in split_segments(path):
            pts = np.array([[q[0], q[1]] for q in seg])
            yw = np.array([q[2] for q in seg])
            ds = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
            sl = np.concatenate([[0.0], np.cumsum(ds)])
            L = sl[-1]
            dyaw = np.abs(np.arctan2(np.sin(np.diff(yw)), np.cos(np.diff(yw))))
            kap = np.concatenate([dyaw / np.maximum(ds, 1e-6), [0.0]])
            vcap = p.v_max / (1.0 + 0.5 * kap)
            v = np.minimum(vcap, np.minimum(np.sqrt(2 * p.accel * sl), np.sqrt(2 * p.accel * (L - sl))))
            v = np.maximum(v, 0.02)                       # avoid zero speed inside a segment
            if ts:                                         # cusp: stand still
                t += p.cusp_pause
                ts.append(t)
                ss.append(s0)
                xy.append(pts[0])
                yaw.append(yw[0])
                vs.append(0.0)
            for i in range(len(sl)):
                if i > 0:
                    t += ds[i - 1] / max(0.5 * (v[i - 1] + v[i]), 0.02)
                ts.append(t)
                ss.append(s0 + sl[i])
                xy.append(pts[i])
                yaw.append(yw[i])
                vs.append(0.0 if i in (0, len(sl) - 1) else float(v[i]))
            s0 += L
        self.t, self.s, self.xy = np.array(ts), np.array(ss), np.array(xy)
        self.yaw, self.v = np.array(yaw), np.array(vs)
        self.duration, self.length = float(self.t[-1]), float(s0)

    def ref(self, t):
        """(s_ref, v_ref) at local time t (before start: s=0, after the end: s=length)."""
        if t <= 0.0 or self.duration == 0.0:
            return 0.0, 0.0
        if t >= self.duration:
            return self.length, 0.0
        return float(np.interp(t, self.t, self.s)), float(np.interp(t, self.t, self.v))

    def sample(self, times):
        """Poses (n, 3) at local times (clamped to [0, duration])."""
        tt = np.clip(times, 0.0, self.duration)
        x = np.interp(tt, self.t, self.xy[:, 0])
        y = np.interp(tt, self.t, self.xy[:, 1])
        yaw = np.interp(tt, self.t, np.unwrap(self.yaw))
        return np.stack([x, y, yaw], axis=1)


def _discs(poses, p):
    """(n, 2 discs, 2) disc centres for poses (n, 3)."""
    out = []
    for o in p.disc_offsets:
        out.append(np.stack([poses[:, 0] + o * np.cos(poses[:, 2]), poses[:, 1] + o * np.sin(poses[:, 2])], axis=1))
    return np.stack(out, axis=1)


def _min_disc_distance(a, b):
    """Per time step minimum distance between any disc of a and any disc of b: (n,)."""
    d = a[:, :, None, :] - b[:, None, :, :]
    return np.sqrt((d ** 2).sum(-1)).min(axis=(1, 2))


# ---------------------------------------------------------------------------- 4. reservation
@dataclass
class Schedule:
    order: list                  # robot ids in scheduling (priority) order
    assignment: dict             # robot id -> slot
    paths: dict                  # robot id -> path
    timed: dict                  # robot id -> TimedPath
    delay: dict                  # robot id -> start delay [s]
    min_separation: float        # planned minimum disc distance over the horizon [m]

    @property
    def makespan(self):
        return max(self.delay[r] + self.timed[r].duration for r in self.order)

    @property
    def sequential_time(self):
        """Time the same paths need when driven one after another (for comparison)."""
        return sum(self.timed[r].duration for r in self.order)

    def concurrency(self, dt=0.5):
        """Maximum number of robots moving at the same time in the plan."""
        best = 0
        for t in np.arange(0.0, self.makespan + dt, dt):
            n = sum(1 for r in self.order if self.timed[r].duration > 0 and
                    self.delay[r] <= t < self.delay[r] + self.timed[r].duration)
            best = max(best, n)
        return best


def schedule_record(sched):
    """Plain-data summary of a schedule for result files: who goes where, in which order, starting when."""
    return {'reservation_order': [int(r) for r in sched.order],
            'assignment': {int(r): int(k) for r, k in sched.assignment.items()},
            'start_delay_s': {int(r): round(float(sched.delay[r]), 1) for r in sched.order},
            'drive_time_s': {int(r): round(float(sched.timed[r].duration), 1) for r in sched.order},
            'makespan_s': round(float(sched.makespan), 1),
            'min_disc_distance_m': round(float(sched.min_separation), 3)}


def _timeline(own, start_disc, k, n):
    """Disc array over n steps: waiting at the start for k steps, then the path, then parked."""
    m = len(own)
    if k >= n:
        return np.repeat(start_disc, n, axis=0)
    body = own[:max(0, n - k)]
    tail = n - k - len(body)
    parts = [np.repeat(start_disc, k, axis=0), body]
    if tail > 0:
        parts.append(np.repeat(own[-1:], tail, axis=0))
    return np.concatenate(parts, axis=0) if m else np.repeat(start_disc, n, axis=0)


def schedule(starts, assignment, paths, p):
    """Prioritised space-time reservation. Returns a Schedule or raises ValueError.

    Each path's footprint is sampled once at dt; a start delay shifts it in time. Only the window
    until everybody involved is parked is checked: after that all robots are static, and the last
    sample of the window covers the final configuration."""
    order = sorted(assignment, key=lambda r: assignment[r])
    timed = {r: TimedPath(paths[r], p) for r in order}
    own = {r: _discs(timed[r].sample(np.arange(int(math.ceil(timed[r].duration / p.dt)) + 1) * p.dt), p)
           for r in order}
    start_discs = {r: _discs(np.array([starts[r]]), p) for r in order}
    k_step = max(1, int(round(p.delay_step / p.dt)))
    k_max = int(p.max_delay / p.dt)
    sched = {}                   # robot -> delay in steps
    min_sep = math.inf
    for r in order:
        found = False
        for k in range(0, k_max + 1, k_step):
            end_steps = [sched[o] + len(own[o]) for o in sched] + [k + len(own[r])]
            n = max(end_steps) + 1
            mine = _timeline(own[r], start_discs[r], k, n)
            ok, sep = True, math.inf
            for o in sched:
                other = _timeline(own[o], start_discs[o], sched[o], n)
                m = float(_min_disc_distance(mine, other).min())
                sep = min(sep, m)
                if m < p.reserve_distance:
                    ok = False
                    break
            if ok:
                for o in order:      # not yet scheduled: still standing at the start pose
                    if o in sched or o == r:
                        continue
                    m = float(_min_disc_distance(mine, np.repeat(start_discs[o], n, axis=0)).min())
                    sep = min(sep, m)
                    if m < p.reserve_distance:
                        ok = False
                        break
            if ok:
                sched[r] = k
                min_sep = min(min_sep, sep)
                found = True
                break
        if not found:
            raise ValueError(f'no conflict-free start delay for robot {r} within {p.max_delay:.0f} s')
    return Schedule(order, dict(assignment), paths, timed, {r: sched[r] * p.dt for r in order}, min_sep)


def plan_assembly(planner, starts, slots, leader_id, p=None, assignment=None):
    """Full pipeline: assignment -> paths -> reservation schedule."""
    p = p or MultiParams()
    assignment = assignment or assign_slots(planner, starts, slots, leader_id)
    paths = plan_paths(planner, starts, assignment, slots, p)
    return schedule(starts, assignment, paths, p)


# ---------------------------------------------------------------------------- 5. execution
class ScheduledTracker(PathTracker):
    """PathTracker whose speed is capped so the robot follows its time schedule."""

    def __init__(self, timed, delay, p, tracker_params=None):
        super().__init__(timed.path if len(timed.path) > 1 else timed.path * 2,
                         tracker_params or TrackerParams(v_max=p.v_max + 0.05))
        self.timed, self.delay, self.mp = timed, delay, p
        self.seg_offset = [0.0]
        for seg in self.segments[:-1]:
            self.seg_offset.append(self.seg_offset[-1] + path_length(seg))
        self.lag = 0.0
        if timed.duration == 0.0:
            self.done = True

    def progress(self):
        seg = self.segments[self.seg]
        s = self.seg_offset[self.seg]
        for a, b in zip(seg[:self.idx], seg[1:self.idx + 1], strict=False):
            s += math.hypot(b[0] - a[0], b[1] - a[1])
        return s

    def step_scheduled(self, pose, tau):
        """(v, yaw_rate) for schedule time tau."""
        if self.done:
            self.lag = 0.0
            return 0.0, 0.0
        s_ref, v_ref = self.timed.ref(tau - self.delay)
        v, w = self.step(pose)                     # updates idx/seg, cusp handling, steering
        e = s_ref - self.progress()
        self.lag = e
        if e < -self.mp.ahead_tolerance or (s_ref <= 0.0 and tau < self.delay):
            return 0.0, 0.0                        # ahead of schedule / not started yet
        cap = max(0.0, v_ref + self.mp.k_s * e)
        if abs(v) > cap:
            scale = cap / abs(v) if abs(v) > 1e-9 else 0.0
            return v * scale, w * scale
        return v, w


def clock_rate(lags, p):
    """Schedule clock speed from the robots' lags (positive = behind schedule)."""
    worst = max([0.0] + list(lags))
    if worst <= p.lag_soft:
        return 1.0
    if worst >= p.lag_hard:
        return 0.0
    return 1.0 - (worst - p.lag_soft) / (p.lag_hard - p.lag_soft)
