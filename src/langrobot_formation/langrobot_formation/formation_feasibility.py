"""ASSEMBLABLE check for a formation at a place in a known map (pure Python, no ROS).

Given a validated shape (formation_catalog.py), the pose of the leader's slot (the anchor), the obstacle map
and the robots' current poses, decide whether the seven robots can assemble into it with the EXISTING planner:

  1. slots      every slot inside the map, the planner's discs free with ``slot_clearance`` and the complete
                chassis rectangle at least ``obstacle_gap`` from every obstacle; the straight approach lane
                behind each slot (the planner always enters a slot along it) free as well
  2. plan       Hungarian assignment on the SQUARED obstacle-aware path cost (squaring breaks the ties of robots
                moving the same way, which otherwise produce order-reversing assignments in a single lane),
                leader fixed to its slot; one Hybrid A* path per robot (Ackermann arcs, forward and reverse) and
                prioritised space-time reservation (multi_robot_assembly.py), with the priority order either by
                slot or front-first along the formation heading (unpacking a packed formation)
  3. verify     independent COMPLETE-FOOTPRINT check of the whole schedule (oriented 0.34 x 0.21 m rectangles,
                not the planner's discs): every pair of robots >= ``footprint_gap`` apart and every robot >=
                ``obstacle_gap`` from obstacles at every sampled instant (waiting, driving, parked)

Everything here is PLANNED, not executed. The map is the simulation-only prior map (known-map information).
"""
import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

from langrobot_formation import formation_catalog as fc
from langrobot_formation.multi_robot_assembly import MultiParams, plan_paths, schedule
from langrobot_formation.prior_map import reachable_mask


TRANSITION_ROBOT_GAP = 0.35     # [m] reserved gap between footprint discs for formation plans (assembly: 0.30).
                                 # Gazebo G15e: tracking deviated ~0.10 m from a 0.30 m plan in a dense reshuffle
                                 # and tripped the 0.38 m runtime guard. 0.35 -> planned disc distance >= 0.58 m:
                                 # ~0.10 m deviation stays above 0.38 m; 0.40 would exceed the 0.63 m disc distance
                                 # of the standard 0.8 m column itself, so no plan could start from a column.
PRIORITIES = ('slot', 'front_first', 'rear_first', 'nearest_first')


def transition_multi_params(mp=None):
    from dataclasses import replace
    mp = mp or MultiParams()
    return replace(mp, robot_gap=max(mp.robot_gap, TRANSITION_ROBOT_GAP))


@dataclass
class FeasibilityParams:
    slot_clearance: float = 0.265     # [m] planner disc radius 0.115 + margin 0.15 (swarm*.yaml plan_clearance)
    obstacle_gap: float = 0.10        # [m] complete chassis rectangle to the nearest obstacle
    footprint_gap: float = 0.20       # [m] complete chassis rectangles of two robots
    sample_dt: float = 0.2            # [s] schedule verification step
    edge_samples: int = 4             # points per rectangle edge for the obstacle check


@dataclass
class Report:
    level: str
    shape: object
    anchor: tuple
    world_slots: list = field(default_factory=list)
    problems: list = field(default_factory=list)       # [(slot indices, text)]
    assignment: dict = field(default_factory=dict)     # robot id -> slot index
    metrics: dict = field(default_factory=dict)
    schedule: object = None

    def to_dict(self):
        return {'level': self.level, 'type': self.shape.type, 'anchor': [round(v, 4) for v in self.anchor],
                'world_slots': [[round(v, 4) for v in s] for s in self.world_slots],
                'assignment': {int(k): int(v) for k, v in self.assignment.items()},
                'problems': [[list(ix), txt] for ix, txt in self.problems], 'metrics': self.metrics}


def place(shape, anchor):
    """World poses [(x, y, yaw)] of the slots, the leader's slot at ``anchor`` = (x, y, yaw)."""
    ax, ay, ayaw = anchor
    c, s = math.cos(ayaw), math.sin(ayaw)
    return [(ax + c * q.x - s * q.y, ay + s * q.x + c * q.y, fc._wrap(ayaw + q.yaw)) for q in shape.slots]


def _rect_points(pose, n):
    q = fc.Slot(pose[0], pose[1], pose[2])
    corners = fc.footprint(q)
    pts = []
    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        for k in range(n):
            t = k / n
            pts.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return pts


def footprint_obstacle_gap(grid, pose, n=4):
    """Approximate distance [m] from the complete chassis rectangle to the nearest obstacle (perimeter samples,
    minus half a cell). 0 if any sample lies in an obstacle or outside the map."""
    best = math.inf
    for x, y in _rect_points(pose, n):
        best = min(best, grid.clearance_at(x, y))
    return max(0.0, best - grid.res / 2)


def slot_problems(planner, grid, poses, fp, origin=None):
    """Per-slot problems. ``origin`` (x, y): slots must lie in the free area connected to it (the leader's
    position); default: the first slot."""
    probs = []
    ox, oy = origin if origin is not None else poses[0][:2]
    reach = reachable_mask(grid, (ox, oy), fp.slot_clearance)
    for k, (x, y, yaw) in enumerate(poses):
        r, c = grid.world_to_cell(x, y)
        if not grid.inside(r, c):
            probs.append(((k,), f'slot {k} at ({x:.2f}, {y:.2f}) is outside the map'))
            continue
        if not reach[r, c] and planner.pose_free(x, y, yaw):
            probs.append(((k,), f'slot {k} at ({x:.2f}, {y:.2f}) is free but not connected to the leader\'s area '
                                f'(separated by obstacles)'))
            continue
        if not planner.pose_free(x, y, yaw):
            probs.append(((k,), f'slot {k} at ({x:.2f}, {y:.2f}): obstacle clearance {grid.clearance_at(x, y):.2f} m '
                                f'< required {fp.slot_clearance:.2f} m'))
            continue
        gap = footprint_obstacle_gap(grid, (x, y, yaw), fp.edge_samples)
        if gap < fp.obstacle_gap:
            probs.append(((k,), f'slot {k} at ({x:.2f}, {y:.2f}): chassis only {gap:.2f} m from an obstacle '
                                f'(minimum {fp.obstacle_gap:.2f} m)'))
            continue
        ap = planner.p.approach
        for i in range(1, 6):
            d = ap * i / 5
            px, py = x - d * math.cos(yaw), y - d * math.sin(yaw)
            if not planner.pose_free(px, py, yaw):
                probs.append(((k,), f'slot {k}: the {ap:.1f} m straight approach lane behind it is blocked at '
                                    f'({px:.2f}, {py:.2f})'))
                break
    return probs


def _poses_at(sched, starts, t):
    out = {}
    for r in sched.order:
        tp = sched.timed[r]
        local = t - sched.delay[r]
        out[r] = tuple(starts[r]) if local <= 0 or tp.duration == 0 else tuple(tp.sample(np.array([local]))[0])
    return out


def verify_footprints(sched, starts, grid, fp):
    """Complete-footprint check of a planned schedule. Returns (min robot gap, min obstacle gap, violations)."""
    min_pair, min_obs, bad = math.inf, math.inf, []
    end = sched.makespan
    for t in np.arange(0.0, end + fp.sample_dt, fp.sample_dt):
        poses = _poses_at(sched, starts, float(t))
        prints = {r: fc.footprint(fc.Slot(*poses[r])) for r in poses}
        ids = sorted(poses)
        for i, a in enumerate(ids):
            for b in ids[:i]:
                if math.dist(poses[a][:2], poses[b][:2]) > 1.0:          # rectangles cannot be closer than 0.6 m
                    continue
                g = fc.polygon_gap(prints[a], prints[b])
                min_pair = min(min_pair, g)
                if g < fp.footprint_gap - 1e-9 and len(bad) < 20:
                    bad.append(((b, a), f't = {t:.1f} s: robots {b} and {a} footprints {g:.2f} m apart '
                                        f'(minimum {fp.footprint_gap:.2f} m)'))
        for r in ids:
            if sched.timed[r].duration == 0 and t > 0:
                continue                                               # never moves: checked at t = 0
            g = footprint_obstacle_gap(grid, poses[r], fp.edge_samples)
            min_obs = min(min_obs, g)
            if g < fp.obstacle_gap - 1e-9 and len(bad) < 20:
                bad.append(((r,), f't = {t:.1f} s: robot {r} chassis {g:.2f} m from an obstacle '
                                  f'(minimum {fp.obstacle_gap:.2f} m)'))
    return min_pair, min_obs, bad


def assess(shape, anchor, grid, planner, starts, leader_id, mp=None, fp=None, plan=True, assignment=None):
    """Report with level GEOMETRY_INVALID / GEOMETRY_VALID (does not fit or cannot be planned here) /
    ASSEMBLABLE (planned and footprint-verified). Nothing moves."""
    mp, fp = transition_multi_params(mp), fp or FeasibilityParams()
    rep = Report(fc.GEOMETRY_VALID, shape, tuple(anchor))
    if shape.problems:
        rep.level, rep.problems = fc.GEOMETRY_INVALID, list(shape.problems)
        return rep
    rep.world_slots = place(shape, anchor)
    if len(starts) != len(rep.world_slots) or leader_id not in starts:
        rep.problems.append(((), f'{len(starts)} robot poses for {len(rep.world_slots)} slots (leader {leader_id} '
                                 f'{"known" if leader_id in starts else "missing"})'))
        return rep
    rep.problems = slot_problems(planner, grid, rep.world_slots, fp, origin=starts[leader_id][:2])
    if rep.problems or not plan:
        return rep
    t0, w0 = time.process_time(), time.time()
    sched, last_err = None, ''
    try:
        rep.assignment = dict(assignment) if assignment else assign_squared(planner, grid, starts, rep.world_slots,
                                                                            leader_id)
    except ValueError as ex:
        rep.problems.append(((), f'not plannable here: {ex}'))
        return rep
    for priority in PRIORITIES:
        order = _priority(priority, rep.assignment, starts, anchor[2], rep.world_slots)
        slots2 = [rep.world_slots[rep.assignment[r]] for r in order]
        a2 = {r: i for i, r in enumerate(order)}
        try:
            paths = plan_paths(planner, starts, a2, slots2, mp)
            sched = schedule(starts, a2, paths, mp)
            rep.metrics['priority'] = priority
            break
        except ValueError as ex:
            last_err = f'{ex} (priority {priority}; slot numbers in priority order)'
    if sched is None:
        rep.problems.append(((), f'not plannable here: {last_err}'))
        rep.metrics['planning_cpu_s'] = round(time.process_time() - t0, 2)
        return rep
    sched.assignment = dict(rep.assignment)            # report the real slot indices
    cpu, wall = time.process_time() - t0, time.time() - w0
    min_pair, min_obs, bad = verify_footprints(sched, starts, grid, fp)
    lengths = {r: float(sched.timed[r].length) for r in sched.order}
    straight = {r: math.dist(starts[r][:2], rep.world_slots[sched.assignment[r]][:2]) for r in sched.order}
    rep.schedule = sched
    rep.metrics.update({
        'planning_cpu_s': round(cpu, 2), 'planning_wall_s': round(wall, 2),
        'planned_makespan_s': round(sched.makespan, 1), 'sequential_time_s': round(sched.sequential_time, 1),
        'max_moving_together': sched.concurrency(),
        'total_path_m': round(sum(lengths.values()), 2), 'max_path_m': round(max(lengths.values()), 2),
        'path_efficiency': round(sum(straight.values()) / max(1e-6, sum(lengths.values())), 3),
        'cusps': sum(sum(1 for a, b in zip(p, p[1:], strict=False) if a[3] != b[3]) for p in sched.paths.values()),
        'planned_min_disc_distance_m': round(sched.min_separation, 3) if math.isfinite(sched.min_separation) else None,
        'min_footprint_gap_m': round(min_pair, 3) if math.isfinite(min_pair) else None,
        'min_obstacle_gap_m': round(min_obs, 3) if math.isfinite(min_obs) else None})
    if bad:
        rep.problems += bad
        return rep
    rep.level = fc.ASSEMBLABLE
    return rep


def assign_squared(planner, grid, starts, slots, leader_id):
    """{robot id: slot}: leader -> 0, followers by the Hungarian method on the squared geodesic distance from the
    robot to the slot's approach pre-pose (the planner enters every slot along that lane). Deterministic."""
    ap = planner.p.approach
    fields = [planner._heuristic_field(grid, (x - ap * math.cos(yaw), y - ap * math.sin(yaw))) for x, y, yaw in slots]

    def cost(rid, k):
        r, c = grid.world_to_cell(*starts[rid][:2])
        v = fields[k][r, c] if grid.inside(r, c) else math.inf
        return float(v) ** 2 if math.isfinite(v) else 1e12

    followers = sorted(r for r in starts if r != leader_id)
    out = {leader_id: 0}
    if followers:
        m = np.array([[cost(f, k) for k in range(1, len(slots))] for f in followers])
        rows, cols = linear_sum_assignment(m)
        for i, j in zip(rows, cols, strict=False):
            if m[i, j] >= 1e12:
                raise ValueError(f'robot {followers[i]} cannot reach slot {j + 1}')
            out[followers[i]] = int(j) + 1
    return out


def _priority(kind, assignment, starts, heading, slots=None):
    if kind == 'slot':
        return sorted(assignment, key=lambda r: (assignment[r], r))
    if kind == 'nearest_first' and slots is not None:
        return sorted(assignment, key=lambda r: (round(math.dist(starts[r][:2], slots[assignment[r]][:2]), 3), r))
    c, s = math.cos(heading), math.sin(heading)
    sign = -1.0 if kind == 'front_first' else 1.0
    return sorted(assignment, key=lambda r: (sign * (starts[r][0] * c + starts[r][1] * s), r))


AHEAD_STEPS = (0.0, 1.0, 2.0, 3.0, 4.0, 6.0)


def find_assembly(shape, leader_pose, grid, planner, starts, leader_id, mp=None, fp=None, ahead=AHEAD_STEPS):
    """Stationary re-assembly: try anchors ``ahead`` metres in front of the leader (its heading), nearest first;
    the first ASSEMBLABLE report wins (deterministic). Returns (report, tried [(ahead, level, first problem)])."""
    tried, best = [], None
    x, y, yaw = leader_pose
    for d in ahead:
        anchor = (x + d * math.cos(yaw), y + d * math.sin(yaw), yaw)
        rep = assess(shape, anchor, grid, planner, starts, leader_id, mp, fp)
        rep.metrics['anchor_ahead_m'] = d
        tried.append((d, rep.level, rep.problems[0][1] if rep.problems else ''))
        if rep.level == fc.ASSEMBLABLE:
            return rep, tried
        if rep.level == fc.GEOMETRY_INVALID:
            return rep, tried
        best = best or rep
    return best, tried


def suggest_alternatives(name, params, anchor, planner, grid, fp=None, limit=5):
    """Variations whose slots are free here (slot check only, NOT planned): rotations, smaller scale, then other
    formation types with default parameters, narrowest first."""
    fp = fp or FeasibilityParams()
    out = []

    def fits(n, p):
        try:
            s = fc.build(n, p)
        except fc.FormationError:
            return None
        if s.problems or slot_problems(planner, grid, place(s, anchor), fp, origin=anchor[:2]):
            return None
        return s
    base = dict(params or {})
    for rot in (90.0, -90.0, 180.0):
        p = dict(base, orientation_deg=rot)
        if fits(name, p):
            out.append((name, p))
    for scale in (0.9, 0.8):
        p = dict(base, scale=scale)
        if fits(name, p):
            out.append((name, p))
    others = sorted((n for n in fc.CATALOG if n not in (name, 'custom')), key=lambda n: fc.build(n).width)
    for n in others:
        if len(out) >= limit:
            break
        if fits(n, {}):
            out.append((n, {}))
    return out[:limit]
