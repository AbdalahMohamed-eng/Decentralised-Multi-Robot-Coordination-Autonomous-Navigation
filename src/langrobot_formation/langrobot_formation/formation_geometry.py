"""Formation shapes, parameter validation and slot assignment (pure Python, no ROS).

A formation is a list of slots in the LEADER'S PATH COORDINATES: ``s`` metres of arc length behind
the leader and ``d`` metres to the left of its path. Slot 0 is the leader, always (0, 0): it stays
the only navigator. New formations are added with ``@formation(number, name, parameters)``.
Design: docs/architecture/LANGROBOT_DYNAMIC_FORMATIONS_PROPOSAL.md.
"""
import math
from dataclasses import dataclass, field

N_ROBOTS = 7
MIN_CENTRE_DISTANCE = 0.70      # [m] between any two slots (robot 0.34 x 0.20 m)
MIN_LANE = 0.75                 # [m] lateral distance between neighbouring lanes
MAX_GRID_WIDTH = 1.6            # [m]
MAX_WIDTH = 1.8                 # [m]
MAX_DEPTH = 7.5                 # [m] rearmost slot; the leader keeps 12 m of path history
ROBOT_MIN_TURN = 0.60           # [m] wheelbase / tan(max steering)
TURN_MARGIN = 0.15              # [m]
LEADER_SPEED = 0.35             # [m/s]
FOLLOWER_SPEED = 0.45           # [m/s]
LONGITUDINAL, LATERAL = 0, 1


class FormationError(ValueError):
    pass


@dataclass(frozen=True)
class Slot:
    s: float                    # [m] behind the leader along its path
    d: float                    # [m] left of the path
    team: str = ''


@dataclass
class Shape:
    formation_id: int
    name: str
    slots: list                 # index 0 = leader
    params: dict = field(default_factory=dict)

    @property
    def max_lateral(self):
        return max(abs(q.d) for q in self.slots)

    @property
    def width(self):
        return max(q.d for q in self.slots) - min(q.d for q in self.slots)

    @property
    def depth(self):
        return max(q.s for q in self.slots)

    @property
    def min_distance(self):
        return min(math.hypot(a.s - b.s, a.d - b.d) for i, a in enumerate(self.slots) for b in self.slots[:i])

    @property
    def has_lanes(self):
        return self.max_lateral > 1e-6

    @property
    def min_leader_radius(self):
        """Tightest leader turn the inner lane can still follow; None = no extra restriction."""
        return ROBOT_MIN_TURN + self.max_lateral + TURN_MARGIN if self.has_lanes else None

    @property
    def leader_speed_cap(self):
        """Leader speed at which the outer lane stays within the follower speed limit."""
        if not self.has_lanes:
            return LEADER_SPEED
        r = self.min_leader_radius
        return min(LEADER_SPEED, FOLLOWER_SPEED * r / (r + self.max_lateral))


REGISTRY = {}                   # number -> (name, allowed parameter names, builder)


def formation(number, name, *params):
    def add(fn):
        if number in REGISTRY:
            raise FormationError(f'formation number {number} registered twice')
        REGISTRY[number] = (name, params, fn)
        return fn
    return add


def _value(p, key, default, lo, hi):
    v = p.get(key, 0)
    v = default if not v else v
    if not isinstance(v, (int, float)) or not math.isfinite(v) or not lo - 1e-6 <= v <= hi + 1e-6:
        raise FormationError(f'{key} = {v} outside [{lo}, {hi}]')
    return v


@formation(0, 'column', 'spacing')
def _column(p):
    sp = _value(p, 'spacing', 0.8, 0.7, 1.2)
    return [Slot(sp * k, 0.0) for k in range(N_ROBOTS)], {'spacing': sp}


@formation(1, 'grid', 'rows', 'cols', 'lateral_spacing', 'longitudinal_spacing')
def _grid(p):
    rows, cols = int(_value(p, 'rows', 4, 1, 7)), int(_value(p, 'cols', 2, 1, 7))
    w = _value(p, 'lateral_spacing', MIN_LANE, MIN_LANE, 0.8)
    length = _value(p, 'longitudinal_spacing', 0.8, MIN_LANE, 1.2)
    if rows * cols < N_ROBOTS:
        raise FormationError(f'{rows} x {cols} grid holds only {rows * cols} of {N_ROBOTS} robots')
    if (cols - 1) * w > MAX_GRID_WIDTH:
        raise FormationError(f'{cols} columns at {w} m are {(cols - 1) * w:.2f} m wide (limit {MAX_GRID_WIDTH})')
    lead = (cols - 1) // 2                          # leader: front row, centre-most column
    cells = [(r, c) for r in range(rows) for c in range(cols) if (r, c) != (0, lead)]
    slots = [Slot(0.0, 0.0)] + [Slot(r * length, (lead - c) * w) for r, c in cells[:N_ROBOTS - 1]]
    return slots, {'rows': rows, 'cols': cols, 'lateral_spacing': w, 'longitudinal_spacing': length}


@formation(2, 'circle', 'radius', 'center_robot')
def _circle(p):
    centre = bool(p.get('center_robot', False))
    r = _value(p, 'radius', 0.9, 0.75 if centre else 0.81, 0.9)
    ring = N_ROBOTS - (1 if centre else 0)
    slots = []
    for k in range(ring):                           # leader on the ring at the front (k = 0)
        a = 2 * math.pi * k / ring
        slots.append(Slot(r * (1 - math.cos(a)), r * math.sin(a) if abs(math.sin(a)) > 1e-9 else 0.0))
    if centre:
        slots.append(Slot(r, 0.0))
    return slots, {'radius': r, 'center_robot': centre}


@formation(3, 'two_teams', 'team_distance', 'team_axis', 'spacing')
def _teams(p):
    axis = int(p.get('team_axis', LONGITUDINAL) or LONGITUDINAL)
    if axis not in (LONGITUDINAL, LATERAL):
        raise FormationError(f'team_axis must be {LONGITUDINAL} (longitudinal) or {LATERAL} (lateral)')
    sp = _value(p, 'spacing', 0.8, 0.7, 1.2)
    if axis == LONGITUDINAL:
        gap = _value(p, 'team_distance', 1.6, 1.0, 3.0)
        a = [Slot(sp * k, 0.0, 'A') for k in range(3)]
        b = [Slot(2 * sp + gap + sp * k, 0.0, 'B') for k in range(4)]
    else:
        gap = _value(p, 'team_distance', MIN_LANE, MIN_LANE, 1.0)
        a = [Slot(sp * k, 0.0, 'A') for k in range(3)]
        b = [Slot(sp * k, -gap, 'B') for k in range(4)]
    return a + b, {'team_axis': axis, 'team_distance': gap, 'spacing': sp}


@formation(4, 'three_abreast', 'lateral_spacing', 'longitudinal_spacing')
def _abreast(p):
    w = _value(p, 'lateral_spacing', MIN_LANE, MIN_LANE, 0.8)
    length = _value(p, 'longitudinal_spacing', 0.8, MIN_LANE, 1.2)
    slots = [Slot(0.0, 0.0), Slot(0.0, w), Slot(0.0, -w), Slot(length, 0.0), Slot(length, w),
             Slot(length, -w), Slot(2 * length, 0.0)]
    return slots, {'lateral_spacing': w, 'longitudinal_spacing': length}


def build(formation_id, params=None):
    """Validated Shape, or FormationError with the reason."""
    params = {k: v for k, v in (params or {}).items() if v}          # 0 / False = "use the default"
    if formation_id not in REGISTRY:
        raise FormationError(f'unknown formation number {formation_id}; known: ' +
                             ', '.join(f'{n} {v[0]}' for n, v in sorted(REGISTRY.items())))
    name, allowed, fn = REGISTRY[formation_id]
    unused = sorted(set(params) - set(allowed))
    if unused:
        raise FormationError(f'{name} does not use: {", ".join(unused)}')
    slots, used = fn(params)
    shape = Shape(formation_id, name, slots, used)
    if len(shape.slots) != N_ROBOTS or (shape.slots[0].s, shape.slots[0].d) != (0.0, 0.0):
        raise FormationError(f'{name}: invalid slot list')
    if shape.min_distance < MIN_CENTRE_DISTANCE - 1e-6:
        raise FormationError(f'{name}: slots only {shape.min_distance:.2f} m apart (minimum {MIN_CENTRE_DISTANCE})')
    if shape.width > MAX_WIDTH:
        raise FormationError(f'{name}: {shape.width:.2f} m wide (limit {MAX_WIDTH})')
    if shape.depth > MAX_DEPTH:
        raise FormationError(f'{name}: rearmost robot {shape.depth:.2f} m behind the leader (limit {MAX_DEPTH})')
    return shape


def assign(shape, current, leader_id=1, team_a=(1, 2, 3)):
    """{robot_id: slot index}. ``current`` = {robot_id: (s, d)} where the robots are now.
    Deterministic: robots ordered by (distance behind the leader, left first, id) fill the slots
    ordered the same way; team formations keep team membership fixed by ID."""
    if leader_id not in current or len(current) != len(shape.slots):
        raise FormationError('every robot position (and the leader) must be known for assignment')
    out = {leader_id: 0}
    groups = {}
    for i, q in enumerate(shape.slots[1:], start=1):
        groups.setdefault(q.team, []).append(i)
    for team, indices in sorted(groups.items()):
        robots = [r for r in current if r != leader_id and (not team or (r in team_a) == (team == 'A'))]
        if len(robots) != len(indices):
            raise FormationError(f'team {team}: {len(robots)} robots for {len(indices)} slots')
        robots.sort(key=lambda r: (round(current[r][0], 1), -round(current[r][1], 1), r))
        indices.sort(key=lambda i: (round(shape.slots[i].s, 3), -round(shape.slots[i].d, 3), i))
        out.update(zip(robots, indices, strict=False))
    return out


def reorder_conflicts(current, targets, tol=0.3):
    """Pairs that would have to pass each other: ahead now, but behind in the target (same lane)."""
    bad = []
    for i in sorted(current):
        for j in sorted(current):
            if current[i][0] < current[j][0] - tol and targets[i][0] > targets[j][0] + 1e-3:
                bad.append((i, j))
    return bad


def segment_clearance(start, end, steps=50):
    """Smallest slot distance while every robot's offsets move linearly from start to end."""
    ids = sorted(start)
    best = math.inf
    for k in range(steps + 1):
        a = k / steps
        pos = {i: (start[i][0] + a * (end[i][0] - start[i][0]), start[i][1] + a * (end[i][1] - start[i][1]))
               for i in ids}
        best = min(best, min(math.dist(pos[i], pos[j]) for n, i in enumerate(ids) for j in ids[:n]))
    return best
