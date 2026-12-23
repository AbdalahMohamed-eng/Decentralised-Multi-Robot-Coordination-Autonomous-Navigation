"""Universal formation catalogue (pure Python, no ROS).

Generates the slots of 21 formation types (and custom position lists) in the FORMATION FRAME: x forward,
y left, metres; the leader's slot is at the origin. Validates parameters and geometry and classifies each shape:

  GEOMETRY_VALID  parameters in range, every pair of complete robot footprints (oriented 0.34 x 0.21 m rectangles)
                  separated by at least ``footprint_gap`` and every centre distance >= ``min_clearance``
  DRIVABLE        additionally a moving formation the existing system can drive: every follower in the leader's
                  lane (no side lanes), leader front-most, orientation 0, column limits of formation_geometry.py

ASSEMBLABLE (map, reachability, multi-robot schedule) is decided in formation_feasibility.py. Side-lane formations
are never DRIVABLE: they may only be assembled and held, in simulation (owner's decision, 2026-12-04). The front/rear
ultrasonic sensors are not lateral protection.

Design: docs/formations/FORMATION_DESIGN_PROPOSAL.md. Identity (robot ID) is never part of a shape: slots are
indices, robots are assigned to them later.
"""
import json
import math
from dataclasses import dataclass, field

N_ROBOTS = 7
FOOTPRINT_LENGTH = 0.34          # [m] chassis box (base.xacro), centred on base_footprint
FOOTPRINT_WIDTH = 0.21           # [m] rear track 0.18179 + wheel width 0.026
MIN_TURN_RADIUS = 0.601          # [m] wheelbase 0.23529 / tan(0.373302)
DEFAULT_MIN_CLEARANCE = 0.70     # [m] centre distance (as formation_geometry.MIN_CENTRE_DISTANCE)
DEFAULT_FOOTPRINT_GAP = 0.20     # [m] free gap between two complete footprints
MAX_EXTENT = 12.0                # [m] any formation, any direction (sanity limit; the map decides the rest)
DRIVE_MIN_SPACING = 0.70         # [m] drivable column limits (formation_geometry.py)
DRIVE_MAX_DEPTH = 7.5            # [m]

GEOMETRY_INVALID, GEOMETRY_VALID, ASSEMBLABLE, DRIVABLE = 'GEOMETRY_INVALID', 'GEOMETRY_VALID', 'ASSEMBLABLE', 'DRIVABLE'


class FormationError(ValueError):
    pass


@dataclass(frozen=True)
class Slot:
    x: float                     # [m] forward of the leader's slot
    y: float                     # [m] left of the leader's slot
    yaw: float = 0.0             # [rad] heading in the formation frame
    team: str = ''


@dataclass(frozen=True)
class Param:
    default: float
    lo: float
    hi: float
    unit: str
    help: str
    integer: bool = False


COMMON = {
    'orientation_deg': Param(0.0, -180.0, 180.0, 'deg', 'rotation of the whole formation about the leader slot'),
    'scale': Param(1.0, 0.5, 3.0, '', 'multiplies every distance after generation'),
    'min_clearance': Param(DEFAULT_MIN_CLEARANCE, 0.60, 3.0, 'm', 'minimum centre distance between two robots'),
    'leader_slot': Param(0, 0, N_ROBOTS - 1, '', 'slot taken by the leader (0 = front-most); static formations only',
                         integer=True),
    'robot_count': Param(N_ROBOTS, 2, N_ROBOTS, '', 'robots in the formation (execution needs all 7)', integer=True),
}
SP = Param(0.80, 0.50, 3.0, 'm', 'distance between neighbouring robots')
LONG = Param(0.80, 0.50, 3.0, 'm', 'distance between rows (along x)')
LAT = Param(0.80, 0.50, 3.0, 'm', 'distance between lanes (along y)')
ANGLE = Param(45.0, 15.0, 75.0, 'deg', 'angle of each arm from the formation axis')
ROWS = Param(4, 1, 7, '', 'rows', integer=True)
COLS = Param(2, 1, 7, '', 'columns', integer=True)
TEAM_GAP = Param(1.6, 0.7, 5.0, 'm', 'distance between the teams')


@dataclass
class FormationType:
    name: str
    description: str
    params: dict
    build: object                # fn(p: dict, n: int) -> list[Slot] (index 0 = default leader slot)
    aliases: tuple = ()
    existing_id: int = -1        # number in formation_geometry.py / SetFormation.srv, -1 = none


CATALOG = {}


def formation(name, description, aliases=(), existing_id=-1, **params):
    def add(fn):
        if name in CATALOG:
            raise FormationError(f'formation {name} registered twice')
        CATALOG[name] = FormationType(name, description, params, fn, tuple(aliases), existing_id)
        return fn
    return add


def _rows(counts, long_sp, lat_sp, team=''):
    """Rows front to back; each row centred on the axis, filled centre first is NOT applied (left to right)."""
    out = []
    for r, k in enumerate(counts):
        for j in range(k):
            out.append(Slot(-r * long_sp, ((k - 1) / 2 - j) * lat_sp, 0.0, team))
    return out


def _lanes(n, lanes, long_sp, lat_sp):
    """n robots in ``lanes`` parallel lanes, filled row by row (centre lane first in each row)."""
    order = sorted(range(lanes), key=lambda c: (abs(c - (lanes - 1) / 2), c))
    out = []
    for k in range(n):
        r, c = divmod(k, lanes)
        out.append(Slot(-r * long_sp, ((lanes - 1) / 2 - order[c]) * lat_sp))
    return out


def _grid_cells(rows, cols, long_sp, lat_sp, n, empty, hollow=False):
    cells = [(r, c) for r in range(rows) for c in range(cols)
             if not hollow or r in (0, rows - 1) or c in (0, cols - 1)]
    if empty:
        bad = [e for e in empty if not 0 <= e < len(cells)]
        if bad:
            raise FormationError(f'empty_cells {bad} outside 0..{len(cells) - 1}')
        cells = [cell for k, cell in enumerate(cells) if k not in set(empty)]
    if len(cells) < n:
        raise FormationError(f'{rows} x {cols}{" outline" if hollow else ""} has {len(cells)} positions '
                             f'for {n} robots')
    if len(cells) > n and not empty:
        cells = cells[:n]                         # default: the rearmost positions stay empty
    if len(cells) != n:
        raise FormationError(f'{len(cells)} positions left after empty_cells for {n} robots')
    lead_c = (cols - 1) // 2
    cells.sort(key=lambda rc: (rc[0], abs(rc[1] - lead_c), rc[1]))
    return [Slot(-r * long_sp, ((cols - 1) / 2 - c) * lat_sp) for r, c in cells]


@formation('column', 'single column: every robot in the leader\'s lane', existing_id=0, spacing=SP)
def _column(p, n):
    return [Slot(-k * p['spacing'], 0.0) for k in range(n)]


@formation('double_column', 'two lanes side by side, filled row by row',
           longitudinal_spacing=LONG, lateral_spacing=LAT)
def _double(p, n):
    return _lanes(n, 2, p['longitudinal_spacing'], p['lateral_spacing'])


@formation('triple_column', 'three lanes, filled row by row centre first (7 = 3-3-1)',
           aliases=('three_abreast',), existing_id=4, longitudinal_spacing=LONG, lateral_spacing=LAT)
def _triple(p, n):
    return _lanes(n, 3, p['longitudinal_spacing'], p['lateral_spacing'])


@formation('row', 'horizontal row: everybody abreast of the leader (leader in the centre)', spacing=SP)
def _row(p, n):
    order = sorted(range(n), key=lambda j: (abs(j - (n - 1) / 2), j))
    return [Slot(0.0, ((n - 1) / 2 - j) * p['spacing']) for j in order]


@formation('rectangle', 'hollow rectangle (outline of rows x columns; unused positions at the rear)',
           rows=Param(3, 2, 7, '', 'rows', integer=True), columns=Param(3, 2, 7, '', 'columns', integer=True),
           longitudinal_spacing=LONG, lateral_spacing=LAT)
def _rectangle(p, n):
    return _grid_cells(int(p['rows']), int(p['columns']), p['longitudinal_spacing'], p['lateral_spacing'], n,
                       p.get('empty_cells'), hollow=True)


@formation('grid', 'filled grid rows x columns; unused positions at the rear or as given by empty_cells',
           existing_id=1,
           rows=ROWS, columns=COLS, longitudinal_spacing=LONG, lateral_spacing=LAT)
def _grid(p, n):
    return _grid_cells(int(p['rows']), int(p['columns']), p['longitudinal_spacing'], p['lateral_spacing'], n,
                       p.get('empty_cells'))


@formation('square', 'filled square grid size x size (3 x 3 = 9 positions, 2 rear positions empty by default)',
           size=Param(3, 2, 4, '', 'robots per side', integer=True), spacing=SP)
def _square(p, n):
    k = int(p['size'])
    return _grid_cells(k, k, p['spacing'], p['spacing'], n, p.get('empty_cells'))


def _arms(n, sp, angle_deg, forward=False):
    a = math.radians(angle_deg)
    sign = 1.0 if forward else -1.0
    out = [Slot(0.0, 0.0)]
    k = 1
    while len(out) < n:
        for side in (1.0, -1.0):
            if len(out) < n:
                out.append(Slot(sign * k * sp * math.cos(a), side * k * sp * math.sin(a)))
        k += 1
    return out


@formation('v', 'V: leader at the apex, two arms trailing back', spacing=SP, angle_deg=ANGLE)
def _v(p, n):
    return _arms(n, p['spacing'], p['angle_deg'])


@formation('inverted_v', 'inverted V: apex at the rear, arms reaching forward (leader at the apex by default)',
           spacing=SP, angle_deg=ANGLE)
def _inv_v(p, n):
    return _arms(n, p['spacing'], p['angle_deg'], forward=True)


@formation('diamond', 'diamond chain 1-2-1-2-1 (two rhombi sharing the middle robot)',
           longitudinal_spacing=LONG, lateral_spacing=LAT)
def _diamond(p, n):
    pattern = [1, 2, 1, 2, 1, 2, 1]
    counts, left = [], n
    for k in pattern:
        if left <= 0:
            break
        counts.append(min(k, left))
        left -= counts[-1]
    return _rows(counts, p['longitudinal_spacing'], p['lateral_spacing'])


@formation('wedge', 'filled wedge: rows of 1, 2, 3 widening backwards, the rest behind the centre',
           longitudinal_spacing=LONG, lateral_spacing=LAT)
def _wedge(p, n):
    counts, left, k = [], n, 1
    while left > 0:
        counts.append(min(k, left) if k <= 3 else 1)
        left -= counts[-1]
        k += 1
    return _rows(counts, p['longitudinal_spacing'], p['lateral_spacing'])


@formation('circle', 'circle; leader on the ring at the front, optionally one robot in the centre', existing_id=2,
           radius=Param(1.2, 0.5, 4.0, 'm', 'ring radius'),
           center_robot=Param(0, 0, 1, '', '1 = one robot in the centre', integer=True))
def _circle(p, n):
    r, centre = p['radius'], bool(p['center_robot'])
    ring = n - (1 if centre else 0)
    out = [Slot(-r * (1 - math.cos(2 * math.pi * k / ring)), r * math.sin(2 * math.pi * k / ring))
           for k in range(ring)]
    if centre:
        out.append(Slot(-r, 0.0))
    return out


@formation('semicircle', 'half circle open to the rear; leader at the front of the arc',
           radius=Param(1.6, 0.5, 4.0, 'm', 'arc radius'))
def _semicircle(p, n):
    r = p['radius']
    angles = sorted((math.pi * (k / (n - 1) - 0.5) for k in range(n)), key=lambda t: (abs(t), -t))
    return [Slot(-r + r * math.cos(t), r * math.sin(t)) for t in angles]


@formation('staggered', 'staggered column: alternating left / right of the axis',
           longitudinal_spacing=Param(0.60, 0.40, 3.0, 'm', 'distance between consecutive robots along x'),
           lateral_spacing=Param(0.60, 0.30, 3.0, 'm', 'distance between the two staggered lanes'))
def _staggered(p, n):
    return [Slot(-k * p['longitudinal_spacing'], (0.5 if k % 2 == 0 else -0.5) * p['lateral_spacing'])
            for k in range(n)]


def _echelon(p, n, side):
    return [Slot(-k * p['longitudinal_spacing'], side * k * p['lateral_spacing']) for k in range(n)]


ECH_LONG = Param(0.60, 0.30, 3.0, 'm', 'step back per robot')
ECH_LAT = Param(0.60, 0.30, 3.0, 'm', 'step sideways per robot')


@formation('echelon_left', 'echelon left: each robot behind and to the left of the previous one',
           longitudinal_spacing=ECH_LONG, lateral_spacing=ECH_LAT)
def _ech_l(p, n):
    return _echelon(p, n, 1.0)


@formation('echelon_right', 'echelon right: each robot behind and to the right of the previous one',
           longitudinal_spacing=ECH_LONG, lateral_spacing=ECH_LAT)
def _ech_r(p, n):
    return _echelon(p, n, -1.0)


@formation('arrow', 'arrow: V head (apex + 2 per arm) with a shaft behind the apex', spacing=SP, angle_deg=ANGLE)
def _arrow(p, n):
    head = _arms(min(n, 5), p['spacing'], p['angle_deg'])
    a = math.radians(p['angle_deg'])
    rear = (len(head) - 1 + 1) // 2 * p['spacing'] * math.cos(a)    # x depth of the head's last arm row
    shaft = [Slot(-(rear + k * p['spacing']), 0.0) for k in range(n - len(head))]
    return head + shaft


@formation('cross', 'cross: centre robot with four arms (lengths front / rear / left / right)', spacing=SP,
           arm_front=Param(1, 0, 6, '', 'robots in the front arm', integer=True),
           arm_rear=Param(3, 0, 6, '', 'robots in the rear arm', integer=True),
           arm_left=Param(1, 0, 6, '', 'robots in the left arm', integer=True),
           arm_right=Param(1, 0, 6, '', 'robots in the right arm', integer=True))
def _cross(p, n):
    arms = [int(p['arm_front']), int(p['arm_rear']), int(p['arm_left']), int(p['arm_right'])]
    if 1 + sum(arms) != n:
        raise FormationError(f'cross arms {arms} + centre hold {1 + sum(arms)} robots, not {n}')
    sp = p['spacing']
    out = [Slot(k * sp, 0.0) for k in range(arms[0], 0, -1)]          # front arm, front-most first
    out.append(Slot(0.0, 0.0))                                         # centre
    out += [Slot(-k * sp, 0.0) for k in range(1, arms[1] + 1)]
    out += [Slot(0.0, k * sp) for k in range(1, arms[2] + 1)]
    out += [Slot(0.0, -k * sp) for k in range(1, arms[3] + 1)]
    return out


def _team_sizes(p, n, k):
    sizes = [int(v) for v in (p.get('team_sizes') or [])]
    if not sizes:
        base = [n // k + (1 if j < n % k else 0) for j in range(k)]
        sizes = base
    if len(sizes) != k or any(s < 1 for s in sizes) or sum(sizes) != n:
        raise FormationError(f'team_sizes {sizes}: need {k} teams of at least 1 robot summing to {n}')
    return sizes


@formation('two_teams', 'two teams, front and back: team A column, gap, team B column', existing_id=3,
           aliases=('two_teams_front_back',), spacing=SP, team_distance=TEAM_GAP)
def _teams_fb(p, n):
    a, b = _team_sizes(p, n, 2)
    sp = p['spacing']
    out = [Slot(-k * sp, 0.0, 0.0, 'A') for k in range(a)]
    start = (a - 1) * sp + p['team_distance']
    return out + [Slot(-(start + k * sp), 0.0, 0.0, 'B') for k in range(b)]


@formation('two_teams_side', 'two teams side by side: team A column on the left, team B column on the right',
           spacing=SP, team_distance=TEAM_GAP)
def _teams_side(p, n):
    a, b = _team_sizes(p, n, 2)
    sp = p['spacing']
    return ([Slot(-k * sp, 0.0, 0.0, 'A') for k in range(a)] +
            [Slot(-k * sp, -p['team_distance'], 0.0, 'B') for k in range(b)])


@formation('three_teams', 'three teams side by side: A in the centre (leader), B left, C right',
           spacing=SP, team_distance=TEAM_GAP)
def _teams3(p, n):
    a, b, c = _team_sizes(p, n, 3)
    sp, g = p['spacing'], p['team_distance']
    return ([Slot(-k * sp, 0.0, 0.0, 'A') for k in range(a)] + [Slot(-k * sp, g, 0.0, 'B') for k in range(b)] +
            [Slot(-k * sp, -g, 0.0, 'C') for k in range(c)])


@formation('custom', 'custom positions: robot slots given as (x, y[, yaw]) in the formation frame')
def _custom(p, n):
    pts = p.get('positions') or []
    if len(pts) != n:
        raise FormationError(f'custom formation needs {n} positions, got {len(pts)}')
    teams = p.get('teams') or [''] * n
    if len(teams) != n:
        raise FormationError(f'custom formation: {len(teams)} team labels for {n} positions')
    out = []
    for k, q in enumerate(pts):
        if len(q) not in (2, 3):
            raise FormationError(f'position {k}: expected (x, y) or (x, y, yaw), got {q}')
        vals = [float(v) for v in q]
        if not all(math.isfinite(v) for v in vals):
            raise FormationError(f'position {k}: not finite: {q}')
        out.append(Slot(vals[0], vals[1], vals[2] if len(vals) == 3 else 0.0, str(teams[k])))
    return out


# ------------------------------------------------------------------------------------------------ lookup
def resolve(name):
    """Formation type by name, alias or existing number (0-4)."""
    key = str(name).strip().lower().replace('-', '_')
    if key in CATALOG:
        return CATALOG[key]
    for t in CATALOG.values():
        if key in t.aliases or (key.isdigit() and int(key) == t.existing_id):
            return t
    raise FormationError(f'unknown formation {name!r}; known: {", ".join(sorted(CATALOG))}')


def _check_value(name, spec, v):
    if isinstance(v, bool):
        v = int(v)
    if not isinstance(v, (int, float)) or not math.isfinite(v):
        raise FormationError(f'{name} = {v!r} is not a finite number')
    if spec.integer and abs(v - round(v)) > 1e-9:
        raise FormationError(f'{name} = {v} must be a whole number')
    if not spec.lo - 1e-9 <= v <= spec.hi + 1e-9:
        raise FormationError(f'{name} = {v} {spec.unit} outside [{spec.lo}, {spec.hi}]')
    return int(round(v)) if spec.integer else float(v)


@dataclass
class Shape:
    type: str
    slots: list                  # index 0 = the leader's slot (origin)
    params: dict
    drivable: bool = False
    drive_reason: str = ''
    problems: list = field(default_factory=list)      # [(slot indices, text)]

    @property
    def level(self):
        if self.problems:
            return GEOMETRY_INVALID
        return DRIVABLE if self.drivable else GEOMETRY_VALID

    @property
    def width(self):
        return max(q.y for q in self.slots) - min(q.y for q in self.slots)

    @property
    def depth(self):
        return max(q.x for q in self.slots) - min(q.x for q in self.slots)

    @property
    def min_centre_distance(self):
        return min(math.dist((a.x, a.y), (b.x, b.y)) for i, a in enumerate(self.slots) for b in self.slots[:i])

    def to_dict(self):
        return {'type': self.type, 'level': self.level, 'params': self.params, 'drivable': self.drivable,
                'drive_reason': self.drive_reason, 'width_m': round(self.width, 3), 'depth_m': round(self.depth, 3),
                'min_centre_distance_m': round(self.min_centre_distance, 3),
                'slots': [[round(q.x, 4), round(q.y, 4), round(q.yaw, 4), q.team] for q in self.slots],
                'problems': [[list(ix), txt] for ix, txt in self.problems]}


def build(name, params=None, robot_count=None):
    """Generate and validate a formation. Raises FormationError for invalid PARAMETERS; geometric problems
    (overlap, clearance, extent) are returned in ``Shape.problems`` with the affected slots."""
    t = resolve(name)
    params = dict(params or {})
    lists = {k: params.pop(k) for k in ('empty_cells', 'team_sizes', 'positions', 'teams') if k in params}
    allowed = dict(COMMON, **t.params)
    if 'spacing' in params and 'spacing' not in t.params and {'longitudinal_spacing', 'lateral_spacing'} <= set(t.params):
        # shorthand: one spacing for rows and lanes (e.g. "diamond --spacing 0.9"), unless given separately
        sp = params.pop('spacing')
        params.setdefault('longitudinal_spacing', sp)
        params.setdefault('lateral_spacing', sp)
    unknown = sorted(set(params) - set(allowed))
    if unknown:
        raise FormationError(f'{t.name} does not use: {", ".join(unknown)}; it uses: {", ".join(sorted(allowed))}')
    p = {k: _check_value(k, spec, params.get(k, spec.default)) for k, spec in allowed.items()}
    if robot_count is not None:
        p['robot_count'] = _check_value('robot_count', COMMON['robot_count'], robot_count)
    n = p['robot_count']
    if 'empty_cells' in lists and t.name not in ('grid', 'rectangle', 'square'):
        raise FormationError(f'{t.name} does not use empty_cells')
    if 'team_sizes' in lists and t.name not in ('two_teams', 'two_teams_side', 'three_teams'):
        raise FormationError(f'{t.name} does not use team_sizes')
    if ('positions' in lists or 'teams' in lists) and t.name != 'custom':
        raise FormationError(f'{t.name} does not use positions / teams (use the custom formation)')
    gen = dict(p, **lists)
    if 'empty_cells' in lists:
        gen['empty_cells'] = [int(_check_value('empty_cells', Param(0, 0, 48, '', '', True), v))
                              for v in lists['empty_cells']]
    slots = t.build(gen, n)
    if len(slots) != n:
        raise FormationError(f'{t.name}: generated {len(slots)} slots for {n} robots')
    leader = p['leader_slot']
    if leader >= n:
        raise FormationError(f'leader_slot {leader} outside 0..{n - 1}')
    # leader slot first, origin at the leader, then scale and rotate
    slots = [slots[leader]] + slots[:leader] + slots[leader + 1:]
    ox, oy = slots[0].x, slots[0].y
    c, s = math.cos(math.radians(p['orientation_deg'])), math.sin(math.radians(p['orientation_deg']))
    out = []
    for q in slots:
        x, y = (q.x - ox) * p['scale'], (q.y - oy) * p['scale']
        out.append(Slot(c * x - s * y, s * x + c * y, _wrap(q.yaw + math.radians(p['orientation_deg'])), q.team))
    report = dict(p, **{k: v for k, v in gen.items() if k in lists})
    shape = Shape(t.name, out, report)
    shape.problems = geometry_problems(out, p['min_clearance'])
    shape.drivable, shape.drive_reason = _drivable(shape, leader, p)
    return shape


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def footprint(q, length=FOOTPRINT_LENGTH, width=FOOTPRINT_WIDTH):
    """Corners of the robot rectangle at slot q (counter-clockwise)."""
    c, s = math.cos(q.yaw), math.sin(q.yaw)
    hl, hw = length / 2, width / 2
    return [(q.x + c * dx - s * dy, q.y + s * dx + c * dy) for dx, dy in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


def _seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _inside(p, poly):
    sign = None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cr) < 1e-12:
            continue
        if sign is None:
            sign = cr > 0
        elif sign != (cr > 0):
            return False
    return True


def polygon_gap(pa, pb):
    """Smallest distance between two convex polygons; 0 if they touch or overlap."""
    if any(_inside(v, pb) for v in pa) or any(_inside(v, pa) for v in pb):
        return 0.0
    best = math.inf
    for P, Q in ((pa, pb), (pb, pa)):
        for v in P:
            for i in range(len(Q)):
                best = min(best, _seg_dist(v, Q[i], Q[(i + 1) % len(Q)]))
    # crossing edges without a vertex inside
    for i in range(len(pa)):
        for j in range(len(pb)):
            if _segments_cross(pa[i], pa[(i + 1) % len(pa)], pb[j], pb[(j + 1) % len(pb)]):
                return 0.0
    return best


def _segments_cross(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return (orient(a, b, c) * orient(a, b, d) < 0) and (orient(c, d, a) * orient(c, d, b) < 0)


def geometry_problems(slots, min_clearance=DEFAULT_MIN_CLEARANCE, footprint_gap=DEFAULT_FOOTPRINT_GAP):
    """[(slot indices, explanation)] for duplicates, footprint overlap, insufficient clearance, extent."""
    probs = []
    prints = [footprint(q) for q in slots]
    for i in range(len(slots)):
        for j in range(i):
            d = math.dist((slots[i].x, slots[i].y), (slots[j].x, slots[j].y))
            if d < 1e-3:
                probs.append(((j, i), f'slots {j} and {i} are at the same position'))
                continue
            gap = polygon_gap(prints[i], prints[j])
            if gap <= 0.0:
                probs.append(((j, i), f'slots {j} and {i}: robot footprints overlap (centres {d:.2f} m apart)'))
            elif gap < footprint_gap - 1e-9:
                probs.append(((j, i), f'slots {j} and {i}: footprints only {gap:.2f} m apart '
                                      f'(minimum gap {footprint_gap:.2f} m)'))
            elif d < min_clearance - 1e-9:
                probs.append(((j, i), f'slots {j} and {i}: centres {d:.2f} m apart (minimum {min_clearance:.2f} m)'))
    for k, q in enumerate(slots):
        if max(abs(q.x), abs(q.y)) > MAX_EXTENT:
            probs.append(((k,), f'slot {k} is {max(abs(q.x), abs(q.y)):.1f} m from the leader (limit {MAX_EXTENT})'))
    return probs


def _drivable(shape, leader_slot, p):
    """Moving formation the existing system can drive (followers on the leader's path): single lane, leader
    front-most, no rotation, all robots facing forward, column limits."""
    q = shape.slots
    if any(abs(s.y) > 1e-6 for s in q):
        return False, 'side lanes: static assembly and holding only (simulation), never driven'
    if leader_slot != 0 or any(s.x > 1e-6 for s in q[1:]):
        return False, 'the leader is not the front-most robot'
    if abs(p['orientation_deg']) > 1e-9 or any(abs(s.yaw) > 1e-6 for s in q):
        return False, 'rotated formation'
    behind = sorted(-s.x for s in q)
    if any(b - a < DRIVE_MIN_SPACING - 1e-9 for a, b in zip(behind, behind[1:], strict=False)):
        return False, f'robots closer than {DRIVE_MIN_SPACING} m along the path'
    if behind[-1] > DRIVE_MAX_DEPTH + 1e-9:
        return False, f'rearmost robot {behind[-1]:.2f} m behind the leader (limit {DRIVE_MAX_DEPTH})'
    return True, 'single lane behind the leader'


# ------------------------------------------------------------------------------------------------ custom files
def load_custom(text):
    """Parse a custom formation file (JSON). Format:
       {"name": "...", "positions": [[x, y], [x, y, yaw], ...], "teams": ["A", ...],   (teams optional)
        "leader_slot": 0, "orientation_deg": 0, "min_clearance": 0.7}
    positions in metres in the formation frame (x forward, y left), yaw in radians; one per robot."""
    try:
        data = json.loads(text)
    except json.JSONDecodeError as ex:
        raise FormationError(f'custom formation file is not valid JSON: {ex}') from ex
    if not isinstance(data, dict) or 'positions' not in data:
        raise FormationError('custom formation file must be an object with a "positions" list')
    extra = sorted(set(data) - {'name', 'positions', 'teams', 'leader_slot', 'orientation_deg', 'min_clearance',
                                'scale'})
    if extra:
        raise FormationError(f'custom formation file: unknown keys {extra}')
    pts = data['positions']
    if not isinstance(pts, list) or not all(isinstance(q, list) for q in pts):
        raise FormationError('"positions" must be a list of [x, y] or [x, y, yaw] lists')
    params = {k: data[k] for k in ('leader_slot', 'orientation_deg', 'min_clearance', 'scale') if k in data}
    params['positions'] = pts
    if 'teams' in data:
        params['teams'] = data['teams']
    return params


CLI_OPTION = {'angle_deg': '--angle', 'orientation_deg': '--orientation', 'center_robot': '--center-robot (flag)',
              'robot_count': None}


def cli_option(key):
    """formation_cli option for a catalogue parameter (None = not settable from the CLI)."""
    return CLI_OPTION.get(key, '--' + key.replace('_', '-'))


def describe_catalog():
    lines = []
    for name in sorted(CATALOG):
        t = CATALOG[name]
        extra = f' (aliases: {", ".join(t.aliases)})' if t.aliases else ''
        num = f' [SetFormation {t.existing_id}]' if t.existing_id >= 0 else ''
        lines.append(f'{name}{extra}{num}: {t.description}')
        for k, spec in t.params.items():
            lines.append(f'    {cli_option(k)}  default {spec.default:g} {spec.unit}  '
                         f'range [{spec.lo:g}, {spec.hi:g}]  {spec.help}')
        if t.name in ('two_teams', 'two_teams_side', 'three_teams'):
            lines.append('    --team-a N --team-b N' + (' --team-c N' if t.name == 'three_teams' else '') +
                         '  team sizes (sum 7; default: as equal as possible)')
        if t.name in ('grid', 'rectangle', 'square'):
            lines.append('    --empty-cells I,J  positions left empty (row-major index; default: the rearmost)')
        if t.name == 'custom':
            lines.append('    formation_cli custom --file F.json  (format: docs/formations/FORMATION_GENERATION.md)')
    lines.append('all formations also take: ' + ', '.join(cli_option(k) for k in COMMON if cli_option(k)) +
                 '   (leader slot / orientation other than 0 make a formation static)')
    return '\n'.join(lines)
