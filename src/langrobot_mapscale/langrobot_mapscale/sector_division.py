"""Formation-anchored sector division (strategy:=sector_division): geometry and division, pure Python (no ROS).

Specification: docs/features/sector-division.md. Unit tests: test/test_sector_division.py.

Formation frame (bands.Frame): u along the leader's start heading, v to the left (> 0). Groups rear to front
(bands.make_groups): pairs from the rear, a single leftover follower (the front-most) is a group of its own, then the
leader. Each group gets one BAND along u. A pair splits its band at the LATERAL SPLIT v_split, the middle between the
farthest left wall and the farthest right wall any robot has reported; the higher-numbered robot takes the right
side (v < v_split). A single robot takes both sides. The leader takes the left side of the front band; the right side
of the front band is FREE (no owner) until the first finished robot is dispatched to it.

Bands: the stretch [u_rear, u_front] is cut into k equal bands (k = number of groups). The rear-most band is open to
the rear and the front band open to the front, so every point of the plane is in exactly one region. If the rear end
is unknown (no rear report before the timeout), the back band is the open stretch behind `u_known_rear` (the rear-most
robot's start u) and the other k - 1 bands split [u_known_rear, u_front] equally.

Dispatch: a robot whose region is done goes to the not-done region with the most unknown area (largest_uncovered);
it cannot decline. Several helpers may be sent to the same region (no waiting).
"""
import math
import re

import bands
import direction as dirn
import sectors

DEFAULT_DIRECTION = 'vertical'
FREE = 'free'                          # owner of the free (right) side of the leader band until a robot takes it
SIDES = ('left', 'right', 'both')
LIDAR_MAX_RANGE_M = 12.0               # ackermann_description/urdf/sensors.xacro <range><max>12.0</max>
DEFAULT_LATERAL_REPORT_MAX_M = LIDAR_MAX_RANGE_M - 0.5   # PROVISIONAL: a reading at (about) the LiDAR's max range
#                                        is "no wall seen", not a wall; 0.5 m below max range drops those returns


def lateral_split(reports: list, max_m: float = DEFAULT_LATERAL_REPORT_MAX_M):
    """Middle of the hall's width in v from lateral reports [(v_robot, left_m, right_m)], left_m / right_m = free
    distance to the left / right (None = no reading). Readings >= max_m are dropped (no wall seen). Returns
    (v_split, v_left_wall, v_right_wall); if either side has no valid reading, v_split is None and the caller keeps
    its previous split (Division starts at 0.0 = the column line)."""
    lefts = [v + left for v, left, _ in reports if left is not None and left < max_m]
    rights = [v - right for v, _, right in reports if right is not None and right < max_m]
    v_left = max(lefts) if lefts else None
    v_right = min(rights) if rights else None
    if v_left is None or v_right is None:
        return None, v_left, v_right
    return 0.5 * (v_left + v_right), v_left, v_right


def band_edges(u_rear, u_front: float, k: int, u_known_rear: float = None) -> list:
    """k + 1 cut positions [e0, e1, ..., ek]; band i = [e_i, e_{i+1}), e0 = None (open to the rear) and ek = None
    (open to the front). With u_rear known the k bands are equal, each (u_front - u_rear) / k, and the inner cuts
    are u_rear + i * L / k. With u_rear None (timeout): e1 = u_known_rear and bands 2..k split
    [u_known_rear, u_front]."""
    if k < 1:
        raise ValueError('at least one band')
    if k == 1:
        return [None, None]
    if u_rear is not None:
        if u_front <= u_rear:
            raise ValueError(f'u_front {u_front} must be ahead of u_rear {u_rear}')
        step = (u_front - u_rear) / k
        return [None] + [u_rear + i * step for i in range(1, k)] + [None]
    if u_known_rear is None or u_front <= u_known_rear:
        raise ValueError('timeout fallback needs u_known_rear behind u_front')
    step = (u_front - u_known_rear) / (k - 1)
    return [None, u_known_rear] + [u_known_rear + i * step for i in range(1, k - 1)] + [None]


def band_widths(u_rear: float, u_front: float, edges: list) -> list:
    """Widths of the bands inside [u_rear, u_front] (the open ends clipped there); for the equal-band check."""
    lo = [u_rear] + edges[1:-1]
    hi = edges[1:-1] + [u_front]
    return [b - a for a, b in zip(lo, hi, strict=True)]


def in_region(u: float, v: float, r: dict) -> bool:
    """Region r = {u_min (None = -inf), u_max (None = +inf, exclusive), side, v_split}: left = v >= v_split."""
    if r['u_min'] is not None and u < r['u_min']:
        return False
    if r['u_max'] is not None and u >= r['u_max']:
        return False
    return r['side'] == 'both' or (r['side'] == 'left') == (v >= r['v_split'])


def in_region_mask(u, v, r: dict, margin: float = 0.0):
    """in_region for numpy arrays u, v, shrunk by margin [m] on every closed border (u_min, u_max, the split line;
    an open end stays open)."""
    import numpy as np                                     # local, as unknown_by_region_id: import stays numpy-free
    u, v = np.asarray(u, float), np.asarray(v, float)
    ok = np.ones(np.broadcast(u, v).shape, bool)
    if r['u_min'] is not None:
        ok &= u >= r['u_min'] + margin
    if r['u_max'] is not None:
        ok &= u < r['u_max'] - margin
    if r['side'] == 'left':
        ok &= v >= r['v_split'] + margin
    elif r['side'] == 'right':
        ok &= v < r['v_split'] - margin
    return ok


def inner_margin_distance(u: float, v: float, r: dict) -> float:
    """How far (u, v) is from the region's inner margin: the split line for a left/right region, the band's centre
    line between its two cuts (the column side, v = v_split) for a both-sides region. Smaller = swept first."""
    return abs(v - r['v_split'])


class Division:
    """The regions for n robots. names: robot names in index order (names[i] has id i); leader: index of the leader.
    start_poses [(x, y, yaw)] in the common frame. pair_right: 'higher' (owner's rule) or 'lower'."""

    def __init__(self, start_poses: list, leader: int, names: list, pair_right: str = 'higher'):
        if len(start_poses) != len(names):
            raise ValueError('one start pose per robot name')
        self.names, self.index = list(names), {n: i for i, n in enumerate(names)}
        self.leader = names[leader]
        lp = start_poses[leader]
        self.frame = bands.Frame(lp[0], lp[1], lp[2])
        self.u_start = {n: self.frame.uv(p[0], p[1])[0] for n, p in zip(names, start_poses, strict=True)}
        self.v_start = {n: self.frame.uv(p[0], p[1])[1] for n, p in zip(names, start_poses, strict=True)}
        followers = sorted((n for n in names if n != self.leader), key=lambda n: (self.u_start[n], self.index[n]))
        self.groups = bands.make_groups(followers) + [[self.leader]]       # rear to front, leader last
        self.pair_right = pair_right
        self.u_known_rear = min(self.u_start.values())
        self.regions, self.edges, self.v_split = {}, [], 0.0
        self.u_rear = self.u_front = None
        self.direction, self.region_frame = dirn.VERTICAL, self.frame      # region_frame: the frame the regions are in

    def divide(self, u_rear, u_front: float, v_split: float = None) -> dict:
        """(Re)compute every region. u_rear None = rear end unknown (timeout fallback). v_split None keeps the last
        split (0.0 = the column line before any lateral report). Returns {region_name: region}."""
        if v_split is not None:
            self.v_split = float(v_split)
        self.u_rear, self.u_front = u_rear, float(u_front)
        self.direction, self.region_frame = dirn.VERTICAL, self.frame
        k = len(self.groups)
        self.edges = band_edges(u_rear, self.u_front, k, self.u_known_rear)
        old_free_owner = {n: r['owner'] for n, r in self.regions.items() if r.get('free_side')}
        self.regions = {}
        for b, group in enumerate(self.groups):
            base = f'band {b + 1}'
            u_min, u_max = self.edges[b], self.edges[b + 1]
            if group == [self.leader] and len(self.names) > 1:     # leader sweeps left, right side is free
                pairs = {self.leader: 'left', FREE: 'right'}
            else:
                pairs = bands.sides(group, self.index, self.pair_right)
            for owner, side in pairs.items():
                name = base if side == 'both' else f'{base}, {side}'
                self.regions[name] = {'name': name, 'band': b + 1, 'u_min': u_min, 'u_max': u_max, 'side': side,
                                      'v_split': self.v_split, 'owner': owner, 'free_side': owner == FREE}
        for name, owner in old_free_owner.items():          # a helper already sent to the free side keeps it
            if name in self.regions and owner != FREE:
                self.regions[name]['owner'] = owner
        return self.regions

    def divide_horizontal(self, u_rear: float, u_front: float, v_right: float, v_left: float, poses: dict) -> dict:
        """Lanes along the heading (direction.py): the hall's width [v_right, v_left] in len(groups) equal lanes, each cut into a
        rear and a front half at the middle of its length. The same number of regions as divide(): a lane for every group, not
        split where the group is a single follower. Robots do not keep places by group here: every robot gets the region
        that makes the ways short (direction.assign) from poses {robot: (x, y, ...)}; the region left over is FREE."""
        if u_rear is None or v_left <= v_right:
            raise ValueError('a horizontal division needs both ends and both side walls')
        self.u_rear, self.u_front = float(u_rear), float(u_front)
        self.direction, self.region_frame = dirn.HORIZONTAL, dirn.turned_frame(self.frame)
        k = len(self.groups)
        self.edges, self.v_split = band_edges(v_right, v_left, k), -0.5 * (self.u_rear + self.u_front)
        cells = []
        for b, group in enumerate(self.groups):
            single = len(group) == 1 and not (group == [self.leader] and len(self.names) > 1)
            for side in (('both',) if single else ('left', 'right')):
                name = f'lane {b + 1}' + {'both': '', 'left': ', rear', 'right': ', front'}[side]
                cells.append({'name': name, 'band': b + 1, 'u_min': self.edges[b], 'u_max': self.edges[b + 1], 'side': side,
                              'v_split': self.v_split, 'owner': FREE, 'free_side': False})
        box = dirn.turned_box({'u_rear': self.u_rear, 'u_front': self.u_front, 'v_left': v_left, 'v_right': v_right})
        at = {n: self.region_frame.uv(*poses[n][:2]) if n in poses else self.region_frame.uv(*self.frame.xy(self.u_start[n], self.v_start[n]))
              for n in self.names}
        boxes = [dirn.region_box(r, box) for r in cells]
        centre = [((b[0] + b[1]) / 2, (b[2] + b[3]) / 2) for b in boxes]
        picks = dirn.assign([[math.dist(at[n], c) for c in centre] for n in self.names])
        for n, j in zip(self.names, picks, strict=True):
            cells[j]['owner'] = n
        for r in cells:
            r['free_side'] = r['owner'] == FREE
        self.regions = {r['name']: r for r in cells}
        return self.regions

    # ------------------------------------------------------------ queries
    def region_of_point(self, x: float, y: float) -> str:
        """Name of the one region containing (x, y)."""
        u, v = self.region_frame.uv(x, y)
        hits = [n for n, r in self.regions.items() if in_region(u, v, r)]
        if len(hits) != 1:
            raise RuntimeError(f'point ({x:.2f}, {y:.2f}) is in {len(hits)} regions: {hits}')
        return hits[0]

    def regions_of_robot(self, robot: str) -> list:
        return [n for n, r in self.regions.items() if r['owner'] == robot]

    def label(self, name: str) -> str:
        """RViz label, e.g. 'Robot 5 - band 2, right'."""
        r = self.regions[name]
        who = 'free' if r['owner'] == FREE else f"Robot {self.index[r['owner']] + 1}"
        return f'{who} - {name}'

    def select_frontier(self, robot: str, frontiers: list, done: set = frozenset()):
        """The frontier a robot takes next: among frontier centroids [(x, y)] inside its own not-done region(s), the
        one nearest the region's inner margin (ties: nearest the robot is the caller's business; here the lower
        list index). None if its region has none. Never a frontier in another robot's region."""
        best, key = None, None
        for name in self.regions_of_robot(robot):
            if name in done:
                continue
            r = self.regions[name]
            for i, (x, y) in enumerate(frontiers):
                u, v = self.region_frame.uv(x, y)
                if in_region(u, v, r):
                    k = (inner_margin_distance(u, v, r), i)
                    if key is None or k < key:
                        best, key = i, k
        return best

    def dispatch(self, robot: str, unknown_m2: dict, done: set) -> str:
        """A robot whose region is done: give it the not-done region with the most unknown area (unknown_m2:
        region name -> m2 of unknown cells in the merged map); ties by region order (rear first). It becomes an
        owner of that region at once (it cannot decline). Returns the region name, or None when every region is
        done (the mission ends)."""
        open_ = [n for n in self.regions if n not in done]
        if not open_:
            return None
        order = list(self.regions)
        name = max(open_, key=lambda n: (unknown_m2.get(n, 0.0), -order.index(n)))
        r = self.regions[name]
        if r['owner'] == FREE:
            r['owner'] = robot
        else:
            r.setdefault('helpers', [])
            if robot not in r['helpers'] and robot != r['owner']:
                r['helpers'].append(robot)
        return name

    def robots_of_region(self, name: str) -> list:
        r = self.regions[name]
        return ([] if r['owner'] == FREE else [r['owner']]) + list(r.get('helpers', []))

    def to_json(self) -> dict:
        return {'frame': self.region_frame.to_json(), 'start_frame': self.frame.to_json(), 'direction': self.direction,
                'u_rear': self.u_rear, 'u_front': self.u_front,
                'v_split': round(self.v_split, 3), 'edges': [None if e is None else round(e, 3) for e in self.edges],
                'groups': [list(g) for g in self.groups],
                'regions': {n: {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}
                            for n, r in self.regions.items()}}


def unknown_area_by_region(div: Division, cells: list, cell_area_m2: float) -> dict:
    """Unknown area per region from unknown cell centres [(x, y)] (merged map)."""
    out = {n: 0.0 for n in div.regions}
    for x, y in cells:
        out[div.region_of_point(x, y)] += cell_area_m2
    return out


def redivision_due(n_done: int, max_redivisions: int) -> bool:
    """One re-division by default (max_redivisions = 1); more only if the parameter allows."""
    return n_done < max_redivisions


def provisional_ends(u_leader: float, ahead_free_m, u_rear_robot: float, behind_free_m,
                     sensor_range_m: float = LIDAR_MAX_RANGE_M):
    """Provisional ends at t = 0 from the first scans: u_front = leader u + free distance ahead of it, u_rear = the
    rear-most robot's u - free distance behind it (None if that scan gave nothing usable)."""
    # nothing seen ahead = no wall within the LiDAR's range: the free stretch is at least that long (it was 0 m
    # before 2026-12-20; the depot run then squeezed all bands behind the leader)
    u_front = u_leader + (sensor_range_m if ahead_free_m is None else ahead_free_m)
    u_rear = None if behind_free_m is None else u_rear_robot - behind_free_m
    return u_rear, u_front


def measured_ends(u_leader_now: float, d_front: float, rear_reports: dict, u_start: dict):
    """Re-division ends: u_front = the leader's u + d_front; u_rear = for each rear reporter, its START u - d_back,
    the farther (smaller) of the two if both reported; None if none did."""
    u_front = u_leader_now + d_front
    rears = [u_start[r] - d for r, d in rear_reports.items() if d is not None]
    return (min(rears) if rears else None), u_front


# ============================================================ runtime logic (phase 4), still pure
DEFAULT_REAR_REPORT_TIMEOUT_S = 90.0   # PROVISIONAL [sim s]: measure.DEFAULT_RUN_TIMEOUT_S 60 + 30 s for the rear
#                                        robots' start-up drive and first plan; after it the back band stays open
DEFAULT_MAX_REDIVISIONS = 1            # spec: one re-division by default
DEFAULT_REDIVIDE_MIN_CHANGE_M = 1.0    # PROVISIONAL [m]: a later re-division (max_redivisions > 1) only if an end
#                                        or the split moved at least this much (= measure.DEFAULT_MIN_STEP_M)
DEFAULT_INNER_MARGIN_STEP_M = 2.0      # PROVISIONAL [m]: sweep stripes from the inner margin outward; inside one
#                                        stripe the allocator's path cost decides
DEFAULT_FOLLOW_CLEAR_M = 3.0           # PROVISIONAL [m]: a follower leaves the column when the robot in front is this
#                                        far ahead (= bands.DEFAULT_TRAIN_GAP_M: route reservation 8 s x 0.25 m/s
#                                        + 0.9 m)
DEFAULT_DEPART_TIMEOUT_S = 150.0       # PROVISIONAL [sim s]: safety net only. Robots 2-5 follow the leader until the
#                                        leader divides with the front it has SEEN (owner's plan, 2026-12-20 evening:
#                                        "the leader and his followers go ahead, then the leader gives the
#                                        boundaries"); if no division came by then they join the frontier allocation
#                                        anyway (= measure.DEFAULT_RUN_TIMEOUT_S)
DEFAULT_MIN_HOP_M = 4.0                # PROVISIONAL [m]: a goal costs about 9 s beside the driving (settle 3 s, plan, reserve,
#                                        allocator tick) = 4 m at 0.45 m/s. The runs of 2026-12-21/22 had goals 1.3 m apart
#                                        (4.5 s of driving each); 0 = as before
FRONT_FARTHER_M = 3.0                  # PROVISIONAL [m]: a wall seen this much behind the 'seen' front corrects the division
#                                        once (n7_rel_r9 2026-12-22: front 7.4 m instead of 22 m, never corrected)
BEYOND_MIN_M = 1.5                     # PROVISIONAL [m]: frontier left in ONE closed region that starts the cooperative
#                                        second phase when every region is done (final_map accepts 1.0 m: less is
#                                        the gap at a crate that a closed region may keep)
BEYOND_EARLY_M = 4.0                   # PROVISIONAL [m]: the same while only the leader's band is still open (its last band
#                                        has no far end: in a building the others would stand idle until it is finished)
DEFAULT_STALL_TICKS = 30               # PROVISIONAL [allocator ticks, 1 per sim s]: a stalled region (no reachable
#                                        frontier, not DONE) takes no robot for this long, then opens again
#                                        (= 3 x sector_done_ticks 10; r3c 2026-12-20 robots idled 220 s)
DEFAULT_MAX_HELPERS = 2                # PROVISIONAL: robots that may help in one region besides its owner. The
#                                        first helper goes to a region with none (unchanged); a second only when
#                                        no region is free (rearfix run 2026-12-21: robots 5/7 idle 123-137 s,
#                                        robots 1/3 idle 244-261 s, "every open region has a helper"). 1 = old rule
DEFAULT_SHARE_MIN_M2 = 10.0            # PROVISIONAL [m2]: a second helper goes only where unknown area / (robots
#                                        working there + 1) is at least this; ~ the unknown left when a depot region
#                                        (~56 m2) counts as DONE (0.20 x 56 = 11 m2): less is not worth the drive
DEFAULT_GOAL_REGION_MARGIN_M = 0.5     # PROVISIONAL [m]: "goal inside the region" (owner 2026-12-21) keeps a robot's
#                                        goal this far inside its region's borders, and a visit goal too, so a robot
#                                        that reached it (Nav2 goal tolerance) is inside. Runs rearfix / frontfix /
#                                        helpers2: 57-69 % of the goals stood outside the robot's region
DEFAULT_VISIT_TRIES = 2                # PROVISIONAL: visit orders per region (a failed one black-lists its spot, the
#                                        next try picks another; then the region stalls as before)
DEFAULT_HELP_MODE = 'share'            # owner 2026-12-22 night: every finished robot may help in other regions (at most
#                                        max_helpers per region); one without a region cleans up what turned up in closed
#                                        regions (cleanup_regions). 'leader' = the rule of 2026-12-21 evening: a finished
#                                        robot STAYS in its region, only the one nearest the leader helps the leader's job
DEFAULT_DONE_AFTER_STALLS = 2          # PROVISIONAL: a visited region that stalls this many times (no reachable
#                                        frontier from inside, goals strictly inside) is DONE ('no_reachable_inside'),
#                                        so the mission can end; 0 = off
DEFAULT_DONE_RULE = 'frontiers'        # owner 2026-12-21 evening, "each robot makes sure it fully covered its region":
#                                        'frontiers' = a visited region is DONE ('fully_scanned') only when NO frontier
#                                        is left inside it (the allocator's frontiers, >= min_frontier_size; gaps in a
#                                        crate's outline are smaller). 'unknown_frac' = the rule before (unknown share
#                                        of the region's box < done_unknown_frac: crate insides count as unknown)
DEFAULT_DONE_STALLED_UNKNOWN_M2 = 0.0   # [m2] OFF by default (0 = the owner's DONE rule unchanged). Owner's option (b),
#                                        2026-12-21: a region with no reachable frontier for done_ticks ticks after
#                                        the start-up is also DONE when less than this unknown area [m2] is left in
#                                        its box, visited or not. helpers2 run 2026-12-21: robot 5 looped between
#                                        'band 2, left' / 'band 3, left' (stalled, 0.4-2.1 m2 unknown,
#                                        visited=False). A value for runs is the owner's call, not measured.
DEFAULT_DONE_UNKNOWN_FRAC = 0.20       # PROVISIONAL: a region can be DONE only when less than this share of its
#                                        measured box (ends x side walls) is unknown in the merged map; solid
#                                        obstacles stay unknown inside, so 0 is unreachable. To be checked in runs.


class RearReport:
    """A rear robot's backward start (owner 2026-12-20: robots 6/7 leave backward at t = 0). The explorer drives it
    (boot_direction -1: a closed-loop reverse creep on the live raw scan, through the safety chain); this records the
    measurement: when the robot leaves BOOT, d_back = distance driven back + the free distance its teammate-filtered
    scan still shows behind it. Nothing in sight behind: no distance ('not_seen', lower bound)."""

    def __init__(self, u_start: float):
        self.u_start, self.direction = u_start, -1
        self.seen_boot, self.done, self.why = False, False, None
        self.u_end = self.free_end = None

    def update(self, state, u_now, free_behind_m):
        """state: the robot's explorer state. Returns True when the report just ended."""
        if self.done or state is None:
            return False
        if state == 'BOOT':
            self.seen_boot = True
            return False
        if state in ('WAIT',):
            return False
        self.done, self.u_end, self.free_end = True, u_now, free_behind_m
        self.why = 'wall_seen' if free_behind_m is not None else 'not_seen'
        return True

    def timeout(self, u_now, free_behind_m):
        if not self.done:
            self.done, self.u_end, self.free_end, self.why = True, u_now, free_behind_m, 'timeout'

    def travelled(self):
        return 0.0 if self.u_end is None else max(0.0, self.u_start - self.u_end)

    def distance(self):
        if self.free_end is None or self.u_end is None:
            return None
        return self.travelled() + self.free_end

    def result(self) -> dict:
        d = self.distance()
        return {'direction': -1, 'why': self.why, 'distance_m': None if d is None else round(d, 3),
                'lower_bound': self.why in ('timeout', 'not_seen'), 'travelled_m': round(self.travelled(), 3),
                'steps': []}


class DivisionPlan:
    """The leader's side of strategy:=sector_division: the measurement runs, the provisional division, the
    re-division(s) and the lateral split. Fed by the node (division_leader.py); to_json() is /team/division.

    Runs: the leader runs forward, the back group (robots 6/7 for n = 7) backward, each a measure.MeasureRun.
    A run's next target is published as measure_targets[robot] = {seq, x, y, yaw}; the allocator sends it as a
    'measure' goal through the normal chain (explorer -> reservation -> guard -> safety)."""

    def __init__(self, start_poses: list, leader: int, names: list, pair_right: str = 'higher',
                 rear_report_timeout_s: float = DEFAULT_REAR_REPORT_TIMEOUT_S,
                 max_redivisions: int = DEFAULT_MAX_REDIVISIONS,
                 redivide_min_change_m: float = DEFAULT_REDIVIDE_MIN_CHANGE_M,
                 lateral_report_max_m: float = DEFAULT_LATERAL_REPORT_MAX_M, run_kw: dict = None,
                 follow_clear_m: float = DEFAULT_FOLLOW_CLEAR_M, depart_timeout_s: float = DEFAULT_DEPART_TIMEOUT_S,
                 sensor_range_m: float = LIDAR_MAX_RANGE_M, div_direction: str = DEFAULT_DIRECTION):
        import measure                                     # local: sector_division geometry stays numpy-free
        self.measure = measure
        self.sensor_range_m = float(sensor_range_m)         # 'nothing ahead' = free at least this far
        if rear_report_timeout_s <= 0 or max_redivisions < 0 or redivide_min_change_m < 0 or sensor_range_m <= 0:
            raise ValueError('sector_division parameters out of range')
        if div_direction not in dirn.DIRECTIONS:
            raise ValueError(f'div_direction must be one of {dirn.DIRECTIONS}, not {div_direction!r}')
        self.div_direction, self.decision = div_direction, None
        self.div = Division(start_poses, leader, names, pair_right)
        self.names, self.leader = self.div.names, self.div.leader
        self.rear_group = list(self.div.groups[0]) if len(self.div.groups) > 1 else []
        self.rear_report_timeout_s, self.max_redivisions = rear_report_timeout_s, max_redivisions
        self.redivide_min_change_m, self.lateral_max_m = redivide_min_change_m, lateral_report_max_m
        if follow_clear_m <= 0 or depart_timeout_s <= 0:
            raise ValueError('sector_division parameters out of range')
        kw = dict({'unseen_m': min(measure.logic.NO_RETURN_RANGE, measure.logic.FREE_RAY_MAP * self.sensor_range_m)},
                  **(run_kw or {}))
        # leader: forward run of Nav2 steps from t = 0 (it always leaves forward, so robots 2-5 can follow it);
        # rear group: a reverse creep at t = 0 driven by the explorer (RearReport), no Nav2 U-turn
        self.runs = {self.leader: measure.MeasureRun(+1, **kw)} if len(self.names) > 1 else {}
        self.runs.update({r: RearReport(self.div.u_start[r]) for r in self.rear_group})
        # followers (robots 2-5): leave the column in order, front to back, each as soon as the robot in front of
        # it is follow_clear_m ahead; departed = left the column (or timed out)
        order = sorted(self.names, key=lambda n: -self.div.u_start[n])
        self.followers = [n for n in order if n != self.leader and n not in self.rear_group]
        self.ahead_of = {n: order[k - 1] for k, n in enumerate(order) if k > 0}
        self.follow_clear_m, self.depart_timeout_s = follow_clear_m, depart_timeout_s
        self.departed = set()
        self.extent, self.v_left, self.v_right = {}, None, None
        self.front_is_wall = None       # last front_travel_m report: True a wall, False none seen, None no such report
        self.u_front_seen = None        # farthest wall ahead in any live report (u + travel ahead), see on_extent
        self.goal_of, self.active, self.targets, self.seq = {}, {}, {}, 0
        self.t0, self.redivisions, self.phase, self.events = None, 0, 'WAIT_START', []
        self.last_ends = None
        # where the front end of the last division came from: 'seen' (a real wall return < lateral_max_m in any
        # live report), 'run' (the leader's run ended with the wall in sight) or 'lidar_range' (nothing seen: the
        # leader's u + the LiDAR range, a LOWER BOUND). A 'lidar_range' front is corrected once by one extra
        # re-division when a wall is seen later (r3c 2026-12-20: "leader + 12 m" = 28.2 m in a 22 m hall)
        self.front_source, self.front_corrected = None, False

    # ------------------------------------------------------------ inputs
    def on_extent(self, d: dict):
        """A /team/free_extent report."""
        self.extent[d['robot']] = d
        w = d['wall_m']
        left = w['left'] if w['left'] is not None and w['left'] < self.lateral_max_m else None
        right = w['right'] if w['right'] is not None and w['right'] < self.lateral_max_m else None
        ahead = w.get('ahead')
        travel = (d.get('travel_m') or {}).get('ahead')
        # the FRONT wall is the leader's to measure (owner's plan): only its own report counts. Runs
        # n7_orders_goalrule / n7_orders_full (2026-12-21): another robot's report of a crate ahead made the division
        # at 40 s with the front at 6.4 m / 10.6 m (true 22.2 m); the baseline run divided at 65 s with 21.97 m
        if d['robot'] == self.leader and 'front_travel_m' in d:
            # measure.front_wall: only something as wide as a wall is the front (n7_wedge_w1 2026-12-22: a vehicle was not)
            self.front_is_wall = d['front_travel_m'] is not None and d['front_travel_m'] < self.lateral_max_m
            ahead = travel = d['front_travel_m'] if self.front_is_wall else None
        if (d['robot'] == self.leader and ahead is not None and ahead < self.lateral_max_m and travel is not None):
            u_wall = d['u'] + travel                   # same reference as the leader's measurement (travel free)
            self.u_front_seen = u_wall if self.u_front_seen is None else max(self.u_front_seen, u_wall)
        if left is not None:
            self.v_left = max(self.v_left, d['v'] + left) if self.v_left is not None else d['v'] + left
        if right is not None:
            self.v_right = min(self.v_right, d['v'] - right) if self.v_right is not None else d['v'] - right

    def v_split(self):
        if self.v_left is None or self.v_right is None:
            return None
        return 0.5 * (self.v_left + self.v_right)

    def on_goal(self, robot: str, ident: int, seq: int):
        """The allocator sent measure target seq to robot as goal ident."""
        if self.targets.get(robot, {}).get('seq') == seq:
            self.active[robot] = ident
            self.goal_of[ident] = robot

    def on_result(self, robot: str, ident: int, result: str, t: float):
        if self.goal_of.pop(ident, None) == robot and self.active.get(robot) == ident:
            del self.active[robot]
            tgt = self.targets.pop(robot, None) or {}
            if tgt.get('kind') == 'depart':
                self._event(t, 'depart_step_end', robot=robot, id=ident, result=result)
                self._depart_step_done(t, robot, result)
            else:
                self._event(t, 'measure_step_end', robot=robot, id=ident, result=result)
                run = self.runs.get(robot)
                if run is not None and hasattr(run, 'step_result'):
                    run.step_result(result)
                    if run.done:
                        self._run_end(t, robot)

    # ------------------------------------------------------------ the state machine
    def start(self, t: float):
        if self.phase != 'WAIT_START':
            return
        self.t0, self.phase = t, 'MEASURING'
        for r, run in self.runs.items():
            if r == self.leader:
                run.start(t, self.div.u_start[r])
        self._provisional(t)

    def _provisional(self, t):
        lead = self.extent.get(self.leader)
        rear = min(self.names, key=lambda n: self.div.u_start[n])
        ahead = lead['travel_m']['ahead'] if lead else None
        behind = self.extent.get(rear, {}).get('travel_m', {}).get('behind') if rear != self.leader else None
        u_rear, u_front = provisional_ends(self.div.u_start[self.leader], ahead, self.div.u_start[rear], behind,
                                           self.sensor_range_m)
        if u_rear is not None and u_rear >= u_front:
            u_rear = None
        self.div.divide(u_rear, u_front, self.v_split())
        self.last_ends = (u_rear, u_front, self.div.v_split)
        self._event(t, 'divide', kind='provisional', u_rear=u_rear, u_front=u_front, v_split=self.div.v_split)

    def tick(self, t: float, poses: dict, idle: set, states: dict = None) -> bool:
        """One leader tick. poses: robot -> (x, y, yaw); idle: robots whose explorer is IDLE; states: robot ->
        explorer state (for the rear robots' reverse creep; None: IDLE ones from idle). True if changed."""
        if self.phase == 'WAIT_START':
            return False
        states = states if states is not None else {r: 'IDLE' for r in idle}
        n_events, old = len(self.events), {r: v.get('seq') for r, v in self.targets.items()}
        for r in self.rear_group:
            rep = self.runs[r]
            if rep.done or r not in poses:
                continue
            u = self.div.frame.uv(*poses[r][:2])[0]
            behind = self.extent.get(r, {}).get('travel_m', {}).get('behind')
            if rep.update(states.get(r), u, behind):
                self._run_end(t, r)
                self._depart(t, r, 'reversed')
            elif t - self.t0 >= self.rear_report_timeout_s:
                rep.timeout(u, behind)
                self._run_end(t, r)
                self._depart(t, r, 'timeout')
        if self.leader not in self.departed and states.get(self.leader) not in (None, 'WAIT', 'BOOT'):
            self._depart(t, self.leader, 'forward')
        self._followers(t, poses, idle)
        for r, run in self.runs.items():
            if run.done or r in self.rear_group:
                continue
            if run.tick(t):
                self._run_end(t, r)
                continue
            if r in self.active or r in self.targets or r not in poses or r not in idle:
                continue
            ext = self.extent.get(r)
            if ext is None:
                continue
            key = 'ahead' if run.direction > 0 else 'behind'
            free = ext['travel_m'][key]
            free = math.inf if free is None else free
            u, _ = self.div.frame.uv(*poses[r][:2])
            target = run.step(t, u, free)
            if target is None:
                self._run_end(t, r)
                continue
            self.seq += 1
            x, y = self.div.frame.xy(target, 0.0)
            yaw = self.div.frame.h if run.direction > 0 else math.atan2(-self.div.frame.s, -self.div.frame.c)
            self.targets[r] = {'seq': self.seq, 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 4),
                               'u': round(target, 3)}
            self._event(t, 'measure_step', robot=r, u=round(u, 3), free_m=None if math.isinf(free) else round(free, 3),
                        target_u=round(target, 3), seq=self.seq)
        self._maybe_redivide(t, poses)
        return len(self.events) != n_events or {r: v.get('seq') for r, v in self.targets.items()} != old

    def _depart(self, t, r, how):
        if r not in self.departed:
            self.departed.add(r)
            self._event(t, 'departed', robot=r, how=how)

    def _followers(self, t, poses, idle):
        """Robots 2-5 follow the leader out of the column in order (owner 2026-12-20), as a train: a follower gets a
        'depart' goal on the centre line follow_clear_m behind the robot in front whenever that is at least the
        measurement min step ahead of it (so it moves as soon as the robot in front has cleared). They keep
        following the leader until the leader DIVIDES with the front end it has seen (_maybe_redivide departs them
        all, 'divided'); depart_timeout_s is only a safety net. Before that division there are no creep stops: the
        provisional bands (front = leader + LiDAR range) stopped robot5 after 0.43 m in run r3d (2026-12-20)."""
        if not self.followers or all(f in self.departed for f in self.followers):
            return
        if t - self.t0 >= self.depart_timeout_s:
            for f in self.followers:
                self._depart(t, f, 'timeout')
            return
        min_step = getattr(self.runs.get(self.leader), 'min_step_m', 1.0)
        stops = self.creep_stops()
        for f in self.followers:
            if f in self.departed or f in self.targets or f in self.active or f not in poses or f not in idle:
                continue
            u = self.div.frame.uv(*poses[f][:2])[0]
            stop = stops.get(f)
            if stop is not None and u >= stop - min_step:
                self._depart(t, f, 'region_reached')       # its creep (or a depart step) brought it there
                continue
            p = self.ahead_of[f]
            if p not in poses:
                continue
            u_p = self.div.frame.uv(*poses[p][:2])[0]
            target = u_p - self.follow_clear_m
            if stop is not None:
                target = min(target, stop)                 # never past its own stop
            if target - u < min_step:
                continue                                   # the robot in front has not cleared yet
            self.seq += 1
            x, y = self.div.frame.xy(target, 0.0)
            self.targets[f] = {'seq': self.seq, 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(self.div.frame.h, 4),
                               'u': round(target, 3), 'kind': 'depart'}
            self._event(t, 'depart_step', robot=f, u=round(u, 3), ahead=p, ahead_u=round(u_p, 3),
                        target_u=round(target, 3), seq=self.seq)

    def creep_stops(self) -> dict:
        """Where each of robots 2-5 stops leaving the column (r3c 2026-12-20: without a stop they crept 8 m as a
        block, past their bands): front to back, its region's centre, at least follow_clear_m behind the stop of
        the robot in front, not behind its region's rear edge, never behind its start. In the formation frame (u);
        published in /team/division as creep_stop_u (the explorer's forward creep ends there).
        None before the leader's first re-division: until then robots 2-5 follow the leader (r3d 2026-12-20: stops
        from the provisional bands ended robot5's creep after 0.43 m)."""
        out, prev = {}, None
        if self.div.u_front is None or self.redivisions == 0:
            return out
        if self.div.direction == dirn.HORIZONTAL:          # its lane may lie beside or behind it: the creep ends here
            return {f: round(self.div.u_start[f], 3) for f in self.followers}
        for f in self.followers:
            names_ = self.div.regions_of_robot(f)
            if not names_:
                continue
            r = self.div.regions[names_[0]]
            lo = r['u_min'] if r['u_min'] is not None else self.div.u_start[f]
            hi = r['u_max'] if r['u_max'] is not None else self.div.u_front
            stop = 0.5 * (lo + hi)
            if prev is not None:
                stop = min(stop, prev - self.follow_clear_m)
            stop = max(stop, lo, self.div.u_start[f])
            out[f] = round(stop, 3)
            prev = stop
        return out

    def _depart_step_done(self, t, robot, result):
        """A follower's depart step ended. Nothing is released here: robots 2-5 keep following the leader until it
        divides (before 2026-12-20 evening the whole train was released after the last follower's first step)."""
        return

    def box(self) -> dict:
        """The measured hall box in the formation frame: ends (an unknown rear end: the rear-most start minus the
        LiDAR range) and the farthest side walls reported (none: the split +- the LiDAR range)."""
        if self.div.u_front is None:
            return None                                    # before the first division
        b = self.start_box()
        return b if self.div.direction == dirn.VERTICAL else {k: round(v, 3) for k, v in dirn.turned_box(b).items()}

    def start_box(self) -> dict:
        """box() in the formation frame, whatever the direction of the division."""
        u_rear = self.div.u_rear if self.div.u_rear is not None else min(self.div.u_start.values()) - LIDAR_MAX_RANGE_M
        if self.div.direction == dirn.HORIZONTAL:
            v_right, v_left = self._sides()
            return {'u_rear': round(u_rear, 3), 'u_front': round(self.div.u_front, 3), 'v_left': round(v_left, 3),
                    'v_right': round(v_right, 3)}
        vs = self.div.v_split
        return {'u_rear': round(u_rear, 3), 'u_front': round(self.div.u_front, 3),
                'v_left': round(self.v_left if self.v_left is not None else vs + LIDAR_MAX_RANGE_M, 3),
                'v_right': round(self.v_right if self.v_right is not None else vs - LIDAR_MAX_RANGE_M, 3)}

    def startup(self) -> bool:
        """True until every robot has left the column (departed): no region can be DONE before."""
        return len(self.names) > 1 and len(self.departed) < len(self.names)

    def _run_end(self, t, r):
        self.targets.pop(r, None)
        self._event(t, 'measure_end', robot=r, **self.runs[r].result())

    def _front_now(self, u_lead):
        """(u_front, source) from what has been seen so far; see front_source."""
        if self.u_front_seen is not None and self.u_front_seen > u_lead:
            return self.u_front_seen, 'seen'
        lead = self.runs[self.leader]
        d = lead.distance() if lead.done and self.front_is_wall is not False else None
        if d is not None:
            return u_lead + d, 'run'
        return u_lead + self.sensor_range_m, 'lidar_range'    # nothing seen: a lower bound, corrected later

    def _maybe_redivide(self, t, poses):
        """The leader's division with the measured ends (owner's plan, step 4). It happens as soon as the front
        wall is SEEN (a real return closer than lateral_max_m in any live report) or the leader's run has ended,
        and the rearmost robot's rear report is in (or rear_report_timeout_s). The leader's run is then cancelled
        (it explores its own band) and robots 2-5 leave the train for their regions. A front that was only a lower bound
        ('lidar_range') is corrected once, by one extra re-division, when a wall is seen later."""
        lead = self.runs.get(self.leader)
        if lead is None:
            return
        u_lead = (self.div.frame.uv(*poses[self.leader][:2])[0] if self.leader in poses
                  else self.div.u_start[self.leader])
        # a wall counts as SEEN only AHEAD of the leader (rearfix run 2026-12-21: a return behind the leader made the
        # division come at 54 s with the 'lidar_range' guess, corrected at 65 s; now one division at ~65 s)
        seen = self.u_front_seen is not None and self.u_front_seen > u_lead
        first_due = self.redivisions < self.max_redivisions and (lead.done or seen)
        farther = (self.front_source == 'seen' and self.last_ends is not None and seen
                   and self.u_front_seen > self.last_ends[1] + FRONT_FARTHER_M)
        correction_due = (self.redivisions >= 1 and (self.front_source == 'lidar_range' or farther) and seen
                          and not self.front_corrected)
        if not (first_due or correction_due):
            if lead.done and all(run.done for run in self.runs.values()) and self.phase == 'MEASURING':
                self.phase = 'EXPLORING'
            return
        if correction_due and not first_due:
            u_front, source = self._front_now(u_lead)
            if source != 'seen':
                return
            u_rear = self.div.u_rear
            rear_done = {r: self.runs[r].distance() for r in self.rear_group if self.runs[r].done}
            kind = 'front_correction'
            self.front_corrected = True
        else:
            rear_done = {r: self.runs[r].distance() for r in self.rear_group if self.runs[r].done}
            timed_out = t - self.t0 >= self.rear_report_timeout_s
            # wait for the REARMOST robot's report (or the timeout): only it can see the rear wall; the robot in
            # front of it looks at its back (night run 2026-12-21: robot6 timed out after 90 s and the division,
            # ready at ~80 s from the seen front, waited for it). Later rear reports do not redivide.
            rearmost = min(self.rear_group, key=lambda r: self.div.u_start[r]) if self.rear_group else None
            if rearmost is not None and rearmost not in rear_done and not timed_out:
                return
            u_front, source = self._front_now(u_lead)
            u_rear, _ = measured_ends(u_lead, 0.0, rear_done, self.div.u_start)
            kind = 'redivision'
        if u_rear is not None and u_rear >= u_front:
            u_rear = None
        if u_rear is None and u_front <= self.div.u_known_rear:
            return                                         # the leader has driven back past the start: no hall between the two ends, the lines stay
        v = self.v_split()
        ends = (u_rear, u_front, (self.last_ends[2] if self.last_ends else 0.0) if v is None else v)
        if kind == 'redivision' and self.redivisions > 0 and self.last_ends is not None \
                and not self._moved(ends, self.last_ends):
            return
        self._divide(u_rear, u_front, ends[2], poses)
        self.redivisions += 1
        self.last_ends, self.front_source = ends, source
        self._event(t, 'divide', kind=kind, index=self.redivisions, u_rear=u_rear, u_front=u_front,
                    front_source=source, v_split=self.div.v_split, direction=self.div.direction, decision=self.decision,
                    rear_reports=rear_done,
                    rear_timeout=bool(self.rear_group) and min(self.rear_group,
                                                               key=lambda r: self.div.u_start[r]) not in rear_done,
                    rear_missing=[r for r in self.rear_group if r not in rear_done],
                    rear_lower_bound=any(self.runs[r].result()['lower_bound'] for r in rear_done))
        if not lead.done:
            lead.cancel('front_seen')                      # the front is known: the leader explores its band
            self._run_end(t, self.leader)
        for f in self.followers:
            self._depart(t, f, 'divided')                  # robots 2-5 leave the train for their regions
        if all(run.done for run in self.runs.values()):
            self.phase = 'EXPLORING'

    def _divide(self, u_rear, u_front, v_split, poses):
        """The measured division in the direction div_direction, or in the one the leader estimates to be faster ('auto')."""
        why = self._no_horizontal(u_rear, u_front)
        if self.div_direction == dirn.VERTICAL or why:
            self.div.divide(u_rear, u_front, v_split)
            self.decision = {'mode': self.div_direction, 'chosen': dirn.VERTICAL, 'why': why or 'set by div_direction'}
            return
        if self.decision and 'estimate_s' in self.decision:      # a corrected end moves the lines; it does not turn them round
            self._cut(self.decision['chosen'], u_rear, u_front, v_split, poses)
            return
        est = {}
        for way in (dirn.VERTICAL, dirn.HORIZONTAL):
            self._cut(way, u_rear, u_front, v_split, poses)
            est[way] = self._estimate(poses)
        band = (u_front - u_rear) / len(self.div.groups)
        if self.div_direction != dirn.AUTO:
            way, why = self.div_direction, 'set by div_direction'
        elif band < dirn.MIN_WIDTH_M:                      # also when a rack close ahead was taken for the front wall
            way, why = dirn.HORIZONTAL, f'bands would be only {band:.1f} m deep'
        else:
            way, why = dirn.choose(est), 'shorter estimated time'
        self._cut(way, u_rear, u_front, v_split, poses)
        self.decision = {'mode': self.div_direction, 'chosen': way, 'estimate_s': est,
                         'why': why}

    def _cut(self, way, u_rear, u_front, v_split, poses):
        if way == dirn.VERTICAL:
            self.div.divide(u_rear, u_front, v_split)
        else:
            self.div.divide_horizontal(u_rear, u_front, *self._sides(), poses)

    def _sides(self) -> tuple:
        """(v_right, v_left) of the hall. A side wall nobody has seen is farther away than the sensor range: that far from the
        outermost robot is a lower bound, and the outer lanes are open, so nothing is left out."""
        vs = [d['v'] for d in self.extent.values()]
        return (self.v_right if self.v_right is not None else min(vs) - self.sensor_range_m,
                self.v_left if self.v_left is not None else max(vs) + self.sensor_range_m)

    def _no_horizontal(self, u_rear, u_front):
        """Why this hall cannot be cut into lanes, or None."""
        if u_rear is None:
            return 'the rear end is not measured'
        if not self.extent:
            return 'no side measurement yet'
        v_right, v_left = self._sides()
        lane = (v_left - v_right) / len(self.div.groups)
        if lane < dirn.MIN_WIDTH_M:
            return f'lanes would be only {lane:.1f} m wide'
        return None

    def _estimate(self, poses) -> float:
        d = self.div
        return dirn.estimate(d.region_frame, d.regions, self.box(), {n: p for n, p in poses.items() if n in d.names})

    def _moved(self, a, b):
        for x, y in zip(a, b, strict=True):
            if (x is None) != (y is None) or (x is not None and abs(x - y) >= self.redivide_min_change_m):
                return True
        return False

    def _event(self, t, event_name, **kw):
        self.events.append(dict(kw, t=round(t, 2), event=event_name))

    def measuring(self) -> list:
        """Robots still on a measurement run or not yet out of the column (the allocator gives them no frontier;
        it sends their measure / depart targets)."""
        return sorted({r for r, run in self.runs.items() if not run.done} |
                      {f for f in self.followers if f not in self.departed})

    def to_json(self, t: float = None) -> dict:
        d = self.div.to_json()
        d.update({'t': None if t is None else round(t, 2), 'phase': self.phase, 'leader': self.leader,
                  'redivisions': self.redivisions, 'measuring': self.measuring(), 'measure_targets': self.targets,
                  'startup': self.startup(), 'departed': sorted(self.departed), 'box': self.box(),
                  'creep_stop_u': self.creep_stops(),
                  'lateral': {'v_left_wall': self.v_left, 'v_right_wall': self.v_right},
                  'labels': {n: self.div.label(n) for n in self.div.regions}, 'events': self.events})
        return d


class DivisionState(sectors.SectorState):
    """The allocator's side: which region each robot works in, region done, and dispatch of a finished robot to the
    largest uncovered region (Division.dispatch). Reuses sectors.SectorState's done counting and filter(); regions
    are ids = their order in /team/division. A new division (re-division) resets the work: every robot back to its
    own region, done cleared (the regions changed)."""

    def __init__(self, names: list, done_ticks: int, done_unknown_frac: float = DEFAULT_DONE_UNKNOWN_FRAC,
                 stall_ticks: int = DEFAULT_STALL_TICKS, max_helpers: int = DEFAULT_MAX_HELPERS,
                 share_min_m2: float = DEFAULT_SHARE_MIN_M2,
                 done_stalled_unknown_m2: float = DEFAULT_DONE_STALLED_UNKNOWN_M2,
                 help_mode: str = DEFAULT_HELP_MODE, done_after_stalls: int = DEFAULT_DONE_AFTER_STALLS,
                 done_rule: str = DEFAULT_DONE_RULE):
        if help_mode not in ('leader', 'share') or done_after_stalls < 0:
            raise ValueError("help_mode must be 'leader' or 'share', done_after_stalls >= 0")
        if done_rule not in ('frontiers', 'unknown_frac'):
            raise ValueError("done_rule must be 'frontiers' or 'unknown_frac'")
        self.done_rule, self.frontier_m, self.frontier_left = done_rule, {}, {}
        self.help_mode, self.done_after_stalls = help_mode, int(done_after_stalls)
        self.stall_count, self.leader_helper = {}, None
        if done_stalled_unknown_m2 < 0:
            raise ValueError('done_stalled_unknown_m2 must be >= 0 (0 = off)')
        self.done_stalled_unknown_m2 = float(done_stalled_unknown_m2)
        self.done_by = {}                                  # region id -> 'owner_rule' | 'small_unknown'
        self.unavailable = set()                           # lost or unfit robots (health.TeamHealth, set by the allocator)
        self.busy = set()                                  # regions with a robot on its way to a goal (allocator)
        if not 0.0 < done_unknown_frac <= 1.0 or stall_ticks < 1:
            raise ValueError('done_unknown_frac must be in (0, 1], stall_ticks >= 1')
        if max_helpers < 1 or share_min_m2 < 0:
            raise ValueError('max_helpers must be >= 1, share_min_m2 >= 0')
        self.max_helpers, self.share_min_m2 = int(max_helpers), float(share_min_m2)
        self.stall_ticks, self.stalled = int(stall_ticks), {}
        self.names, self.done_ticks, self.mode = list(names), int(done_ticks), 'help'
        self.done_unknown_frac = float(done_unknown_frac)
        self.n, self.working, self.empty, self.done = 0, {}, {}, set()
        self.visited, self.unknown_frac = set(), {}
        self.region_names, self.div_json, self.frame, self.inner_step = [], None, None, DEFAULT_INNER_MARGIN_STEP_M

    def set_division(self, d: dict) -> bool:
        """New /team/division. Returns True if the regions changed (then the work is reset)."""
        key = (d['edges'], d['v_split'], sorted(d['regions']))
        if self.div_json is not None and key == (self.div_json['edges'], self.div_json['v_split'],
                                                 sorted(self.div_json['regions'])):
            self.div_json = d
            return False
        self.div_json = d
        fr = d['frame']
        self.frame = bands.Frame(fr['x0'], fr['y0'], fr['heading_rad'])
        self.region_names = list(d['regions'])
        self.n = len(self.region_names)
        self.working = {r['owner']: k for k, r in enumerate(d['regions'].values()) if r['owner'] != FREE}
        self.empty, self.done, self.visited, self.unknown_frac = {k: 0 for k in range(self.n)}, set(), set(), {}
        self.stalled, self.done_by = {}, {}
        self.stall_count, self.leader_helper = {}, None
        self.frontier_left = {}
        return True

    def region(self, k: int) -> dict:
        return self.div_json['regions'][self.region_names[k]]

    def sector_of(self, x: float, y: float):
        if self.div_json is None:
            return None
        u, v = self.frame.uv(x, y)
        for k in range(self.n):
            if in_region(u, v, self.region(k)):
                return k
        return None

    def cleanup_regions(self, robot: str) -> set:
        """Closed regions in which a robot WITHOUT a region may take frontiers that turned up after they were closed. Empty in
        help_mode 'leader', during the start-up, and once every region is closed (then work_beyond decides). Run n7_real_all1 2026-12-22:
        robots 2 and 4 stood idle for 300 s; the same frontiers then took 233 s at the end of the mission."""
        d = self.div_json
        if self.help_mode != 'share' or d is None or d.get('startup', False) or d.get('measuring') or len(self.done) >= self.n:
            return set()
        k = self.working.get(robot)
        return set(self.done) if k is None or k in self.done else set()

    def goal_mask(self, robot: str, margin: float = DEFAULT_GOAL_REGION_MARGIN_M):
        """"Goal inside the region" (owner 2026-12-21): a function (xs, ys) -> bool array, True inside the robot's
        working region shrunk by margin; None when the robot has no region (alloc.rank then works as before)."""
        k = self.working.get(robot) if self.div_json is not None else None
        if k is None:
            return None
        r = self.region(k)

        def mask(xs, ys):
            import numpy as np
            u, v = self.frame.uv(np.asarray(xs, float), np.asarray(ys, float))
            return in_region_mask(u, v, r, margin)
        return mask

    def observe(self, poses: dict) -> dict:
        """Compliance monitor (owner 2026-12-21), one sample per robot with a working region and a pose:
        'inside' its region, 'transit' (its region changed and it has not been inside the new one yet) or 'outside'.
        Counts go to self.compliance; returns {robot: status}."""
        if self.div_json is None:
            return {}
        if not hasattr(self, 'compliance'):
            self.compliance, self._seen_working, self._transit = {}, {}, set()
        out = {}
        for robot, k in self.working.items():
            if self._seen_working.get(robot, 'none') != k:
                self._seen_working[robot] = k
                self._transit.add(robot)
            if k is None or robot not in poses:
                continue
            u, v = self.frame.uv(poses[robot][0], poses[robot][1])
            if in_region(u, v, self.region(k)):
                self._transit.discard(robot)
                st = 'inside'
            else:
                st = 'transit' if robot in self._transit else 'outside'
            c = self.compliance.setdefault(robot, {'inside': 0, 'transit': 0, 'outside': 0})
            c[st] += 1
            out[robot] = st
        return out

    def compliance_report(self) -> dict:
        """{robot: {inside, transit, outside, pct_in_own_region}}: pct = inside / (inside + outside); transit (on the
        way to a new region) is not counted against the robot. None when there is no sample."""
        rep = {}
        for robot, c in sorted(getattr(self, 'compliance', {}).items()):
            n = c['inside'] + c['outside']
            tot = n + c['transit']
            rep[robot] = dict(c, pct_in_own_region=round(100.0 * c['inside'] / n, 1) if n else None,
                              pct_transit=round(100.0 * c['transit'] / tot, 1) if tot else None)
        return rep

    def filter(self, robot: str, centroids: list, gains: list, ranked: dict, ok: list, min_gain: float, reach: dict):
        """SectorState.filter, but a closed (DONE) region offers nothing: its robot stays parked in it, and a frontier
        that turns up there later must not send it out again (n7_final_r3 2026-12-21: goal 92 s after the region was
        closed, mission ended by the time limit). A redivision clears done, so its regions offer frontiers again."""
        offered = super().filter(robot, centroids, gains, ranked, ok, min_gain, reach)
        return [] if self.working.get(robot) in self.done else offered

    def stripe(self, robot: str, x: float, y: float) -> int:
        """Sweep order inside the robot's working region: 0 for the stripe along the inner margin, then outward."""
        k = self.working.get(robot)
        if k is None:
            return 0
        u, v = self.frame.uv(x, y)
        return int(inner_margin_distance(u, v, self.region(k)) // self.inner_step)

    def open_regions(self) -> list:
        return [k for k in range(self.n) if k not in self.done]

    def box(self, k: int) -> tuple:
        """Region k clipped to the measured hall box (u0, u1, v0, v1): the division's ends and the farthest side
        walls reported (DivisionPlan.to_json 'box'); an open end or a side with no wall seen stops at the box."""
        r, b = self.region(k), self.div_json.get('box')
        if b is None:
            return None
        u0 = b['u_rear'] if r['u_min'] is None else max(r['u_min'], b['u_rear'])
        u1 = b['u_front'] if r['u_max'] is None else min(r['u_max'], b['u_front'])
        v0, v1 = {'left': (r['v_split'], b['v_left']), 'right': (b['v_right'], r['v_split']),
                  'both': (b['v_right'], b['v_left'])}[r['side']]
        return u0, u1, v0, v1

    def box_area(self, k: int) -> float:
        bx = self.box(k)
        return 0.0 if bx is None else max(0.0, bx[1] - bx[0]) * max(0.0, bx[3] - bx[2])

    def distance(self, robot_xy, k: int) -> float:
        """Straight-line distance [m] from a robot to region k's box (0 inside). Not a path distance."""
        bx = self.box(k)
        if bx is None or robot_xy is None:
            return 0.0
        u, v = self.frame.uv(robot_xy[0], robot_xy[1])
        du = max(bx[0] - u, 0.0, u - bx[1])
        dv = max(bx[2] - v, 0.0, v - bx[3])
        return math.hypot(du, dv)

    def helpers(self, k: int) -> list:
        """Robots working in region k that are not its owner."""
        owner = self.region(k)['owner']
        return [r for r, w in self.working.items() if w == k and r != owner and r not in self.unavailable]

    def update(self, reachable_by_sector: dict, poses: dict, unknown_m2=None, startup: bool = None,
               frontier_m: dict = None) -> list:
        """One allocator tick. Region k is DONE only when ALL hold (owner 2026-12-20):
          - the start-up phase is over (startup False: every robot has left the column; from /team/division);
          - a robot working in k has been inside k (visited);
          - k had no reachable frontier for done_ticks ticks counted AFTER the start-up (r3c 2026-12-20: ticks
            counted during the start-up made band 1 right DONE 10 s after it);
          - the unknown share of k's box in the merged map is below done_unknown_frac.
        STALLED (r3c: robots 2/4/6 idle 220 s in regions with no reachable frontier that were not DONE): k had no
        reachable frontier for done_ticks ticks but is not DONE. Its robots are dispatched like those of a DONE
        region, and k takes no robot for stall_ticks ticks; then it opens again (its frontiers may have become
        reachable as the map grew). DONE itself is unchanged.
        Option (b), only when done_stalled_unknown_m2 > 0 (owner 2026-12-21): a region that would stall (start-up
        over, done_ticks ticks without a reachable frontier) is DONE instead when less than done_stalled_unknown_m2
        of unknown area is left in its box, even if no robot has been inside it. done_by[k] says which rule fired.
        unknown_m2: region id -> unknown m2 inside its box, or a callable returning it (called only when needed).
        Dispatch: a robot whose region is done or stalled, or that has none while open regions remain, goes AT ONCE
        to the open, not stalled region with the most unknown area that has no helper yet (the owner is not a
        helper); ties (equal to 0.1 m2) by distance to the region (straight line). None free: it may join an open,
        not stalled region with fewer than max_helpers helpers where its share, unknown / (robots working there + 1),
        is at least share_min_m2 (the largest share; ties by distance), so no robot parks while work is left. Still
        none: a robot of a done region has no region and is dispatched again on a later tick; a robot of a stalled
        region stays in it. Returns the switches and stall events ({'robot': None, 'stalled': k, ...}).
        frontier_m (owner 2026-12-21 evening): region id -> total frontier length [m] inside it this tick. With
        done_rule 'frontiers' a visited region is DONE ('fully_scanned') when its frontier length is 0, instead of the
        unknown-share test; None: the unknown-share test (as before)."""
        startup = bool(self.div_json.get('startup', False)) if startup is None and self.div_json else bool(startup)
        cache = {}
        self.frontier_m = {} if frontier_m is None else dict(frontier_m)
        self._frontier_known = frontier_m is not None

        def unknown():
            if 'u' not in cache:
                cache['u'] = (unknown_m2() if callable(unknown_m2) else unknown_m2) or {}
                self._last_unknown = cache['u']
            return cache['u']

        def frac(k):
            area = self.box_area(k)
            f = 1.0 if area <= 0 else unknown().get(k, 0.0) / area
            self.unknown_frac[k] = round(f, 3)
            return f

        for robot, k in self.working.items():
            if k is not None and robot in poses:
                u, v = self.frame.uv(poses[robot][0], poses[robot][1])
                if in_region(u, v, self.region(k)):
                    self.visited.add(k)
        events = []
        for k in list(self.stalled):
            self.stalled[k] -= 1
            if self.stalled[k] <= 0:
                del self.stalled[k]
                self.empty[k] = 0
                events.append({'robot': None, 'reopened': k, 'name': self.region_names[k]})
        for s, ok in reachable_by_sector.items():
            if startup:
                self.empty[s] = 0                          # nothing counts while robots leave the column
                continue
            self.empty[s] = 0 if ok else self.empty[s] + 1
            if s in self.done or self.empty[s] < self.done_ticks:
                continue
            if s in self.visited and self._scanned(s, frac):
                self.done.add(s)                           # DONE supersedes a stall
                self.done_by[s] = 'fully_scanned' if self._by_frontiers() else 'owner_rule'
                self.stalled.pop(s, None)
            elif self.done_stalled_unknown_m2 > 0 and unknown().get(s, 0.0) < self.done_stalled_unknown_m2:
                frac(s)                                    # keep unknown_frac for the region_done event
                self.done.add(s)                           # option (b): too little unknown left to be worth it
                self.done_by[s] = 'small_unknown'
                self.stalled.pop(s, None)
            elif (self.done_after_stalls > 0 and s in self.visited and s not in self.stalled
                  and (self.stall_count.get(s, 0) >= self.done_after_stalls - 1 or self._last_open(s))):
                # only after the stall period ended (run n7_helper1: 'band 3, right' stalled at 118 s and was DONE at
                # 119 s because the empty count stays above done_ticks while the region is stalled)
                frac(s)
                self.done.add(s)                           # entered, and again nothing reachable from inside
                self.done_by[s] = 'no_reachable_inside'
                self.frontier_left[s] = round(self.frontier_m.get(s, 0.0), 2)   # what could not be scanned
                self.stalled.pop(s, None)
            elif s not in self.stalled:
                self.stall_count[s] = self.stall_count.get(s, 0) + 1
                self.stalled[s] = self.stall_ticks
                events.append({'robot': None, 'stalled': s, 'name': self.region_names[s],
                               'unknown_frac': self.unknown_frac.get(s, round(frac(s), 3)),
                               'visited': s in self.visited})
        if not startup and self.done_after_stalls > 0:
            for s in [k for k in self.stalled if k in self.visited and self._last_open(k)]:
                frac(s)
                self.done.add(s)
                self.done_by[s] = 'no_reachable_inside'
                self.frontier_left[s] = round(self.frontier_m.get(s, 0.0), 2)
                self.stalled.pop(s)
        if self.help_mode == 'leader':
            return events + self._dispatch_leader_mode(poses, unknown)
        switches = []
        for robot in sorted(self.working):
            s = self.working[robot]
            if robot in self.unavailable or (s is not None and s not in self.done and s not in self.stalled):
                continue
            open_ = [k for k in self.open_regions() if k not in self.stalled]
            free = [k for k in open_ if k != s and not [h for h in self.helpers(k) if h != robot]]
            share = None
            if free:
                un = unknown()
                to = max(free, key=lambda k: (round(un.get(k, 0.0), 1), -self.distance(poses.get(robot), k), -k))
            else:
                to = self._share_target(robot, s, open_, unknown(), poses) if self.max_helpers > 1 else None
                if to is None:
                    if s is not None and s in self.done:
                        self.working[robot] = None
                        why = ('all regions done' if not self.open_regions() else
                               'every open region has its helpers or too little left to share')
                        switches.append({'robot': robot, 'from': s, 'to': None, 'why': why})
                    continue
                un = unknown()
                share = round(un.get(to, 0.0) / (self._workers(to, robot) + 1), 1)
            self.working[robot] = to
            why = ('no region' if s is None else
                   f'region {self.region_names[s]} done' if s in self.done else
                   f'region {self.region_names[s]} stalled')
            sw = {'robot': robot, 'from': s, 'to': to, 'to_name': self.region_names[to], 'why': why,
                  'unknown_m2': round(un.get(to, 0.0), 1),
                  'distance_m': round(self.distance(poses.get(robot), to), 2)}
            if share is not None:
                sw.update(shared=True, share_m2=share)
            switches.append(sw)
        return events + switches

    def _last_open(self, s) -> bool:
        """Nothing can still map the visited region s open: every other region is done or stalled and no robot is on its
        way to a goal (busy, set by the allocator). Waiting for a second stall would only end the mission with the
        region 'not done' (fastsim 2026-12-22: COMPLETED with 6 or 7 of 8 regions done)."""
        return not self.busy and all(k == s or k in self.done or k in self.stalled for k in range(self.n))

    def _by_frontiers(self) -> bool:
        return self.done_rule == 'frontiers' and getattr(self, '_frontier_known', False)

    def _scanned(self, s, frac) -> bool:
        """The region's own scan test: no frontier left inside it (done_rule 'frontiers', when the allocator sent
        frontier lengths), else the unknown share of its box."""
        if self._by_frontiers():
            frac(s)                                        # keep unknown_frac for the region_done event
            return self.frontier_m.get(s, 0.0) <= 0.0
        return frac(s) < self.done_unknown_frac

    def leader_job(self) -> list:
        """The leader's job: its own region and the free side of its band (region ids)."""
        leader = self.div_json.get('leader') if self.div_json else None
        return [k for k in range(self.n) if self.region(k)['owner'] in (leader, FREE)]

    def _dispatch_leader_mode(self, poses, unknown) -> list:
        """help_mode 'leader' (owner 2026-12-21 evening): "the nearest robot to the leader that already finished its
        region goes to help the leader; only one robot; the rest stop in their region".
          - a robot whose region is done or stalled STAYS in it (working unchanged: it parks there and its goals stay
            inside it); a stalled region opens again after stall_ticks and its robot carries on;
          - the leader, when its region is done, takes the next open region of its job (the free side);
          - ONE helper: the first time a robot other than the leader has a done region while the leader's job has an
            open region, the finished robot nearest the leader (straight line) becomes the helper and goes to the
            open job region with nobody working in it (else the one with the most unknown area). The helper moves
            on to the other job region when its one is done, and parks when the whole job is done.
        Returns the switches."""
        leader = self.div_json.get('leader')
        job = self.leader_job()
        open_job = [k for k in job if k not in self.done and k not in self.stalled]
        un = unknown() if open_job else {}

        def pick(robot, s):
            cand = [k for k in open_job if k != s]
            if not cand:
                return None
            return min(cand, key=lambda k: (self._workers(k, robot), -round(un.get(k, 0.0), 1),
                                            self.distance(poses.get(robot), k), k))

        switches = self._take_over_orphans(poses)
        if self.leader_helper in self.unavailable:
            self.leader_helper = None                      # the next finished robot helps
        if self.leader_helper is None and open_job and leader in poses:
            finished = [r for r, w in self.working.items()
                        if r != leader and w is not None and w in self.done and r in poses
                        and r not in self.unavailable]
            if finished:
                lx, ly = poses[leader][0], poses[leader][1]
                self.leader_helper = min(finished, key=lambda r: (math.hypot(poses[r][0] - lx, poses[r][1] - ly), r))
        for robot in sorted(self.working):
            s = self.working[robot]
            if robot not in (leader, self.leader_helper) or (s is not None and s not in self.done) \
                    or robot in self.unavailable:
                continue                                   # still working, or finished and parked in its region
            to = pick(robot, s)
            if to is None and robot == leader:
                to = self._unfinished_for_leader(poses, un or unknown())
                if to is not None:                         # owner 2026-12-21 evening: the leader, its job done,
                    self.working[robot] = to               # helps the robot of an unfinished region
                    switches.append({'robot': robot, 'from': s, 'to': to, 'to_name': self.region_names[to],
                                     'why': 'leader helps an unfinished region',
                                     'frontier_m': round(self.frontier_m.get(to, 0.0), 2),
                                     'distance_m': round(self.distance(poses.get(robot), to), 2),
                                     'helper': False, 'leader_helps': True})
                continue
            if to is None:
                continue                                   # the leader's job is done: park where it is
            self.working[robot] = to
            why = ('helps the leader' if robot == self.leader_helper else 'leader takes the free side') + \
                ('' if s is None else f' (region {self.region_names[s]} done)')
            switches.append({'robot': robot, 'from': s, 'to': to, 'to_name': self.region_names[to], 'why': why,
                             'unknown_m2': round(un.get(to, 0.0), 1),
                             'distance_m': round(self.distance(poses.get(robot), to), 2),
                             'helper': robot == self.leader_helper})
        return switches

    def _take_over_orphans(self, poses) -> list:
        """An open region whose owner is lost or unfit, with no available robot working in it, goes to the nearest available
        robot that has finished its own region (failure handling 2026-12-22; before, it stayed open until the time limit).
        The leader's job is left to the leader and the helper unless the leader itself is out."""
        out, leader = [], self.div_json.get('leader')
        job = set() if leader in self.unavailable else set(self.leader_job())
        for k in range(self.n):
            owner = self.region(k)['owner']
            if (k in self.done or k in self.stalled or k in job or self._workers(k, '')
                    or not (owner in self.unavailable or (owner == FREE and leader in self.unavailable))):
                continue
            free = [r for r, w in self.working.items() if r in poses and r not in self.unavailable
                    and (w is None or w in self.done)]
            if not free:
                continue
            robot = min(free, key=lambda r: (self.distance(poses[r], k), r))
            s, self.working[robot] = self.working[robot], k
            if robot == self.leader_helper:
                self.leader_helper = None
            out.append({'robot': robot, 'from': s, 'to': k, 'to_name': self.region_names[k],
                        'why': f'takes over from {owner} (not available)' if owner != FREE else 'leader not available',
                        'distance_m': round(self.distance(poses[robot], k), 2), 'helper': False, 'takes_over': True})
        return out

    def _unfinished_for_leader(self, poses, un):
        """The open, not stalled region outside the leader's job with the most work left (frontier length when the
        allocator sends it, else unknown area); ties by distance to the leader. None when there is none."""
        leader = self.div_json.get('leader')
        job = set(self.leader_job())
        cand = [k for k in self.open_regions() if k not in job and k not in self.stalled]
        if not cand:
            return None
        work = (lambda k: self.frontier_m.get(k, 0.0)) if self._by_frontiers() else (lambda k: un.get(k, 0.0))
        return min(cand, key=lambda k: (-round(work(k), 1), self.distance(poses.get(leader), k), k))

    def _workers(self, k: int, robot: str) -> int:
        """Robots other than robot working in region k (owner included)."""
        return sum(1 for r, w in self.working.items() if w == k and r != robot and r not in self.unavailable)

    def _share_target(self, robot, s, open_, un, poses):
        """Second-helper rule (see update): the open region with the largest share for robot, or None."""
        cands = []
        for k in open_:
            if k == s or len([h for h in self.helpers(k) if h != robot]) >= self.max_helpers:
                continue
            share = un.get(k, 0.0) / (self._workers(k, robot) + 1)
            if share >= self.share_min_m2:
                cands.append((round(share, 1), -self.distance(poses.get(robot), k), -k, k))
        return max(cands)[3] if cands else None

    def all_done(self) -> bool:
        return self.n > 0 and len(self.done) == self.n


DEFAULT_MAKE_WAY_M = 3.0              # PROVISIONAL [m]: a parked robot that blocks a teammate's route moves this far
#                                        aside and ahead (= DEFAULT_FOLLOW_CLEAR_M: reservation 8 s x 0.25 m/s + 0.9 m)
MAKE_WAY_WALL_MARGIN_M = 1.0           # [m] the make-way goal stays this far inside the measured box
#                                        (= measure.DEFAULT_GOAL_MARGIN_M: inflation 0.8 + 0.2 m)
PARKED_CONFLICT = re.compile(r'parked conflict with (robot\d+)(?: at [\[(](-?[\d.]+), (-?[\d.]+)[\])])?')


def blocker_of(reason: str):
    """The robot named in a route reservation refusal 'parked conflict with robotK ...', or None."""
    m = PARKED_CONFLICT.search(reason or '')
    return m.group(1) if m else None


def work_beyond(frontier_m: dict, done: set, frontier_left: dict, n: int, working: list, leader_job: list):
    """Frontier length [m] in DONE regions that calls for the cooperative second phase, or None. frontier_m: region id ->
    frontier length now; frontier_left: what a region was closed with ('no_reachable_inside'): below BEYOND_MIN_M it does
    not count, it was not reachable from inside. working: regions of the available robots; leader_job: the leader's."""
    left = 0.0
    for k in done:
        old = frontier_left.get(k, 0.0)
        more = frontier_m.get(k, 0.0) - (old if old < BEYOND_MIN_M else 0.0)
        left += more if more >= BEYOND_MIN_M else 0.0      # scraps of several regions do not add up to a reason
    if len(done) == n:
        return left if left >= BEYOND_MIN_M else None
    others_done = all(k is None or k in done or k in leader_job for k in working)
    return left if others_done and left >= BEYOND_EARLY_M else None


def away_direction(pose, mates) -> int:
    """1 (ahead) or -1 (back): the creep of a robot at pose (x, y, yaw) that takes it away from the nearest teammate."""
    if not mates:
        return 1
    m = min(mates, key=lambda p: math.hypot(p[0] - pose[0], p[1] - pose[1]))
    return -1 if (m[0] - pose[0]) * math.cos(pose[2]) + (m[1] - pose[1]) * math.sin(pose[2]) > 0 else 1


def give_way(requests: dict) -> list:
    """Which of the make-way requests {blocker: (blocked robot, ...)} to serve, in order. Two robots that block each other:
    only the higher-numbered one moves (the rule of the separation guard); the other request is dropped from `requests`."""
    def number(r):
        return int(re.sub(r'\D', '', r) or 0)
    for a in list(requests):
        if a in requests and requests[a][0] in requests and requests[requests[a][0]][0] == a:
            del requests[min(a, requests[a][0], key=number)]
    return sorted(requests, key=number)


def conflict_point(reason: str):
    """(x, y) of a 'parked conflict with robotK at [x, y]' refusal, or None."""
    m = PARKED_CONFLICT.search(reason or '')
    return (float(m.group(2)), float(m.group(3))) if m and m.group(2) else None


def make_way_target(state: 'DivisionState', blocker: str, blocker_xy, blocked_xy, goal_xy,
                    dist: float = DEFAULT_MAKE_WAY_M, keep_in_region: bool = False):
    """Goal (x, y, yaw) for a parked robot that blocks a teammate (r3c 2026-12-20: robot7 trapped at the rear wall
    behind idle robot6, 10 reservation refusals). In the formation frame: dist ahead in the direction of the blocked
    robot's goal (u) and dist sideways, to the blocker's own region side (left +v, right -v; a region spanning both
    sides: away from the goal's v); kept MAKE_WAY_WALL_MARGIN_M inside the measured box. yaw along the move.
    keep_in_region (owner 2026-12-21 evening, "robots must not move outside their region"): the target is also kept
    DEFAULT_GOAL_REGION_MARGIN_M inside the blocker's working region; if that leaves less room ahead, it steps back
    along u instead (the larger move wins).
    Returns None without a division."""
    if state.frame is None or state.div_json is None:
        return None
    f = state.frame
    ub, vb = f.uv(*blocker_xy[:2])
    ud, _ = f.uv(*blocked_xy[:2])
    ug, vg = f.uv(*goal_xy[:2])
    du = 1.0 if ug >= ud else -1.0
    k = state.working.get(blocker)
    side = state.region(k)['side'] if k is not None else 'both'
    dv = {'left': 1.0, 'right': -1.0}.get(side, -1.0 if vg > vb else 1.0)
    b = state.div_json.get('box')

    def clamp(u, v):
        if b is not None:
            u = min(max(u, b['u_rear'] + MAKE_WAY_WALL_MARGIN_M), b['u_front'] - MAKE_WAY_WALL_MARGIN_M)
            v = min(max(v, b['v_right'] + MAKE_WAY_WALL_MARGIN_M), b['v_left'] - MAKE_WAY_WALL_MARGIN_M)
        if k is not None and in_region_mode:            # owner 2026-12-21: never step out of its own region
            r, m = state.region(k), DEFAULT_GOAL_REGION_MARGIN_M
            if r['u_min'] is not None:
                u = max(u, r['u_min'] + m)
            if r['u_max'] is not None:
                u = min(u, r['u_max'] - m)
            if r['side'] == 'left':
                v = max(v, r['v_split'] + m)
            elif r['side'] == 'right':
                v = min(v, r['v_split'] - m)
        return u, v
    in_region_mode = keep_in_region
    # ahead first; if the region (or the box) leaves less room that way, the other way along u
    tries = [clamp(ub + du * dist, vb + dv * dist), clamp(ub - du * dist, vb + dv * dist)]
    u, v = max(tries, key=lambda p: math.hypot(p[0] - ub, p[1] - vb) - 1e-6 * tries.index(p))
    x, y = f.xy(u, v)
    return x, y, f.h + math.atan2(v - vb, u - ub)


def unknown_by_region_id(state: DivisionState, xs, ys, cell_area_m2: float) -> dict:
    """Unknown area per region id from unknown cell centres (numpy arrays xs, ys; merged map); vectorised."""
    import numpy as np
    out = {}
    if state.frame is None or len(xs) == 0:
        return out
    f = state.frame
    dx, dy = np.asarray(xs) - f.x0, np.asarray(ys) - f.y0
    u, v = dx * f.c + dy * f.s, -dx * f.s + dy * f.c
    for k in range(state.n):
        r = state.region(k)
        m = np.ones(u.shape, bool)
        bx = state.box(k) if state.div_json.get('box') else None
        if bx is not None:                                 # only inside the measured hall box
            m &= (u >= bx[0]) & (u < bx[1]) & (v >= bx[2]) & (v < bx[3])
        if r['u_min'] is not None:
            m &= u >= r['u_min']
        if r['u_max'] is not None:
            m &= u < r['u_max']
        if r['side'] == 'left':
            m &= v >= r['v_split']
        elif r['side'] == 'right':
            m &= v < r['v_split']
        out[k] = float(m.sum()) * cell_area_m2
    return out


def fallback_division(poses: dict, names: list, leader: str, t: float) -> dict:
    """A /team/division made without the leader (it was lost before it published one): bands from the robots' present
    places, the ends open. poses {robot: (x, y, yaw)}; leader: the robot standing in for it. The JSON of DivisionPlan."""
    known = [n for n in names if n in poses]
    if leader not in known:
        raise ValueError(f'fallback division: no pose of {leader}')
    ref = poses[leader]
    plan = DivisionPlan([poses.get(n, ref) for n in names], names.index(leader), names)
    plan.start(t)
    return freeze_division(plan.to_json(t), leader)


def freeze_division(d: dict, leader: str) -> dict:
    """The last /team/division of a lost leader as a final one: no measurement runs, no start-up phase any more. Its first
    and last bands have open ends, so no part of the hall is left out."""
    return dict(d, measuring=[], measure_targets={}, creep_stop_u={}, startup=False, phase='EXPLORING', leader=leader,
                frozen='leader not available')
