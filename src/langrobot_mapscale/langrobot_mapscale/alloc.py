"""Frontier allocation for the mapping team (pure functions, no ROS, no world file, no ground truth).

One central FrontierMap is extracted from the merged map. Every robot is ranked against that one list.
A ClaimRegistry gives each frontier to at most one robot at a time, with a lease. `assign` is a greedy
global assignment by cost. All constants below are fixed here, before any measured run, and are not tuned.
"""
import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

import curves

from langrobot_formation.frontiers import (FREE, OCCUPIED, UNKNOWN, ExploreParams, Frontier, OccGrid, _can_loop_many,
                                           effective_free, frontier_key, line_of_sight, loop_centre_mask)
from langrobot_formation.prior_map import geodesic_distance

CLAIM_RADIUS = 3.0     # [m] a frontier this close to another robot's claimed frontier or goal belongs to it
TRANSIT_RADIUS = 1.2   # PROVISIONAL [m] what a visit / make-way claim keeps free around its goal: room for one parked robot
#                        (reservation R_PARK 0.90 + 0.3), not a frontier area. Runs n7_final_r2..r4 (2026-12-21): robot7's
#                        visit goal closed 3 m around it, the leader next door had no candidate for 42-44 s
LEASE_S = 180.0        # [sim s] a claim not released by then is released by the allocator
GAIN_RADIUS = 5.0      # [m] unknown space within this distance of a frontier counts as its information gain
RUN_UP_NEAR_M = 2.5    # [m] picture round: a place this near may be out of reach only because a car cannot turn on the spot
RUN_UP_M = (1.6, 3.0)  # [m] from there the place is straight ahead: more than min_goal_distance (1.5 m), and outside both turning circles
SQUARE_M = 0.5         # [m] squares in which the driven floor is remembered
RUN_UP_AHEAD = math.radians(45.0)  # a place at 1.6 to 2.5 m is straight ahead when neither its direction nor its heading is off by more
RUN_UP_TURN_M = 2.0    # [m per rad] a spot that arrives in the wanted direction may be this much farther away
MIN_GAIN_M2 = 2.0      # [m^2] below this the frontier borders an area that is already observed: not offered
GAIN_WEIGHT = 0.1      # [m of path cost per m^2 of information gain]
# Overlap reduction (feat/overlap-reduction). Off by default: the defaults above reproduce the 1/2/7 campaign exactly.
NO_LOOP_M = 3.0        # PROVISIONAL [m] what a goal without room for a turning circle costs a robot with a reverse gear: it backs out at 0.25 m/s
CLOSER_VIEW_M = 3.0    # PROVISIONAL [m] distance of the second look at a frontier (rank closer)
INTO_DEEP_M = 0.5      # [m] unknown floor so far behind a small frontier belongs to it (pocket): half the width of the aisle between two pallets and a little
INTO_FAR_M, INTO_CLOSE_M = 3.5, 0.8     # [m] how near a place must be. Offline, with a camera that sees 4 m, a look from 5 m brought nothing
INTO_HALF_RAD = math.radians(40.0)      # half the camera's view (43 deg) minus a little
INTO_STEP, INTO_POINTS = 5, 16          # places on every 5th cell (0.25 m), points of the unknown floor that are tested from each
INTO_SHARE = 0.8       # a place is good enough when it sees this share of what the best place that the robot can reach sees
INTO_SIZE_M = 2.5      # [m] longer frontiers border open floor: any place that sees them will do. In n7_ware_v1 the gaps were 0.8 to 2.3 m long
INTO_LEAST = 0.3       # the best place must see so much of it; else the frontier is looked at as before
INTO_LOOK = 0.7        # a look into a gap needs a seen_share of this: a place almost as good as the best one
REOPEN_M = 1.0         # PROVISIONAL [m] Closed: twice the shortest gap that is given up (0.5 m), so noise at its ends does not reach it
SPENT_SIZE_M = 1.2     # [m] SpentPlaces: longer frontiers are never given up; the gaps it is for are 0.5 to 1 m wide
SPENT_NEAR_M = 1.5     # [m] the piece that is left moved by 0 to 1.4 m between two looks
SPENT_TRIES = 2.0
SPENT_WEIGHT = {'SUCCEEDED': 1.0, 'BLOCKED': 0.5, 'REJECTED': 0.5, 'ABORTED': 0.5}      # half: the robot did not get there, another one may
HIDDEN_M2 = 4.0        # [m2] so much unknown floor must lie behind a gap inside the hall (HiddenFloor), or going there again brings next to nothing.
#                        82 looks and second goals of 14 Gazebo runs after 98 % of the floor was known: 65 with less behind them found 0.25 m2 each and
#                        took 23 s, 17 with more found 1.0 m2 each; the expected gain said 24 m2 for all of them (TEST_RESULTS 5cv)
HIDDEN_NEAR_M, HIDDEN_FAR_M = 0.5, 3.0     # [m] unknown floor that begins this near to the middle of the gap, counted this far
OUTLINE_M = 0.5        # [m] openings of the walls that are closed (twice this) to tell the hall from what lies outside
STALE_TICKS = 3        # [1 Hz allocator ticks] gain below MIN_GAIN_M2 this long before a claim is released


def explore_params():
    """The exploration values of the allocator (the same as Stage 1 and the previous mapping runs); also used by
    band_leader.py for the free-space test of the convoy target, so both use the same goal clearance."""
    return ExploreParams(min_frontier_size=0.5, goal_clearance=0.6, corridor_clearance=0.35, view_distance=8.0,
                         min_goal_distance=1.5, loop_margin=0.3, loop_max_unknown=0.7, turn_radius=0.8)


def key_of(centroid, cell=0.75):
    """frontier_key of a centroid (same coarse grid)."""
    return round(centroid[0] / cell), round(centroid[1] / cell)


@dataclass
class Claim:
    robot: str
    centroid: tuple
    goal: tuple
    granted: float
    expires: float
    ident: int
    rep: tuple = None      # (x, y) of the frontier cell its gain was measured around (None: use the centroid)
    radius: float = None   # [m] what the claim keeps free (None: the registry's radius)


class ClaimRegistry:
    """At most one claim per robot and no two claims closer than CLAIM_RADIUS (frontier centroids and goals)."""

    def __init__(self, lease=LEASE_S, radius=CLAIM_RADIUS):
        self.lease, self.radius = lease, radius
        self.claims, self.next_id, self.violations = {}, 1, 0
        # same_area(a, b) -> bool, or None: robots a and b explore the same area. Strategy sector_division: robots of
        # different regions are kept apart by the regions, so between them a claim keeps only TRANSIT_RADIUS (run
        # n7_rel_r5 2026-12-22: the helper's frontier claim, made from 20 m away, left the leader next door without a
        # goal for 41 s). None: every pair keeps the full radius (all other strategies)
        self.same_area = None

    def owner_near(self, point, ignore=None, skip=()):
        """Robot whose live claim (centroid or goal) lies within the radius of point, else None. skip: robots whose
        claims do not reserve space (strategy sector_division: measurement goals); default none."""
        for robot, c in self.claims.items():
            radius = self.radius if c.radius is None else c.radius
            if self.same_area is not None and ignore is not None and not self.same_area(ignore, robot):
                radius = min(radius, TRANSIT_RADIUS)
            if robot != ignore and robot not in skip and any(math.hypot(point[0] - p[0], point[1] - p[1]) < radius
                                                             for p in (c.centroid, c.goal[:2])):
                return robot
        return None

    def goal_near(self, point, robot, radius=TRANSIT_RADIUS):
        """Another robot goes to a place within the radius of point. What it looks at from there (the centroid) does not count."""
        return any(r != robot and math.dist(point[:2], c.goal[:2]) < radius for r, c in self.claims.items())

    def grant(self, robot, centroid, goal, now, rep=None, exclusive=True, radius=None):
        """Give the frontier to robot. Returns the Claim, or None if the robot already holds one or another
        robot owns the place (never granted; counted as a violation only if it was granted anyway).
        exclusive=False (strategy bands, convoy goals only): the place test is skipped. A convoy goal is a position
        in the column, not a frontier; its followers are 2.7 m apart, inside the claim radius. Frontier claims are
        still kept away from it (owner_near sees every claim).
        radius [m]: what this claim keeps free instead of the registry's radius (TRANSIT_RADIUS: visits, make-way)."""
        if robot in self.claims:
            return None
        if exclusive and (self.owner_near(centroid, robot) or self.owner_near(goal[:2], robot)):
            return None
        c = Claim(robot, tuple(centroid), tuple(goal), now, now + self.lease, self.next_id,
                  None if rep is None else tuple(rep), radius)
        self.next_id += 1
        self.claims[robot] = c
        return c

    def release(self, robot):
        return self.claims.pop(robot, None)

    def expired(self, now):
        return [r for r, c in self.claims.items() if now >= c.expires]


@dataclass
class FrontierMap:
    """The one frontier list of the team, extracted once per map from the merged map."""
    grid: OccGrid
    frontiers: list
    free_like: np.ndarray
    clearance: np.ndarray
    loop_ok: np.ndarray
    gain_m2: list = field(default_factory=list)
    keys: list = field(default_factory=list)
    open_unknown: np.ndarray = None
    plan_grid: OccGrid = None     # reachability grid (free_like, clearance, loop_ok come from it); None = grid


def info_gain_m2(open_unknown, grid, rep, radius=GAIN_RADIUS):
    """Unknown area [m^2] within `radius` of cell rep (open unknown space only: speckles do not count)."""
    n = int(math.ceil(radius / grid.res))
    r0, c0 = max(0, rep[0] - n), max(0, rep[1] - n)
    r1, c1 = min(open_unknown.shape[0], rep[0] + n + 1), min(open_unknown.shape[1], rep[1] + n + 1)
    rr, cc = np.ogrid[r0:r1, c0:c1]
    disc = (rr - rep[0]) ** 2 + (cc - rep[1]) ** 2 <= n * n
    return float(np.count_nonzero(open_unknown[r0:r1, c0:c1] & disc)) * grid.res ** 2


def discounted_gain_m2(open_unknown, grid, rep, claimed, view_distance, radius=GAIN_RADIUS):
    """info_gain_m2 without the cells another robot's active claim will already reveal (Burgard et al. 2005, coordinated
    multi-robot exploration: utility of a target is reduced by what teammates' targets cover). A cell counts as revealed
    when it lies within view_distance of a claimed goal (x, y). No line of sight is tested: a wall between the claim and
    the cell is ignored, so the discount is an upper bound on what the teammate will see. Works on the crop of the gain
    disc only. With no claims it equals info_gain_m2 exactly."""
    n = int(math.ceil(radius / grid.res))
    r0, c0 = max(0, rep[0] - n), max(0, rep[1] - n)
    r1, c1 = min(open_unknown.shape[0], rep[0] + n + 1), min(open_unknown.shape[1], rep[1] + n + 1)
    rr, cc = np.ogrid[r0:r1, c0:c1]
    keep = open_unknown[r0:r1, c0:c1] & ((rr - rep[0]) ** 2 + (cc - rep[1]) ** 2 <= n * n)
    fx, fy = grid.to_xy(*rep)
    xs, ys = grid.ox + (cc + 0.5) * grid.res, grid.oy + (rr + 0.5) * grid.res
    for gx, gy in claimed:
        if math.hypot(gx - fx, gy - fy) > radius + view_distance + grid.res:
            continue                                   # this claim cannot reach the disc
        keep = keep & ((xs - gx) ** 2 + (ys - gy) ** 2 > view_distance ** 2)
    return float(np.count_nonzero(keep)) * grid.res ** 2


def discounted_gains(fm, claimed, view_distance):
    """Discounted gain of every frontier of fm against the claimed goals [(x, y)]."""
    return [discounted_gain_m2(fm.open_unknown, fm.grid, f.rep, claimed, view_distance) for f in fm.frontiers]


def claim_gain_m2(grid, claim, others, view_distance, discount, radius=GAIN_RADIUS):
    """Current gain of an active claim on the newest merged grid, measured around the same frontier cell as at grant
    time (its centroid if that is not known). others: the other robots' claimed goals [(x, y)], used only if discount.

    Works on a crop of the grid around the claim, so no frontier extraction is needed. The open-unknown mask
    (effective_free: 3x3 opening) of a cell depends only on the cells within 2 of it, so a crop with a 2-cell
    margin around the gain disc gives the same result as the whole grid (the crop is clipped only at the grid's own
    border, where the whole-grid opening is clipped in the same way)."""
    x, y = claim.rep if claim.rep is not None else claim.centroid
    rep = grid.to_cell(x, y)
    if not grid.inside(*rep):
        return 0.0
    m = int(math.ceil(radius / grid.res)) + 2
    h, w = grid.state.shape
    r0, c0 = max(0, rep[0] - m), max(0, rep[1] - m)
    r1, c1 = min(h, rep[0] + m + 1), min(w, rep[1] + m + 1)
    sub = OccGrid(grid.state[r0:r1, c0:c1], grid.res, grid.ox + c0 * grid.res, grid.oy + r0 * grid.res)
    _, open_unknown = effective_free(sub)
    local = (rep[0] - r0, rep[1] - c0)
    if discount:
        return discounted_gain_m2(open_unknown, sub, local, others, view_distance, radius)
    return info_gain_m2(open_unknown, sub, local, radius)


class StaleClaimMonitor:
    """Hysteresis for releasing claims whose area has already been mapped (by anybody). A claim is released when its
    gain has been below min_gain for `ticks` consecutive updates; one update at or above the threshold resets it."""

    def __init__(self, min_gain=MIN_GAIN_M2, ticks=STALE_TICKS):
        self.min_gain, self.ticks, self.low = min_gain, ticks, {}

    def update(self, gains):
        """gains {claim ident: current gain}. Returns the idents to release now."""
        self.low = {i: n for i, n in self.low.items() if i in gains}          # claims that ended elsewhere
        out = []
        for ident, g in gains.items():
            self.low[ident] = self.low.get(ident, 0) + 1 if g < self.min_gain else 0
            if self.low[ident] >= self.ticks:
                out.append(ident)
                del self.low[ident]
        return out


def find_frontiers(g, min_size_m):
    """langrobot_formation.frontiers.find_frontiers with the same output (same frontiers, cells in the same order,
    same centroid and rep), without one full-grid scan per labelled component: that loop took 3.97 of 4.07 s of
    extract() on the final n=2 warehouse map (3286 components, 680 x 880 cells; REPORT_phase2_closeout.md).
    All labelled cells are found once in row-major order and grouped by a stable sort on the label, so each group
    is exactly np.argwhere(labels == k). test_fast_frontiers.py checks equality on saved warehouse maps."""
    free, unknown = effective_free(g)
    free &= g.state != UNKNOWN
    nb_unknown = np.zeros_like(unknown)
    nb_unknown[1:, :] |= unknown[:-1, :]
    nb_unknown[:-1, :] |= unknown[1:, :]
    nb_unknown[:, 1:] |= unknown[:, :-1]
    nb_unknown[:, :-1] |= unknown[:, 1:]
    fr = free & nb_unknown
    fr[0, :] = fr[-1, :] = fr[:, 0] = fr[:, -1] = False
    labels, n = ndimage.label(fr, structure=np.ones((3, 3)))
    out = []
    if n == 0:
        return out
    min_cells = max(1, int(round(min_size_m / g.res)))
    cells_all = np.argwhere(labels > 0)                       # row-major, as np.argwhere(labels == k)
    lab = labels[cells_all[:, 0], cells_all[:, 1]]
    order = np.argsort(lab, kind='stable')
    cells_all, lab = cells_all[order], lab[order]
    bounds = np.searchsorted(lab, np.arange(1, n + 2))
    for k in range(n):
        cells = cells_all[bounds[k]:bounds[k + 1]]
        if len(cells) < min_cells:
            continue
        cr, cc = cells.mean(axis=0)
        i = int(np.argmin((cells[:, 0] - cr) ** 2 + (cells[:, 1] - cc) ** 2))
        rep = (int(cells[i, 0]), int(cells[i, 1]))
        out.append(Frontier(cells, g.to_xy(cr, cc), rep, len(cells) * g.res))
    return out


def extract(grid, xp, plan_grid=None):
    """Central frontier extractor. Frontiers, information gain and open unknown space come from the merged grid
    only. Reachability (free_like, clearance, turning-loop space) comes from plan_grid when given: the /map_planning
    copy on the same cells (launch argument planning_map), so filled gaps never count as explored space."""
    frontiers = find_frontiers(grid, xp.min_frontier_size)
    free_like, open_unknown = effective_free(grid)
    if plan_grid is not None:
        if plan_grid.state.shape != grid.state.shape:
            raise ValueError(f'plan_grid {plan_grid.state.shape} is not on the cells of grid {grid.state.shape}')
        free_like, _ = effective_free(plan_grid)
    reach = grid if plan_grid is None else plan_grid
    clearance = ndimage.distance_transform_edt(free_like) * grid.res
    fm = FrontierMap(grid, frontiers, free_like, clearance, loop_centre_mask(reach, free_like, xp))
    fm.plan_grid = plan_grid
    fm.gain_m2 = [info_gain_m2(open_unknown, grid, f.rep) for f in frontiers]
    fm.keys = [frontier_key(f) for f in frontiers]
    fm.open_unknown = open_unknown
    return fm


CURVE_CELLS = 1500     # goal cells per frontier whose loop is computed: the cheapest without it (2 ms per frontier)
VIEW_SLACK_RAD = 0.35  # PROVISIONAL [rad] 20 deg: half the camera's view (43 deg) minus the heading error at a goal (13 deg mean, n1_rgbd_w2)
LOS_CHUNK = 256        # rays per batch in rank(): the cheapest goal is usually among the first few hundred


def line_of_sight_many(state, starts, b):
    """frontiers.line_of_sight(g, start, b) for every row of starts (k, 2) int cells at once: True where no OCCUPIED
    cell lies on the segment. Same samples as line_of_sight: n = max(|dr|, |dc|) + 1 points of numpy.linspace,
    rounded with numpy.rint (the last sample is b exactly, as in linspace)."""
    r0 = starts[:, 0].astype(float)
    c0 = starts[:, 1].astype(float)
    r1, c1 = float(b[0]), float(b[1])
    n = np.maximum(np.abs(r1 - r0), np.abs(c1 - c0)).astype(int) + 1
    j = np.arange(int(n.max()))[None, :]
    div = np.maximum(n - 1, 1)[:, None]
    rs = r0[:, None] + j * ((r1 - r0)[:, None] / div)
    cs = c0[:, None] + j * ((c1 - c0)[:, None] / div)
    last = j == (n - 1)[:, None]
    valid = j < n[:, None]
    rs = np.rint(np.where(valid, np.where(last, r1, rs), r0[:, None])).astype(int)
    cs = np.rint(np.where(valid, np.where(last, c1, cs), c0[:, None])).astype(int)
    return ~((state[rs, cs] == OCCUPIED) & valid).any(axis=1)


def sees_frontier(fm, i, cells):
    """line_of_sight_many(grid, cells, frontier i), remembered per map: whether a cell sees a frontier does not depend on the robot.
    Run n7_factory_w2 2026-12-22: in the cooperative phase seven robots tested the same cells behind walls, 3.4 s per decision."""
    known = fm.__dict__.setdefault('seen_from', {}).setdefault(i, np.zeros(fm.grid.state.shape, np.int8))   # 1 sees it, 2 not
    r, c = cells[:, 0], cells[:, 1]
    new = known[r, c] == 0
    if new.any():
        known[r[new], c[new]] = np.where(line_of_sight_many(fm.grid.state, cells[new], fm.frontiers[i].rep), 1, 2)
    return known[r, c] == 1


def known_blind(fm, i, cells):
    """True for the cells already known not to see frontier i (sees_frontier)."""
    known = fm.__dict__.get('seen_from', {}).get(i)
    return np.zeros(len(cells), bool) if known is None else known[cells[:, 0], cells[:, 1]] == 2


def pocket(state, cells, res):
    """The unknown floor right behind the frontier cells: up to INTO_DEEP_M of way through unknown cells, not along things that are known.
    Farther in it is mostly the inside of a thing whose side nobody has seen yet, and a robot sent to look at that sees no floor."""
    way = (state == UNKNOWN) & ~ndimage.binary_dilation(state == OCCUPIED, np.ones((3, 3), bool))
    start = np.zeros(state.shape, bool)
    start[cells[:, 0], cells[:, 1]] = True
    return ndimage.binary_dilation(start, np.ones((3, 3), bool), iterations=int(INTO_DEEP_M / res), mask=way | start) & way


def look_into(fm, i):
    """How much of the unknown floor round frontier i can be seen from where: (share per cell of the map, -1 where not computed; middle (x, y) of that floor)
    or None. Unknown floor lets look through. Remembered per map: it does not depend on the robot.
    n7_ware2 and n7_ware_v1 2026-12-25: the unknown floor between two rows of pallets lies in their shadow. rank() asked only whether a place sees the
    edge of it: the last looks before it was given up saw 0 to 60 % of it, places near by up to 90 %."""
    memo = fm.__dict__.setdefault('into', {})
    if i in memo:
        return memo[i]
    memo[i], g, (h, w) = None, fm.grid, fm.grid.state.shape
    points = np.argwhere(pocket(g.state, fm.frontiers[i].cells, g.res))
    if not len(points):
        return None
    middle = points.mean(0)
    points = points[np.linspace(0, len(points) - 1, min(INTO_POINTS, len(points))).astype(int)]
    places = np.argwhere(fm.free_like[::INTO_STEP, ::INTO_STEP]) * INTO_STEP
    places = places[np.hypot(*(places - middle).T) * g.res <= INTO_FAR_M]
    share, ahead = np.zeros(len(places)), np.arctan2(*(middle - places).T)
    for p in points:
        d, off = np.hypot(*(p - places).T) * g.res, np.arctan2(*(p - places).T) - ahead
        ok = np.flatnonzero((d >= INTO_CLOSE_M) & (d <= INTO_FAR_M) & (np.abs(np.arctan2(np.sin(off), np.cos(off))) <= INTO_HALF_RAD))
        if len(ok):
            share[ok] += line_of_sight_many(g.state, places[ok], tuple(p))
    out = np.full((h, w), -1.0, np.float32)
    out[places[:, 0], places[:, 1]] = share / len(points)
    memo[i] = out, g.to_xy(*middle)
    return memo[i]


def seen_share(fm, i, goal, clearance) -> float:
    """What goal (x, y) sees of the unknown floor round frontier i, as a share of what the best place with that clearance sees.
    1 when no place sees much of it: a look from elsewhere would bring nothing either."""
    got = look_into(fm, i)
    best = 0.0 if got is None else float(got[0][fm.clearance >= clearance].max(initial=0.0))
    if best < INTO_LEAST:
        return 1.0
    r, c = fm.grid.to_cell(*goal[:2])
    here = got[0][max(0, r - INTO_STEP + 1):r + INTO_STEP, max(0, c - INTO_STEP + 1):c + INTO_STEP]
    return min(1.0, max(0.0, float(here.max(initial=0.0))) / best)


def _goal_cells(fm, pose, mates, xp, blacklist=()):
    """Candidate goal cells for one robot at pose: (g, cand, cx, cy, geo) with cand the [row, col] cells that are
    reachable (geodesic on known-free cells with corridor clearance), clear, far enough, outside the two minimum turning
    circles and not black-listed; None if the robot's cell is not safe or there is no candidate. Shared by rank and
    visit_goal (the geometry rank always used)."""
    g = fm.grid
    free = (g if fm.plan_grid is None else fm.plan_grid).state == FREE
    h, w = free.shape
    rr, cc = np.mgrid[0:h, 0:w]
    X, Y = g.ox + (cc + 0.5) * g.res, g.oy + (rr + 0.5) * g.res
    lx, ly, lyaw = pose
    safe = fm.free_like & (fm.clearance >= xp.corridor_clearance)
    for tx, ty in mates:
        safe &= (X - tx) ** 2 + (Y - ty) ** 2 > xp.teammate_radius ** 2
    safe |= free & ((X - lx) ** 2 + (Y - ly) ** 2 <= 0.35 ** 2)
    lr, lc = g.to_cell(lx, ly)
    if not g.inside(lr, lc) or not safe[lr, lc]:
        return None
    geo = geodesic_distance(safe, g.res, (lr, lc))
    goal_ok = np.isfinite(geo) & (fm.clearance >= xp.goal_clearance) & \
        ((X - lx) ** 2 + (Y - ly) ** 2 >= xp.min_goal_distance ** 2)
    for bx, by in blacklist:
        goal_ok &= (X - bx) ** 2 + (Y - by) ** 2 > xp.blacklist_radius ** 2
    for side in (1.0, -1.0):
        cx0 = lx - side * xp.turn_radius * math.sin(lyaw)
        cy0 = ly + side * xp.turn_radius * math.cos(lyaw)
        goal_ok &= (X - cx0) ** 2 + (Y - cy0) ** 2 > (xp.turn_radius + xp.turn_margin) ** 2
    cand = np.argwhere(goal_ok)
    if cand.size == 0:
        return None
    cx = g.ox + (cand[:, 1] + 0.5) * g.res
    cy = g.oy + (cand[:, 0] + 0.5) * g.res
    return g, cand, cx, cy, geo


def can_reach_a_goal(fm, pose, mates, xp):
    """False: no goal cell at all can be reached from the robot's place on this map (black lists do not count)."""
    return _goal_cells(fm, pose, mates, xp) is not None


def rank(fm, pose, mates, xp, blacklist=(), gain_weight=GAIN_WEIGHT, gains=None, _scalar_los=False,
         prefer=None, outside=None, prefer_view=None, only=None,
         face=False, min_hop=0.0, closer=(), curve_radius=0.0, reverse=False, taken=None, taken_cost=0.0, into=()):
    """Cost of every frontier of fm for one robot at pose (x, y, yaw): {index: (cost, goal)}.

    Same geometry as Stage 1 select_goal (known-free reachability with corridor clearance, goal within
    view distance with line of sight, outside the two minimum turning circles, room for a turning loop,
    heading = direction of travel), so Ackermann limits decide reachability. cost = path cost
    (geodesic + 0.5 view distance + turn penalty) - gain_weight * information gain. gains: per-frontier gain to use
    instead of fm.gain_m2 (the discounted gain); None = fm.gain_m2. Line of sight is tested LOS_CHUNK candidate goals
    at a time in order of path cost (line_of_sight_many); _scalar_los: one ray at a time as before (tests only).
    prefer (owner 2026-12-21, "goal inside the region"): None = unchanged. A function (xs, ys) -> bool array: for
    each frontier the goal is searched first among the preferred cells, then, if none sees the frontier, among all
    cells; such a frontier's index is added to the set outside (if given).
    prefer_view (owner 2026-12-21 evening, "each robot fully covers its region"): when no preferred cell within
    view_distance sees the frontier, preferred cells up to prefer_view [m] are tried before falling back (the LiDAR
    sees 12 m; run n7_helper1_r2: aisles between the crates were only visible from farther than 8 m). None = off.
    face (forward camera, sensor:=rgbd): the goal heading looks at the frontier, not along the way there; the Nav2 plan
    ends with that heading. False (360 deg LiDAR): the direction of travel, unchanged.
    curve_radius [m] (with face; 0 = off): the way counts with the loop it needs to arrive with that heading, and the heading may
    be turned by VIEW_SLACK_RAD away from the frontier if that makes the loop shorter (curves.py).
    min_hop [m]: among the spots that see a frontier, one at least this far along the way is preferred (a shorter drive
    costs the difference), because every goal also costs planning, reservation and settle time. It only picks the spot:
    the cost of the frontier stays the plain path cost. 0 = unchanged.
    closer: frontier indices that a robot has already looked at from a goal and that are still there: a spot within
    CLOSER_VIEW_M is searched first (the gap between two crates was looked at two or three times from 5 m, 15 s each).
    into: frontier indices whose unknown floor may lie in a shadow: where the usual place sees less than INTO_LOOK of it, one that looks into it
    (look_into, INTO_SHARE), heading to its middle.
    reverse: the robot has a reverse gear: a goal without room for a turning loop is allowed and costs NO_LOOP_M more. hall_test 2026-12-23: a robot in
    an aisle of 1.8 m got no goal at all and the mission ended as complete.
    taken, taken_cost: as in view_goal; they change which frontier a robot prefers, not the spot from which it looks at it.
    only: frontier indices to rank (None = all). The others are left out of the result; the ranked ones do not change."""
    out = {}
    gains = fm.gain_m2 if gains is None else gains
    if not fm.frontiers or (only is not None and not only):
        return out
    cells = _goal_cells(fm, pose, mates, xp, blacklist)
    if cells is None:
        return out
    g, cand, cx, cy, geo = cells
    lx, ly, lyaw = pose
    pref = None if prefer is None else np.asarray(prefer(cx, cy), bool)

    def pick(idx, f, i, middle=None):
        if idx.size and not _scalar_los and middle is None:
            idx = idx[~known_blind(fm, i, cand[idx])]
        if idx.size == 0:
            return None
        fx, fy = middle or g.to_xy(*f.rep)
        heading = np.arctan2(fy - cy[idx], fx - cx[idx]) if face else np.arctan2(cy[idx] - ly, cx[idx] - lx)
        loopable = _can_loop_many(g, fm.loop_ok, cx[idx], cy[idx], heading, xp.turn_radius)
        tight = np.zeros(idx.size) if not reverse else np.where(loopable, 0.0, NO_LOOP_M)
        if not reverse:
            idx, heading, tight = idx[loopable], heading[loopable], tight[loopable]
        if idx.size == 0:
            return None
        extra = 0.5 * np.hypot(cx[idx] - fx, cy[idx] - fy) + tight     # beside the way: half the distance that is seen, not driven
        if face and curve_radius > 0:
            way = geo[cand[idx, 0], cand[idx, 1]]
            least = way + extra + np.maximum(0.0, min_hop - way)              # the loop only adds to this
            if idx.size > CURVE_CELLS:
                keep = np.argpartition(least, CURVE_CELLS)[:CURVE_CELLS]
                idx, heading, extra = idx[keep], heading[keep], extra[keep]
            heading, loop = curves.best_heading(pose, cx[idx], cy[idx], heading, curve_radius, VIEW_SLACK_RAD)
        turn = np.abs(np.arctan2(np.sin(heading - lyaw), np.cos(heading - lyaw))) / math.pi
        path_cost = geo[cand[idx, 0], cand[idx, 1]] + extra + (loop if face and curve_radius > 0 else xp.turn_penalty * turn)
        order = np.argsort(path_cost + np.maximum(0.0, min_hop - geo[cand[idx, 0], cand[idx, 1]]))
        if middle is not None:
            k = order[0]
        elif _scalar_los:
            seen = (k for k in order if line_of_sight(g, (int(cand[idx[k], 0]), int(cand[idx[k], 1])), f.rep))
            k = next(seen, None)
        else:
            k = None
            for s in range(0, order.size, LOS_CHUNK):
                ks = order[s:s + LOS_CHUNK]
                vis = sees_frontier(fm, i, cand[idx[ks]])
                if vis.any():
                    k = ks[int(np.argmax(vis))]
                    break
        if k is None:
            return None
        j = idx[k]
        gx, gy = float(cx[j]), float(cy[j])
        return float(path_cost[k]), (gx, gy, float(heading[k]))

    for i, f in enumerate(fm.frontiers):
        if only is not None and i not in only:
            continue
        fx, fy = g.to_xy(*f.rep)
        idx = np.flatnonzero(np.hypot(cx - fx, cy - fy) <= xp.view_distance)
        got = None
        if i in closer:
            near = idx[np.hypot(cx[idx] - fx, cy[idx] - fy) <= CLOSER_VIEW_M]
            got = pick(near if pref is None else near[pref[near]], f, i)
        if got is None and pref is not None:
            got = pick(idx[pref[idx]], f, i)
            if got is None and prefer_view is not None and prefer_view > xp.view_distance:
                far = np.flatnonzero((np.hypot(cx - fx, cy - fy) <= prefer_view) & pref)
                got = pick(far, f, i)
        if got is None:
            got = pick(idx, f, i)
            if got is not None and pref is not None and outside is not None:
                outside.add(i)
        if i in into and (got is None or seen_share(fm, i, got[1], xp.goal_clearance) < INTO_LOOK) and (dark := look_into(fm, i)) is not None:
            share = dark[0][cand[:, 0], cand[:, 1]]
            if share.size and share.max() >= INTO_LEAST:
                got = pick(np.flatnonzero(share >= INTO_SHARE * share.max()), f, i, dark[1]) or got
        if got is not None:
            over = way_over(geo, g.to_cell(*got[1][:2]), taken, g.res) if taken is not None and taken_cost > 0 else 0.0
            out[i] = (got[0] + taken_cost * over - gain_weight * gains[i], got[1])
    return out


def visit_goal(fm, pose, mates, xp, prefer, blacklist=()):
    """Visit order (owner 2026-12-21): the reachable goal cell (rank's geometry, room for a turning loop) among the
    preferred cells (prefer(xs, ys) -> bool array) that is nearest along the known-free path, as (x, y, heading), or
    None. Used when a robot's region has nothing left to explore but no robot has been inside it."""
    cells = _goal_cells(fm, pose, mates, xp, blacklist)
    if cells is None:
        return None
    g, cand, cx, cy, geo = cells
    lx, ly, _ = pose
    idx = np.flatnonzero(np.asarray(prefer(cx, cy), bool))
    if idx.size == 0:
        return None
    heading = np.arctan2(cy[idx] - ly, cx[idx] - lx)
    loopable = _can_loop_many(g, fm.loop_ok, cx[idx], cy[idx], heading, xp.turn_radius)
    idx, heading = idx[loopable], heading[loopable]
    if idx.size == 0:
        return None
    k = int(np.argmin(geo[cand[idx, 0], cand[idx, 1]]))
    return float(cx[idx[k]]), float(cy[idx[k]]), float(heading[k])


PASS_EXIT_TRIES = 3    # goals at the end of a narrow aisle before a robot in it is treated like any other
PASS_HOP_M = 2.0       # [m] when the goal at the end did not work, or the map shows nothing new, the robot goes on by this much on the middle line. With
#                        the real Nav2 planner on 7 maps of n7_fast2 one of 10 ways was refused, 3 cm too close to a spot that nobody had seen yet
MOVED_M = 0.3          # [m]
PASS_PAST = 1.5        # x PASS_HOP_M: one such step past the end of what is known of the aisle, to look again from there; a second one leads out of it
PASS_SAME_M = 0.5      # [m] a goal in an aisle this close to one without a path is the same place: no path there either. 6 robots in Gazebo and offline runs
#                        got the same place three times, 15 s apart, and never a path; robot4 of n7_ware_v3 (2026-12-26) kept its aisle closed for 41 s
PASS_ON_M = 0.5        # [m] so much farther must be known before a robot in an aisle whose end nobody knows drives on
PASS_SIDE_M = 0.6      # [m] two aisles are the same one when their lines lie this close, point the same way or back,
PASS_TURN = math.radians(20.0)
PASS_JUMP_M = 1.5      # [m] a robot was in the whole aisle when it never moved on by more than this between two of its positions there
PASS_AHEAD_M = 6.0     # [m] ... and overlap; one with an unknown end is taken this much longer
PASS_SHARE = 0.9       # of the cells of a rest of unknown floor that must lie in the aisle


def same_aisle(a, b) -> bool:
    """Two offers of views.plan that lead through the same narrow aisle, in the same direction or opposite ones."""
    if abs(math.remainder(a['yaw'] - b['yaw'], math.pi)) > PASS_TURN:
        return False
    ux, uy = math.cos(a['yaw']), math.sin(a['yaw'])

    def on(p):
        dx, dy = p[0] - a['via'][0], p[1] - a['via'][1]
        return dx * ux + dy * uy, dx * -uy + dy * ux

    def span(o):
        s = [on(o['from'])[0], on((o['x'], o['y']))[0]]
        if o['open']:
            s.append(s[1] + math.copysign(PASS_AHEAD_M, s[1] - s[0]))
        return min(s), max(s)
    (a0, a1), (b0, b1) = span(a), span(b)
    return abs(on(b['via'])[1]) <= PASS_SIDE_M and min(a1, b1) - max(a0, b0) > 0.0


def beside_aisle(o, p, near_m: float) -> bool:
    """p lies in the aisle of this offer or at most near_m beside it."""
    ux, uy = math.cos(o['yaw']), math.sin(o['yaw'])
    end = (o['x'] - o['from'][0]) * ux + (o['y'] - o['from'][1]) * uy + (PASS_AHEAD_M if o['open'] else 0.0)
    along = (p[0] - o['via'][0]) * ux + (p[1] - o['via'][1]) * uy
    start = (o['from'][0] - o['via'][0]) * ux + (o['from'][1] - o['via'][1]) * uy
    return start - near_m <= along <= start + end + near_m and abs((p[0] - o['via'][0]) * -uy + (p[1] - o['via'][1]) * ux) <= near_m


def in_aisle(o, f, grid, near_m: float) -> bool:
    """Nearly all of this frontier lies in the aisle of this offer: a rest of it, however long, and not the edge of the hall behind it."""
    cells = f.cells[::max(1, len(f.cells) // 20)]                    # 20 of them, evenly spread
    return beside_aisle(o, f.centroid, near_m) and sum(beside_aisle(o, grid.to_xy(*c), near_m) for c in cells) >= PASS_SHARE * len(cells)


class AislePass:
    """One robot's drive through a narrow aisle (views.ViewMap.aisles): first to its middle, or as far as it is known, then out at the other end. With one
    goal at the end the planner takes the wide aisle next to it, where every metre costs half as much (offline: three times, no photo of the wall)."""

    def __init__(self, offer, line_up: bool = False):
        """line_up: first to the open floor in front of the aisle, looking into it. The direct way to its middle can cut the corner of the rack
        (offline 2026-12-24: 'path too narrow', and nobody got in)."""
        self.offer, self.inside, self.tries, self.since, self.line_up = offer, False, PASS_EXIT_TRIES, None, line_up
        self.hop, self.no_way = False, None                           # no_way: the last goal inside, when no path led there
        self.start, self.far = offer['from'], 0.0                    # [m] so far along the aisle it was driven, from its mouth

    def at(self, pose) -> None:
        """Every position of the robot. Only what it drives inside the aisle counts: offline (2026-12-24) robots turned round at the middle, took the way
        outside to the far end, and the wall behind them had no photo."""
        ux, uy = math.cos(self.offer['yaw']), math.sin(self.offer['yaw'])
        dx, dy = pose[0] - self.offer['via'][0], pose[1] - self.offer['via'][1]
        along = (pose[0] - self.start[0]) * ux + (pose[1] - self.start[1]) * uy
        if abs(dy * ux - dx * uy) <= PASS_SIDE_M and self.far < along <= self.far + PASS_JUMP_M:
            self.far = along

    def update(self, aisles) -> None:
        """What is known of the aisle by now: the newest list of views.plan."""
        same = [o for o in aisles if abs(math.remainder(o['yaw'] - self.offer['yaw'], 2 * math.pi)) <= PASS_TURN and same_aisle(self.offer, o)]
        if same:
            self.offer = max(same, key=lambda o: (not o['open'], o['gain']))

    def goal(self, pose=None):
        """(x, y, yaw), or None: the robot (pose) is as far in as it can see, or was not let out PASS_EXIT_TRIES times."""
        o = self.offer
        if not self.inside:
            return *(o['from'] if self.line_up else o['via']), o['yaw']
        if self.tries <= 0:
            return None
        if o['open'] and (o['x'] - pose[0]) * math.cos(o['yaw']) + (o['y'] - pose[1]) * math.sin(o['yaw']) < PASS_ON_M:
            return None
        if self.tries < PASS_EXIT_TRIES and math.dist(pose[:2], (o['x'], o['y'])) > 1.5 * PASS_HOP_M:
            return self.on(pose)
        self.hop = False
        return o['x'], o['y'], o['yaw']

    def on(self, pose):
        """PASS_HOP_M farther on the middle line of the aisle, or None after too many goals that did not work, or more than one step past its known end
        (offline mission in the warehouse, 2026-12-26: a rest between two pallets was taken for an aisle, robot6 took 6 steps through the hall, the team
        waited 151 s)."""
        o, self.hop = self.offer, True
        ux, uy = math.cos(o['yaw']), math.sin(o['yaw'])
        s = (pose[0] - o['via'][0]) * ux + (pose[1] - o['via'][1]) * uy + PASS_HOP_M
        if s > (o['x'] - o['via'][0]) * ux + (o['y'] - o['via'][1]) * uy + PASS_PAST * PASS_HOP_M:
            self.hop = False
            return None
        return (o['via'][0] + s * ux, o['via'][1] + s * uy, o['yaw']) if self.inside and self.tries > 0 else None

    def closed(self, goal) -> bool:
        """The planner has just said that no path leads there."""
        return self.no_way is not None and math.dist(goal[:2], self.no_way) <= PASS_SAME_M

    def result(self, reached: bool, now: float = 0.0, blocked: bool = False, no_way=None) -> str:
        """The last goal is over: 'out' (it came out at the far end), 'around' (it is there, but took a way outside), 'inside' (it needs
        goal() next, with a map newer than now; also when it stands lined up in front) or 'gave up' (never got in). blocked: by a teammate, which
        makes way meanwhile: half a try. no_way: the goal, when the planner found no path to it."""
        self.since, self.no_way = now, None if no_way is None else tuple(no_way[:2])
        if self.line_up and reached:
            self.line_up = False
            return 'inside'
        if not self.inside:
            self.inside = reached
            return 'inside' if reached else 'gave up'
        if reached and self.hop:
            return 'inside'
        if reached and not self.offer['open']:
            return 'out' if self.far >= math.dist(self.start, (self.offer['x'], self.offer['y'])) - PASS_JUMP_M else 'around'
        self.tries -= 0 if reached else 0.5 if blocked else 1
        return 'inside'


def way_to_place(pose, place):
    """[m] in a straight line from pose to a place, both (x, y, heading). A car that is already near it but does not have it ahead must drive away first
    (run_up_goal) and come back."""
    d = math.dist(pose[:2], place[:2])
    if d > RUN_UP_NEAR_M:
        return d
    off = max(abs(math.remainder(a - pose[2], 2 * math.pi)) for a in (place[2], math.atan2(place[1] - pose[1], place[0] - pose[0])))
    return d if d >= RUN_UP_M[0] and off <= RUN_UP_AHEAD else d + sum(RUN_UP_M)


def way_of_nearest_mate(place, robot, poses, goals, skip=()):
    """[m] way_to_place of the teammate that can be first at the place: from where it stands, or over the goal that it is driving to.
    place: (x, y, heading), poses: {robot: (x, y, heading)}, goals: the same of the driving ones; skip: teammates that do not count. inf without one."""
    ways = [way_to_place(p, place) if goals.get(n) is None else math.dist(p[:2], goals[n][:2]) + way_to_place(goals[n], place)
            for n, p in poses.items() if n != robot and n not in skip]
    return min(ways, default=math.inf)


class Movement:
    """How long has a robot stood where it is? (MOVED_M: less is the drift of its position)"""

    def __init__(self):
        self.since = {}                          # robot -> (x, y, time) when it was last seen somewhere else

    def add(self, robot, x, y, now):
        if robot not in self.since or math.dist(self.since[robot][:2], (x, y)) > MOVED_M:
            self.since[robot] = (x, y, now)

    def still_s(self, robot, now) -> float:
        return now - self.since[robot][2] if robot in self.since else math.inf


class DrivenFloor:
    """Which robot drove over which square of floor (SQUARE_M, as the overlap is measured: eval/mission_metrics.py)."""

    def __init__(self):
        self.by = {}

    def add(self, robot, x, y):
        self.by.setdefault((int(x // SQUARE_M), int(y // SQUARE_M)), set()).add(robot)

    def of_mates(self, robot, g):
        """Grid (rows x cols of g): True where only teammates drove so far. Over such floor a drive of this robot is a second drive."""
        out = np.zeros(g.state.shape, bool)
        for (i, j), who in self.by.items():
            if robot not in who:
                (r0, c0), (r1, c1) = g.to_cell(i * SQUARE_M + 1e-6, j * SQUARE_M + 1e-6), g.to_cell((i + 1) * SQUARE_M + 1e-6, (j + 1) * SQUARE_M + 1e-6)
                out[max(0, r0):max(0, r1), max(0, c0):max(0, c1)] = True
        return out


def way_over(geo, cell, there, res) -> float:
    """[m] of the shortest way to cell that lead over the cells of the grid there. geo: distance from the robot to every cell."""
    (r, c), over = cell, 0.0
    while geo[r, c] > 0:
        r0, c0 = max(0, r - 1), max(0, c - 1)
        box = geo[r0:r + 2, c0:c + 2]
        k = int(box.argmin())
        n = r0 + k // box.shape[1], c0 + k % box.shape[1]
        if n == (r, c):
            break
        over += (geo[r, c] - geo[n]) * bool(there[r, c])
        r, c = n
    return float(over)


def view_goal(fm, pose, mates, xp, offers, at_m, head_start_m, blacklist=(), per_m=0.0, limits=None, left=None, taken=None, taken_cost=0.0):
    """Picture round (views.py): the offer [{'x', 'y', 'yaw', 'gain'}, ...] with the most gain per metre of way that this robot can reach, as
    (index, (x, y, yaw), way [m]), or None. A place that brings less than per_m facets per metre of way is not worth it (taken floor counts more, see
    below). That a car can leave the place again has been checked by views.py. An offer with 'from' is a narrow aisle that is passed from there to
    (x, y): only for a robot that is nearer to 'from'. From the other side it would have to turn in the aisle. Its goals come from AislePass.
    limits: longest way [m] per offer; a place farther away than that is left to a teammate, and its index goes into the list left.
    taken: grid of the floor that only teammates drove over (DrivenFloor.of_mates); a metre of it counts as 1 + taken_cost metres."""
    cells = _goal_cells(fm, pose, mates, xp, blacklist)
    if cells is None or not offers:
        return None
    g, cand, cx, cy, geo = cells
    best = None
    for i, o in enumerate(offers):
        if 'from' in o:
            (r, c), (r2, c2) = g.to_cell(*o['from']), g.to_cell(o['x'], o['y'])
            if not g.inside(r, c) or not np.isfinite(geo[r, c]) or not o['open'] and g.inside(r2, c2) and geo[r2, c2] < geo[r, c]:
                continue
            way, goal = float(geo[r, c]) + math.dist(o['from'], (o['x'], o['y'])), AislePass(o).goal()
        else:
            d = np.hypot(cx - o['x'], cy - o['y'])
            k = int(d.argmin())
            if d[k] > at_m:
                continue
            (r, c), goal = cand[k], (float(cx[k]), float(cy[k]), float(o['yaw']))
            way = float(geo[r, c])
        cost = way if taken is None or taken_cost <= 0 else way + taken_cost * way_over(geo, (int(r), int(c)), taken, g.res)
        if o['gain'] < per_m * cost:
            continue
        if limits is not None and cost > limits[i]:
            if left is not None:
                left.append(i)
            continue
        worth = o['gain'] / (cost + head_start_m)
        if best is None or worth > best[0]:
            best = (worth, i, goal, way)
    return None if best is None else best[1:]


def run_up_goal(fm, pose, mates, xp, offers, blacklist=()):
    """Picture round: the robot stands at an offered place, or beside it, but looks elsewhere. A car cannot turn on the spot, so it drives away first:
    to a spot RUN_UP_M from the place that looks at it over free floor, the nearest one from which it arrives about in the wanted direction.
    offers: [{'x', 'y', 'yaw', ...}]. (index of the offer, (x, y, heading), way [m]) or None."""
    cells = _goal_cells(fm, pose, mates, xp, blacklist)
    if cells is None:
        return None
    g, cand, cx, cy, geo = cells
    way = geo[cand[:, 0], cand[:, 1]]
    safe = fm.free_like & (fm.clearance >= xp.corridor_clearance)
    best = None
    for i, o in enumerate(offers):
        if 'from' in o or math.dist((o['x'], o['y']), pose[:2]) > RUN_UP_NEAR_M:
            continue
        dx, dy = o['x'] - cx, o['y'] - cy
        d, to = np.hypot(dx, dy), np.arctan2(dy, dx)
        off = np.abs(np.angle(np.exp(1j * (to - o['yaw']))))
        cost = way + RUN_UP_TURN_M * off
        ring = np.flatnonzero((d >= RUN_UP_M[0]) & (d <= RUN_UP_M[1]))
        for k in ring[np.argsort(cost[ring])]:
            if best is not None and cost[k] >= best[0]:
                break
            t = np.arange(0.0, d[k], g.res)
            r = np.floor((cy[k] + np.sin(to[k]) * t - g.oy) / g.res).astype(int)
            c = np.floor((cx[k] + np.cos(to[k]) * t - g.ox) / g.res).astype(int)
            if safe[r, c].all():
                best = (float(cost[k]), i, (float(cx[k]), float(cy[k]), float(to[k])), float(way[k]))
                break
    return None if best is None else best[1:]


def _dist_to_polyline(xs, ys, pts):
    """Distance of every point (xs, ys) to the polyline through pts [(x, y), ...] (one point: to that point)."""
    best = np.full(np.shape(xs), np.inf)
    for (ax, ay), (bx, by) in zip(pts, pts[1:] or pts, strict=False):
        dx, dy = bx - ax, by - ay
        n = dx * dx + dy * dy
        s = np.zeros_like(best) if n == 0 else np.clip(((xs - ax) * dx + (ys - ay) * dy) / n, 0.0, 1.0)
        best = np.minimum(best, np.hypot(xs - ax - s * dx, ys - ay - s * dy))
    return best


def make_way_goal(fm, pose, mates, xp, route, prefer=None, blacklist=(), clear_m=TRANSIT_RADIUS):
    """Where a parked robot moves so that a teammate can pass (n7_final_r4 2026-12-21: the geometric target of
    sector_division.make_way_target had no Nav2 path): the nearest reachable goal cell (rank's geometry, room for a
    turning loop) at least clear_m from route [(x, y), ...] (the teammate's way) and from every parked teammate,
    among the preferred cells first, else among all. (x, y, heading) or None."""
    cells = _goal_cells(fm, pose, mates, xp, blacklist)
    if cells is None:
        return None
    g, cand, cx, cy, geo = cells
    ok = _dist_to_polyline(cx, cy, list(route)) >= clear_m
    for mx, my in mates:
        ok &= np.hypot(cx - mx, cy - my) >= clear_m
    first = ok if prefer is None else ok & np.asarray(prefer(cx, cy), bool)
    for mask in ([first] if prefer is None else [first, ok]):
        idx = np.flatnonzero(mask)
        if idx.size == 0:
            continue
        heading = np.arctan2(cy[idx] - pose[1], cx[idx] - pose[0])
        loopable = _can_loop_many(g, fm.loop_ok, cx[idx], cy[idx], heading, xp.turn_radius)
        idx, heading = idx[loopable], heading[loopable]
        if idx.size:
            k = int(np.argmin(geo[cand[idx, 0], cand[idx, 1]]))
            return float(cx[idx[k]]), float(cy[idx[k]]), float(heading[k])
    return None


class GoalAreaBlacklist:
    """Per robot: goal positions that failed for that robot (REJECTED, ABORTED, lease expired). rank() keeps goals out
    of blacklist_radius around each. Cleared on that robot's next SUCCEEDED (unchanged). expiry_s > 0 (allocator
    parameter blacklist_expiry_s, owner 2026-12-19): an entry also expires expiry_s [sim s] after it was added, so a
    robot with no success is never starved (u2: robot2 had 6 refusals and then no candidate for 230 s).
    expiry_s <= 0: never expires (the earlier behaviour). for_s: this entry's own, shorter life (a goal BLOCKED by a
    teammate says nothing about the place: run n7_rel_r5 2026-12-22 closed a region with 3.5 m of frontier left because
    its robot's blocked goal area stayed closed for 120 s)."""

    def __init__(self, names, expiry_s=0.0):
        self.expiry_s = float(expiry_s)
        self.entries = {n: [] for n in names}             # robot -> [(x, y, t_end)]

    def add(self, robot, xy, t, for_s=None):
        life = for_s if for_s is not None else self.expiry_s if self.expiry_s > 0 else math.inf
        self.entries[robot].append((float(xy[0]), float(xy[1]), float(t) + life))

    def clear(self, robot):
        self.entries[robot] = []

    def active(self, robot, now):
        self.entries[robot] = [e for e in self.entries[robot] if now < e[2]]
        return [(x, y) for x, y, _ in self.entries[robot]]


class FrontierBlacklist:
    """Per robot: frontier keys (key_of(centroid)) that robot aborted on. A key stays black-listed for that robot
    until its next SUCCEEDED, the same lifetime as the goal-area black-list (allocator.py). Bug fix (owner,
    2026-12-19): the goal-area black-list (blacklist_radius 0.75 m) misses a frontier whose next goal lies further
    away, so robot2 got frontier (16.94, 7.63) five times in a row after Nav2 aborts (phase2_rerun/r2).
    Off unless enabled (allocator parameter abort_blacklists_frontier). clear(): the robot stands somewhere else now (a nudge,
    a make-way move): what failed from the old place may work from here (allocator.forgive)."""
    RESULTS = ('ABORTED',)

    def __init__(self, enabled=False):
        self.enabled, self.keys = bool(enabled), {}

    def on_result(self, robot, key, result):
        if result == 'SUCCEEDED':
            self.keys.pop(robot, None)
        elif self.enabled and result in self.RESULTS:
            self.keys.setdefault(robot, set()).add(tuple(key))

    def clear(self, robot):
        self.keys.pop(robot, None)

    def allowed(self, robot, fm, indices):
        bad = self.keys.get(robot, set())
        return [i for i in indices if tuple(fm.keys[i]) not in bad]


REFUSALS_MAX = 4       # PROVISIONAL: refusals of one frontier by one robot before it gets another one, if there is one
REFUSED_FOR_S = 60.0   # PROVISIONAL [s]


class RefusalLimit:
    """Per robot: frontiers for which its goals were REJECTED again and again (no path from where it stands). Run n7_factory_w2
    2026-12-22: robot7 got 12 goals in a row for one frontier, a new spot each time, none with a path; that took 90 s. A success of the
    robot clears it (it stands somewhere else then)."""

    def __init__(self):
        self.count, self.until = {}, {}

    def on_result(self, robot, key, result, now):
        if result == 'SUCCEEDED':
            self.count.pop(robot, None)
            self.until.pop(robot, None)
        elif result == 'REJECTED':
            n = self.count.setdefault(robot, {})
            n[tuple(key)] = n.get(tuple(key), 0) + 1
            if n[tuple(key)] >= REFUSALS_MAX:
                n[tuple(key)] = 0
                self.until.setdefault(robot, {})[tuple(key)] = now + REFUSED_FOR_S

    def prefer_others(self, robot, keys, cands, now):
        """cands {frontier index: ...} without the refused frontiers, or unchanged when nothing else is left."""
        bad = {k for k, t in self.until.get(robot, {}).items() if t > now}
        rest = {i: c for i, c in cands.items() if tuple(keys[i]) not in bad}
        return rest or cands


class HiddenFloor:
    """How much unknown floor lies behind a gap, inside the hall. info_gain_m2 counts all unknown cells within 5 m, also those outside the walls and
    those of another piece behind a rack. Made once per map."""

    def __init__(self, grid):
        self.grid, unknown = grid, grid.state == UNKNOWN
        n = round(OUTLINE_M / grid.res)
        known = ndimage.binary_closing(np.pad(~unknown, 2 * n), np.ones((3, 3), bool), iterations=n)
        self.inside = ndimage.binary_fill_holes(known)[2 * n:-2 * n, 2 * n:-2 * n]
        self.pieces = ndimage.label(unknown)[0]

    def m2(self, at) -> float:
        g, (r, c) = self.grid, self.grid.to_cell(*at[:2])
        n = int(HIDDEN_FAR_M / g.res) + 1
        rows, cols = slice(max(0, r - n), r + n + 1), slice(max(0, c - n), c + n + 1)
        piece = self.pieces[rows, cols]
        d = np.hypot((np.arange(rows.start, rows.start + piece.shape[0]) - r)[:, None], np.arange(cols.start, cols.start + piece.shape[1]) - c) * g.res
        near = np.unique(piece[(d <= HIDDEN_NEAR_M) & (piece > 0)])
        return float((np.isin(piece, near) & (piece > 0) & self.inside[rows, cols] & (d <= HIDDEN_FAR_M)).sum()) * g.res ** 2


class SpentPlaces:
    """Places where going again brings nothing, for the whole team. A gap of 9 x 0.9 m between a rack and a wall of the factory is too narrow to turn in and
    the camera sees 6 m: a piece in its middle stays unknown from outside (views.ViewMap.aisles sends one robot through). It moves a little with every
    look, so neither its key nor a black-listed goal catches it. Gazebo,
    2026-12-24: the last 122 s of n7_pictures_real1 were 11 goals to that gap, the last 76 s of real2 five; offline up to ten goals, 20 m of way each.
    A small frontier is spent when enough goals were already given for one within SPENT_NEAR_M of it."""

    def __init__(self):
        self.tries = []                                     # (centroid, weight)

    def add(self, centroid, result: str) -> None:
        weight = SPENT_WEIGHT.get(result, 0.0)
        if weight:
            self.tries.append((tuple(centroid[:2]), weight))

    def take_back(self, centroid, result: str) -> None:
        """This try does not count: the robot could not have gone anywhere."""
        entry = (tuple(centroid[:2]), SPENT_WEIGHT.get(result, 0.0))
        if entry in self.tries:
            self.tries.remove(entry)

    def looks(self, where) -> float:
        """Goals given for a rest whose centroid fulfils where(centroid)."""
        return sum(w for c, w in self.tries if where(c))

    def is_spent(self, centroid, size_m: float, enough: float = SPENT_TRIES) -> bool:
        return size_m <= SPENT_SIZE_M and \
            self.looks(lambda c: math.dist(c, centroid[:2]) <= SPENT_NEAR_M) >= enough


class Closed:
    """How long every given-up frontier was. One that has grown REOPEN_M beyond that is another piece of work: it is offered again.
    Gazebo 2026-12-24: one given up as a small rest was 7.5 m long later, with 14 m2 behind it, and nobody was sent.
    The longest length counts, so one that only flickers is not reopened."""

    def __init__(self):
        self.size = {}                                      # frontier key -> [m] longest while it was closed

    def reopens(self, key, size_m: float) -> bool:
        """Called in every round for a closed frontier."""
        if size_m >= self.size.setdefault(key, size_m) + REOPEN_M:
            self.size[key] = size_m
            return True
        return False


def offered(fm, exhausted, registry, robot, gains=None, skip=()):
    """Indices of frontiers robot may be given: enough unknown space beyond them (otherwise the area is
    already observed), not given up after repeated visits, and not owned by another robot. gains: as in rank.
    skip: robots whose claims do not count (ClaimRegistry.owner_near)."""
    gains = fm.gain_m2 if gains is None else gains
    out = []
    for i, f in enumerate(fm.frontiers):
        if gains[i] < MIN_GAIN_M2 or exhausted(fm.keys[i]):
            continue
        if registry.owner_near(f.centroid, ignore=robot, skip=skip):
            continue
        out.append(i)
    return out


def assign(cands, fm, radius=CLAIM_RADIUS, same_area=None):
    """Greedy global assignment. cands {robot: {frontier index: (cost, goal)}} -> [(robot, index, cost, goal)].
    Cheapest pair first; a robot gets one frontier; once a frontier is given, every frontier within
    `radius` of it (and of its goal) is closed to the other robots in the same round. same_area: as in ClaimRegistry."""
    pairs = sorted((c, r, i, goal) for r, d in cands.items() for i, (c, goal) in d.items())
    done, taken, out = set(), [], []
    for c, r, i, goal in pairs:
        if r in done:
            continue
        cen = fm.frontiers[i].centroid
        def keep(other, own=r):
            return radius if same_area is None or same_area(own, other) else min(radius, TRANSIT_RADIUS)
        if any(math.hypot(cen[0] - p[0], cen[1] - p[1]) < keep(other)
               or math.hypot(goal[0] - p[0], goal[1] - p[1]) < keep(other) for other, p in taken):
            continue
        done.add(r)
        taken += [(r, cen), (r, goal[:2])]
        out.append((r, i, c, goal))
    return out


class PlateauStop:
    """Stop when the explored area has not grown by more than `eps` for `window` simulated seconds, once
    at least `min_attempts` goals have been attempted. Same definition for any team size."""

    def __init__(self, eps_m2=2.0, window_s=180.0, min_attempts=5):
        self.eps, self.window, self.min_attempts = eps_m2, window_s, min_attempts
        self.ref_value, self.ref_time = None, None

    def update(self, t, area_m2, attempts):
        """t: sim seconds since team start. Returns True when the run should stop."""
        if self.ref_value is None or area_m2 > self.ref_value + self.eps:
            self.ref_value, self.ref_time = area_m2, t
        return attempts >= self.min_attempts and t - self.ref_time >= self.window


COMPLETION_TICKS = 30   # [coordinator ticks, 1 Hz] owner's decision 2026-12-19 (gap-closure Phase 1, item 3)


SETTLED_TICKS = 3      # of them at least so many, however long nobody has had a goal before (report 'quiet_s')
ALL_DONE_TICKS = 10    # the same when every region of the division is closed and no work is left beyond them: two map updates
#                        (map_update_interval 5 s) for a late frontier. Before: 30 s of waiting at the end of every mission


class CompletionStop:
    """Mission complete: for `ticks` consecutive allocator ticks (its /team/allocator_status reports) the allocator
    offered no frontier to any idle robot (every remaining frontier observed, exhausted, or black-listed for every
    robot that could take it) AND no robot was driving. Uses only the allocator's report and the robots' status: no
    ground truth, no coverage. Counting reports, not wall or coordinator ticks, keeps the rule independent of how long
    an allocator tick takes (4.5 s in the warehouse, Phase 2 check g2).
    A report with 'all_done' (strategy sector_division: every region is closed) needs only ALL_DONE_TICKS, and the seconds 'quiet_s' that nobody has
    had a goal count for them: n7_ware_v1 2026-12-25 stood still for 17 s and then waited these 10 s as well."""

    def __init__(self, ticks=COMPLETION_TICKS):
        self.ticks = ticks
        self.streak = 0
        self.last_report_t = None

    def update(self, t, report, report_t, robots_driving):
        """t: now [sim s]; report: last allocator status {'extracted', 'candidates'} or None, received at report_t;
        robots_driving: one bool per robot. A report counts once. Returns True when the mission is complete."""
        if any(robots_driving):
            self.streak = 0
        elif report is not None and report_t is not None and report_t != self.last_report_t:
            self.last_report_t = report_t
            quiet = report.get('extracted') and report.get('candidates') == 0
            self.streak = self.streak + 1 if quiet else 0
        done = report is not None and report.get('all_done')
        need = max(SETTLED_TICKS, ALL_DONE_TICKS - int(report.get('quiet_s') or 0)) if done else self.ticks
        return self.streak >= min(need, self.ticks)


def timing(ms):
    """{'ticks', 'mean_ms', 'p95_ms', 'max_ms'} of a list of durations [ms] (p95: nearest rank below)."""
    t = sorted(ms)
    if not t:
        return {'ticks': 0}
    return {'ticks': len(t), 'mean_ms': round(sum(t) / len(t), 1), 'p95_ms': round(t[int(0.95 * (len(t) - 1))], 1),
            'max_ms': round(t[-1], 1)}


def known_free_m2(data, res):
    """Explored free area [m^2] of an occupancy array (free = 0..64)."""
    a = np.asarray(data, np.int16)
    return float(np.count_nonzero((a >= 0) & (a < 65))) * res * res
