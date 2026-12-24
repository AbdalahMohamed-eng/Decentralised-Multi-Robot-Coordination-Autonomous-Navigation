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
RUN_UP_TURN_M = 2.0    # [m per rad] a spot that arrives in the wanted direction may be this much farther away
MIN_GAIN_M2 = 2.0      # [m^2] below this the frontier borders an area that is already observed: not offered
GAIN_WEIGHT = 0.1      # [m of path cost per m^2 of information gain]
# Overlap reduction (feat/overlap-reduction). Off by default: the defaults above reproduce the 1/2/7 campaign exactly.
NO_LOOP_M = 3.0        # PROVISIONAL [m] what a goal without room for a turning circle costs a robot with a reverse gear: it backs out at 0.25 m/s
CLOSER_VIEW_M = 3.0    # PROVISIONAL [m] distance of the second look at a frontier (rank closer)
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
         face=False, min_hop=0.0, closer=(), curve_radius=0.0, reverse=False):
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
    reverse: the robot has a reverse gear: a goal without room for a turning loop is allowed and costs NO_LOOP_M more. hall_test 2026-12-23: a robot in
    an aisle of 1.8 m got no goal at all and the mission ended as complete.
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

    def pick(idx, f, i):
        if idx.size and not _scalar_los:
            idx = idx[~known_blind(fm, i, cand[idx])]
        if idx.size == 0:
            return None
        fx, fy = g.to_xy(*f.rep)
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
        if _scalar_los:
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
        if got is not None:
            out[i] = (got[0] - gain_weight * gains[i], got[1])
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


def view_goal(fm, pose, mates, xp, offers, at_m, head_start_m, blacklist=()):
    """Picture round (views.py): the offer [{'x', 'y', 'yaw', 'gain'}, ...] with the most gain per metre of way that this robot can reach, as
    (index, (x, y, yaw), way [m]), or None. That a car can leave the place again has been checked by views.py."""
    cells = _goal_cells(fm, pose, mates, xp, blacklist)
    if cells is None or not offers:
        return None
    g, cand, cx, cy, geo = cells
    best = None
    for i, o in enumerate(offers):
        d = np.hypot(cx - o['x'], cy - o['y'])
        k = int(d.argmin())
        if d[k] > at_m:
            continue
        way = float(geo[cand[k, 0], cand[k, 1]])
        worth = o['gain'] / (way + head_start_m)
        if best is None or worth > best[0]:
            best = (worth, i, (float(cx[k]), float(cy[k]), float(o['yaw'])), way)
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
        if math.dist((o['x'], o['y']), pose[:2]) > RUN_UP_NEAR_M:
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


ALL_DONE_TICKS = 10    # the same when every region of the division is closed and no work is left beyond them: two map updates
#                        (map_update_interval 5 s) for a late frontier. Before: 30 s of waiting at the end of every mission


class CompletionStop:
    """Mission complete: for `ticks` consecutive allocator ticks (its /team/allocator_status reports) the allocator
    offered no frontier to any idle robot (every remaining frontier observed, exhausted, or black-listed for every
    robot that could take it) AND no robot was driving. Uses only the allocator's report and the robots' status: no
    ground truth, no coverage. Counting reports, not wall or coordinator ticks, keeps the rule independent of how long
    an allocator tick takes (4.5 s in the warehouse, Phase 2 check g2).
    A report with 'all_done' (strategy sector_division: every region is closed) needs only ALL_DONE_TICKS."""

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
        return self.streak >= (min(ALL_DONE_TICKS, self.ticks) if done else self.ticks)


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
