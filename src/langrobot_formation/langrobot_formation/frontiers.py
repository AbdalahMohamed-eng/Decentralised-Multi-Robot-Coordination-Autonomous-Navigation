"""Frontier detection and formation-aware goal selection on the SLAM occupancy grid.

Pure numpy/scipy (no ROS), unit-tested offline (test/test_swarm.py).

Frontier = known-free cell 4-adjacent to unknown space; frontier cells are grouped
8-connected into clusters and small clusters are dropped.

A cluster is only worth a goal if the LEADER WITH ITS COLUMN can safely go there:
  * reachable  : connected to the leader through known-free cells with at least
                 ``corridor_clearance`` to any non-free (occupied OR unknown) cell, avoiding the
                 followers (the column behind the leader blocks the way back);
  * turnable   : from the goal pose (heading = direction of travel) the leader can drive a full
                 loop of minimum radius to the left OR to the right: no OCCUPIED cell within
                 turn_radius + loop_margin of the loop centre, and at most ``loop_max_unknown`` of
                 the loop disk unexplored (a room seen only through a doorway still qualifies; a
                 pose facing a wall does not). A forward-only leader with a column behind it is
                 therefore not parked facing a wall or in a dead end (regression, Gazebo run 4);
                 the goal cell itself needs ``goal_clearance``;
  * observable : the goal is within ``view_distance`` of the frontier with a free line of sight,
                 so the LiDAR maps it without driving into the narrow part itself;
  * drivable   : the goal is outside the leader's two minimum turning circles (forward-only
                 Ackermann cannot reach points inside them without a loop) and its heading is the
                 direction of travel (the LiDAR sees 360 deg, so the goal need not face the frontier;
                 a heading that faces the frontier is often infeasible for Smac Hybrid at short range).
Narrow passages and dead ends are therefore mapped from their entrance and never entered when
they are narrower than the clearance limits. Clusters that fail every candidate are reported as
"unreachable" and do not prevent completion.
"""
import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage
from scipy.signal import fftconvolve

from langrobot_formation.prior_map import geodesic_distance

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


@dataclass
class ExploreParams:
    min_frontier_size: float = 0.5
    goal_clearance: float = 0.6
    corridor_clearance: float = 0.35
    view_distance: float = 6.0
    min_goal_distance: float = 1.5       # do not pick goals right next to the leader
    teammate_radius: float = 0.4
    free_threshold: int = 25             # occupancy value <= this = free
    occupied_threshold: int = 65
    turn_penalty: float = 4.0            # [m] cost for a goal straight behind the leader
    turn_radius: float = 0.8             # leader minimum turning radius (Smac minimum_turning_radius)
    turn_margin: float = 0.3             # goals must be this far outside the turning circles
    loop_margin: float = 0.3             # robot half width + margin around the loop circle
    loop_max_unknown: float = 0.7        # max unexplored fraction of the loop disk (no mapped obstacle allowed)
    size_gain: float = 0.3               # [m of cost per m of frontier] (capped)
    blacklist_radius: float = 0.75


@dataclass
class Frontier:
    cells: np.ndarray                    # (n, 2) rows/cols
    centroid: tuple                      # (x, y) map frame
    rep: tuple                           # frontier cell closest to the centroid (r, c)
    size_m: float
    goal: tuple = None                   # (x, y, yaw) or None
    cost: float = math.inf
    reason: str = ''                     # why it has no goal


@dataclass
class OccGrid:
    state: np.ndarray                    # UNKNOWN / FREE / OCCUPIED per cell (h, w)
    res: float
    ox: float
    oy: float

    @staticmethod
    def from_msg_data(data, width, height, res, ox, oy, free_thr=25, occ_thr=65, pad=0.3):
        """Grid from OccupancyGrid data, padded with ``pad`` metres of UNKNOWN on every side:
        SLAM grows its map only as far as it has seen, so free space that reaches the edge of the
        grid borders unexplored space and must produce a frontier (regression, Gazebo run 3)."""
        a = np.asarray(data, dtype=np.int16).reshape(height, width)
        n = int(math.ceil(pad / res))
        st = np.full((height + 2 * n, width + 2 * n), UNKNOWN, dtype=np.uint8)
        core = st[n:n + height, n:n + width]
        core[(a >= 0) & (a <= free_thr)] = FREE
        core[a >= occ_thr] = OCCUPIED
        return OccGrid(st, float(res), float(ox) - n * res, float(oy) - n * res)

    def to_cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def to_xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.state.shape[0] and 0 <= c < self.state.shape[1]


def effective_free(g):
    """(free_like, open_unknown). Unknown SPECKLES (1-2 cells wide, e.g. between diverging LiDAR
    beams inside observed space) count as free; only unknown regions that survive a 3x3
    morphological opening (3x3) are real unexplored space."""
    unknown = g.state == UNKNOWN
    open_unknown = ndimage.binary_opening(unknown, structure=np.ones((3, 3)))
    return (g.state == FREE) | (unknown & ~open_unknown), open_unknown


def find_frontiers(g, min_size_m):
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
    min_cells = max(1, int(round(min_size_m / g.res)))
    for k in range(1, n + 1):
        cells = np.argwhere(labels == k)
        if len(cells) < min_cells:
            continue
        cr, cc = cells.mean(axis=0)
        i = int(np.argmin((cells[:, 0] - cr) ** 2 + (cells[:, 1] - cc) ** 2))
        rep = (int(cells[i, 0]), int(cells[i, 1]))
        out.append(Frontier(cells, g.to_xy(cr, cc), rep, len(cells) * g.res))
    return out


def frontier_key(f, cell=0.75):
    """Stable identity of a frontier across map updates (its centroid on a coarse grid), used to
    count selection attempts: a frontier that stays after max attempts (e.g. seen only partly
    through a narrow door) is given up."""
    return round(f.centroid[0] / cell), round(f.centroid[1] / cell)


def line_of_sight(g, a, b):
    """True if no OCCUPIED cell lies on the segment a -> b (row, col).

    Unexplored cells do not block the view: a LiDAR beam passes through space that simply has
    not been observed yet (and observes it). Requiring every cell to be mapped FREE made frontiers
    seen down a sparsely mapped corridor unreachable (regression, Gazebo run 5)."""
    (r0, c0), (r1, c1) = a, b
    n = int(max(abs(r1 - r0), abs(c1 - c0))) + 1
    rs = np.rint(np.linspace(r0, r1, n)).astype(int)
    cs = np.rint(np.linspace(c0, c1, n)).astype(int)
    return not bool(np.any(g.state[rs, cs] == OCCUPIED))


@dataclass
class Selection:
    goal: tuple = None                   # (x, y, yaw) map frame
    frontier: Frontier = None
    frontiers: list = field(default_factory=list)
    reachable_mask: np.ndarray = None
    clearance: np.ndarray = None
    free_like: np.ndarray = None


def select_goal(g, leader_pose, teammates, p, blacklist=(), skip=None):
    """Best exploration goal for the leader.

    leader_pose (x, y, yaw) map frame; teammates [(x, y)]; blacklist [(x, y)] goal areas that
    failed; skip(frontier) -> True to ignore a frontier (too many failed attempts)."""
    sel = Selection()
    frontiers = find_frontiers(g, p.min_frontier_size)
    sel.frontiers = frontiers
    if not frontiers:
        return sel
    free_like, _ = effective_free(g)
    free = g.state == FREE
    clearance = ndimage.distance_transform_edt(free_like) * g.res   # to occupied / unexplored
    sel.clearance = clearance
    sel.free_like = free_like
    loop_ok = loop_centre_mask(g, free_like, p)
    h, w = free.shape
    rr, cc = np.mgrid[0:h, 0:w]
    X = g.ox + (cc + 0.5) * g.res
    Y = g.oy + (rr + 0.5) * g.res
    lx, ly, lyaw = leader_pose
    safe = free_like & (clearance >= p.corridor_clearance)
    for tx, ty in teammates:
        safe &= (X - tx) ** 2 + (Y - ty) ** 2 > p.teammate_radius ** 2
    safe |= free & ((X - lx) ** 2 + (Y - ly) ** 2 <= 0.35 ** 2)   # the leader's own cell
    lr, lc = g.to_cell(lx, ly)
    if not g.inside(lr, lc) or not safe[lr, lc]:
        for f in frontiers:
            f.reason = 'leader not localised in free space'
        return sel
    geo = geodesic_distance(safe, g.res, (lr, lc))
    reach = np.isfinite(geo)
    sel.reachable_mask = reach
    goal_ok = reach & (clearance >= p.goal_clearance) & \
        ((X - lx) ** 2 + (Y - ly) ** 2 >= p.min_goal_distance ** 2)
    for bx, by in blacklist:
        goal_ok &= (X - bx) ** 2 + (Y - by) ** 2 > p.blacklist_radius ** 2
    for side in (1.0, -1.0):                    # left / right minimum turning circles
        cx0 = lx - side * p.turn_radius * math.sin(lyaw)
        cy0 = ly + side * p.turn_radius * math.cos(lyaw)
        goal_ok &= (X - cx0) ** 2 + (Y - cy0) ** 2 > (p.turn_radius + p.turn_margin) ** 2
    cand_rc = np.argwhere(goal_ok)
    best = None
    for f in frontiers:
        if skip is not None and skip(f):
            f.reason = 'max attempts reached'
            continue
        if cand_rc.size == 0:
            f.reason = 'no reachable goal cell with enough clearance'
            continue
        fx, fy = g.to_xy(*f.rep)
        cx = g.ox + (cand_rc[:, 1] + 0.5) * g.res
        cy = g.oy + (cand_rc[:, 0] + 0.5) * g.res
        d_view = np.hypot(cx - fx, cy - fy)
        near = d_view <= p.view_distance
        if not near.any():
            f.reason = 'no safe goal within view distance'
            continue
        idx = np.flatnonzero(near)
        heading = np.arctan2(cy[idx] - ly, cx[idx] - lx)
        loopable = _can_loop_many(g, loop_ok, cx[idx], cy[idx], heading, p.turn_radius)
        if not loopable.any():
            f.reason = 'no goal with room for a turning loop within view distance'
            continue
        idx, heading = idx[loopable], heading[loopable]
        turn = np.abs(np.arctan2(np.sin(heading - lyaw), np.cos(heading - lyaw))) / math.pi
        cost = geo[cand_rc[idx, 0], cand_rc[idx, 1]] + 0.5 * d_view[idx] + p.turn_penalty * turn
        found = False
        for k in np.argsort(cost):            # all candidates, cheapest first (no truncation)
            j = idx[k]
            if line_of_sight(g, (int(cand_rc[j, 0]), int(cand_rc[j, 1])), f.rep):
                gx, gy = float(cx[j]), float(cy[j])
                f.goal = (gx, gy, math.atan2(gy - ly, gx - lx))   # heading = direction of travel
                f.cost = float(cost[k]) - p.size_gain * min(f.size_m, 5.0)
                found = True
                break
        if not found:
            f.reason = 'no line of sight from a safe goal'
            continue
        if best is None or f.cost < best.cost:
            best = f
    if best is not None:
        sel.goal, sel.frontier = best.goal, best
    return sel


def loop_centre_mask(g, free_like, p):
    """Cells that can be the centre of a full minimum-radius loop: no OCCUPIED cell within
    turn_radius + loop_margin, and at most loop_max_unknown of that disk unexplored."""
    need = p.turn_radius + p.loop_margin
    n = int(math.ceil(need / g.res))
    disk = (np.add.outer(np.arange(-n, n + 1) ** 2, np.arange(-n, n + 1) ** 2) <= n * n).astype(float)
    occ_clearance = ndimage.distance_transform_edt(g.state != OCCUPIED) * g.res
    unknown_frac = fftconvolve((~free_like).astype(float), disk, mode='same') / disk.sum()
    return (occ_clearance >= need) & (unknown_frac <= p.loop_max_unknown + 1e-6)


def _can_loop_many(g, loop_ok, xs, ys, yaws, turn_radius):
    """Vectorised: True where a left OR right loop centre of the pose is in loop_ok."""
    ok = np.zeros(len(xs), dtype=bool)
    h, w = loop_ok.shape
    for side in (1.0, -1.0):
        cx = xs - side * turn_radius * np.sin(yaws)
        cy = ys + side * turn_radius * np.cos(yaws)
        r = np.floor((cy - g.oy) / g.res).astype(int)
        c = np.floor((cx - g.ox) / g.res).astype(int)
        inside = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        hit = np.zeros(len(xs), dtype=bool)
        hit[inside] = loop_ok[r[inside], c[inside]]
        ok |= hit
    return ok


def path_is_safe(g, clearance, poses, min_clearance, ignore_start=0.4, free_like=None):
    """Every pose (x, y) of a planned path lies in known-free space with min_clearance.
    The first ``ignore_start`` metres are exempt (the leader may start next to its column).
    Returns (ok, first_bad_xy)."""
    travelled = 0.0
    prev = None
    for x, y in poses:
        if prev is not None:
            travelled += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
        if travelled < ignore_start:
            continue
        r, c = g.to_cell(x, y)
        if not g.inside(r, c) or clearance[r, c] < min_clearance or \
                not (free_like[r, c] if free_like is not None else g.state[r, c] == FREE):
            return False, (x, y)
    return True, None


def coverage(g, prior, prior_reach, world_to_map):
    """Fraction of the prior map's reachable free cells that SLAM mapped as known.
    world_to_map(x, y) -> (x, y) in the SLAM map frame."""
    rs, cs = np.nonzero(prior_reach)
    if rs.size == 0:
        return 0.0
    wx = prior.ox + (cs + 0.5) * prior.res
    wy = prior.oy + (rs + 0.5) * prior.res
    mx, my = world_to_map(wx, wy)
    r = np.floor((my - g.oy) / g.res).astype(int)
    c = np.floor((mx - g.ox) / g.res).astype(int)
    ok = (r >= 0) & (r < g.state.shape[0]) & (c >= 0) & (c < g.state.shape[1])
    known = np.zeros(rs.size, dtype=bool)
    known[ok] = g.state[r[ok], c[ok]] != UNKNOWN
    return float(known.mean())


def write_map(path_base, data, width, height, res, origin_xy, free_thr=25, occ_thr=65):
    """Write <base>.pgm + <base>.yaml in the nav2_map_server 'trinary' format."""
    import os
    a = np.asarray(data, dtype=np.int16).reshape(height, width)
    img = np.full(a.shape, 205, dtype=np.uint8)
    img[(a >= 0) & (a <= free_thr)] = 254
    img[a >= occ_thr] = 0
    img = np.flipud(img)                      # PGM row 0 is the top (max y)
    os.makedirs(os.path.dirname(path_base) or '.', exist_ok=True)
    with open(path_base + '.pgm', 'wb') as fh:
        fh.write(f'P5\n# LangRobot explored map\n{width} {height}\n255\n'.encode())
        fh.write(img.tobytes())
    with open(path_base + '.yaml', 'w') as fh:
        fh.write(f'image: {os.path.basename(path_base)}.pgm\nmode: trinary\nresolution: {res}\n'
                 f'origin: [{origin_xy[0]}, {origin_xy[1]}, 0.0]\nnegate: 0\n'
                 f'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return path_base + '.yaml'
