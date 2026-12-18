"""ROS-free occupancy-grid maths for the 1/2/7-robot mapping experiment.

Cell values follow nav_msgs/OccupancyGrid: UNKNOWN=-1, FREE=0, OCC=100.
Arrays are indexed [row=y, col=x]; cell (r, c) covers x in [c*res, (c+1)*res).

Everything here is deterministic and has no ROS dependency, so it can be unit-tested
anywhere. It is NOT evidence that anything works in Gazebo.
"""
from collections import deque

import numpy as np
from scipy import ndimage

UNKNOWN, FREE, OCC = -1, 0, 100
_N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def new_map(shape):
    return np.full(shape, UNKNOWN, dtype=np.int8)


def raycast_scan(truth, res, xy, n_rays=360, max_range=12.0):
    """Simulated 2D LiDAR on a ground-truth grid. Returns (free_cells, occ_cells), each (K, 2)
    int arrays of (row, col). Rays stop at the first occupied cell or the grid border."""
    step = res * 0.5
    ang = np.linspace(0.0, 2 * np.pi, n_rays, endpoint=False)
    rng = np.arange(step, max_range, step)
    xs = xy[0] + np.outer(np.cos(ang), rng)
    ys = xy[1] + np.outer(np.sin(ang), rng)
    cc = np.floor(xs / res).astype(int)
    rr = np.floor(ys / res).astype(int)
    h, w = truth.shape
    outside = (cc < 0) | (cc >= w) | (rr < 0) | (rr >= h)
    hit = outside.copy()
    inside = ~outside
    hit[inside] = truth[rr[inside], cc[inside]] == OCC
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), rng.size)
    keep = np.arange(rng.size)[None, :] < first[:, None]
    free = np.unique(np.stack([rr[keep], cc[keep]], axis=1), axis=0)
    rows = np.where(first < rng.size)[0]
    occ = np.stack([rr[rows, first[rows]], cc[rows, first[rows]]], axis=1)
    occ = occ[(occ[:, 0] >= 0) & (occ[:, 0] < h) & (occ[:, 1] >= 0) & (occ[:, 1] < w)]
    return free, np.unique(occ, axis=0) if len(occ) else occ


def integrate_scan(robot_map, free, occ):
    """Write a scan into a robot's map. Occupied evidence is never overwritten by free."""
    m = robot_map
    if len(free):
        r, c = free[:, 0], free[:, 1]
        m[r, c] = np.where(m[r, c] == OCC, OCC, FREE)
    if len(occ):
        m[occ[:, 0], occ[:, 1]] = OCC


def merge_maps(a, b):
    """Fuse two maps in a common frame. Unknown yields to known; FREE vs OCC conflicts resolve to
    OCC (conservative for navigation). Assumes aligned frames (known initial poses): drift between
    SLAM instances is NOT modelled."""
    out = a.copy()
    take_b = (a == UNKNOWN) & (b != UNKNOWN)
    out[take_b] = b[take_b]
    out[((a == FREE) & (b == OCC)) | ((a == OCC) & (b == FREE))] = OCC
    return out


def coverage(known_map, truth_free_reachable):
    """Fraction of the reachable ground-truth free cells that the map marks FREE."""
    n = truth_free_reachable.sum()
    return float(((known_map == FREE) & truth_free_reachable).sum() / n) if n else 1.0


def reachable_free(truth, start_rc):
    lab, _ = ndimage.label(truth == FREE, structure=np.ones((3, 3)))
    return lab == lab[start_rc]


def inflate(occ_mask, radius_cells):
    if radius_cells <= 0:
        return occ_mask
    k = 2 * radius_cells + 1
    yy, xx = np.mgrid[:k, :k]
    disk = (yy - radius_cells) ** 2 + (xx - radius_cells) ** 2 <= radius_cells ** 2
    return ndimage.binary_dilation(occ_mask, structure=disk)


def frontier_clusters(m, min_size=3):
    """Frontier = FREE cell 4-adjacent to UNKNOWN. Returns [(size, (row, col))] where the
    representative is the cluster member closest to the centroid."""
    unk = m == UNKNOWN
    near_unk = np.zeros_like(unk)
    near_unk[1:, :] |= unk[:-1, :]
    near_unk[:-1, :] |= unk[1:, :]
    near_unk[:, 1:] |= unk[:, :-1]
    near_unk[:, :-1] |= unk[:, 1:]
    fr = (m == FREE) & near_unk
    lab, n = ndimage.label(fr, structure=np.ones((3, 3)))
    out = []
    for i in range(1, n + 1):
        cells = np.argwhere(lab == i)
        if len(cells) < min_size:
            continue
        cen = cells.mean(axis=0)
        rep = cells[np.argmin(((cells - cen) ** 2).sum(axis=1))]
        out.append((len(cells), (int(rep[0]), int(rep[1]))))
    return out


def bfs_field(passable, start_rc):
    """8-connected BFS from start over `passable`. Returns (dist_cells, parent) with dist=-1 where
    unreachable. parent is an (H, W, 2) int array for path reconstruction."""
    h, w = passable.shape
    dist = np.full((h, w), -1, dtype=np.int32)
    parent = np.full((h, w, 2), -1, dtype=np.int32)
    if not passable[start_rc]:
        return dist, parent
    dist[start_rc] = 0
    q = deque([start_rc])
    while q:
        r, c = q.popleft()
        d = dist[r, c] + 1
        for dr, dc in _N8:
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and passable[nr, nc] and dist[nr, nc] < 0:
                dist[nr, nc] = d
                parent[nr, nc] = (r, c)
                q.append((nr, nc))
    return dist, parent


def path_to(parent, start_rc, goal_rc):
    path = [tuple(goal_rc)]
    while path[-1] != tuple(start_rc):
        p = tuple(int(v) for v in parent[path[-1]])
        if p[0] < 0:
            return []
        path.append(p)
    return path[::-1]


def choose_frontiers(robots, clusters, dist_fields, res, coordinate=True, sep_m=3.0):
    """Decentralised, rule-based assignment run identically by every robot on shared state.

    robots: list of robot ids in priority order. dist_fields[id] is that robot's BFS distance
    field. With coordinate=False every robot greedily takes its nearest frontier (baseline).
    With coordinate=True a robot skips frontiers within sep_m of a target already claimed by a
    higher-priority robot (so the team spreads out). This is a simple greedy rule, NOT CBBA, and
    has no formal optimality or consensus guarantee.
    Returns {robot_id: (row, col) or None}."""
    claimed, out = [], {}
    for rid in robots:
        best, best_cost = None, np.inf
        for size, rc in clusters:
            d = dist_fields[rid][rc]
            if d < 0:
                continue
            if coordinate and any(np.hypot(rc[0] - q[0], rc[1] - q[1]) * res < sep_m for q in claimed):
                continue
            cost = d * res - 0.05 * size * res  # prefer near and large frontiers
            if cost < best_cost:
                best, best_cost = rc, cost
        out[rid] = best
        if best is not None:
            claimed.append(best)
    return out
