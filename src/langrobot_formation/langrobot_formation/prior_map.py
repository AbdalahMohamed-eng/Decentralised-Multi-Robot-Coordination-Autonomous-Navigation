"""Simulation-only prior obstacle map, rasterised from the Gazebo world SDF.

USED FOR (simulation only):
  * random deployment: spawn poses must be collision free and connected to the assembly point;
  * swarm assembly: the followers have no sensors, so their assembly paths are planned on this
    known map (on hardware this would be a previously built map plus a positioning system);
  * evaluation: exploration coverage = mapped free area / reachable free area of this map.
NOT USED FOR the exploration itself: the leader builds the map with its LiDAR and SLAM Toolbox,
and the frontier explorer only reads the SLAM /map.

Supported SDF geometry: <box> and <cylinder> collisions of inline <model>s (yaw-only poses),
whose height range intersects the robot's height band. <include>d models (meshes) are skipped;
list them as ``extra_obstacles`` (boxes) in the swarm config instead.
"""
import math
import random
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


def geodesic_distance(mask, res, start_rc):
    """Shortest 8-connected path length [m] from start_rc to every True cell of mask
    (inf where unreachable or outside mask)."""
    h, w = mask.shape
    idx = -np.ones((h, w), dtype=np.int64)
    cells = np.flatnonzero(mask.ravel())
    idx.ravel()[cells] = np.arange(cells.size)
    field = np.full((h, w), np.inf)
    r, c = start_rc
    if not (0 <= r < h and 0 <= c < w) or idx[r, c] < 0:
        return field
    rows, cols, data = [], [], []
    for dr, dc, cost in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2))):
        r0, r1 = (0, h - dr) if dr >= 0 else (-dr, h)
        c0, c1 = (0, w - dc) if dc >= 0 else (-dc, w)
        a = idx[r0:r1, c0:c1]
        b = idx[r0 + dr:r1 + dr, c0 + dc:c1 + dc]
        m = (a >= 0) & (b >= 0)
        rows.append(a[m])
        cols.append(b[m])
        data.append(np.full(int(m.sum()), cost * res))
    A = csr_matrix((np.concatenate(data), (np.concatenate(rows), np.concatenate(cols))),
                   shape=(cells.size, cells.size))
    field.ravel()[cells] = dijkstra(A, directed=False, indices=int(idx[r, c]))
    return field


def _pose(el):
    """(x, y, z, yaw) of an SDF <pose> child of el (roll/pitch ignored)."""
    p = el.find('pose') if el is not None else None
    if p is None or not (p.text or '').strip():
        return 0.0, 0.0, 0.0, 0.0
    v = [float(t) for t in p.text.split()]
    v += [0.0] * (6 - len(v))
    return v[0], v[1], v[2], v[5]


def _compose(a, b):
    ax, ay, az, ayaw = a
    bx, by, bz, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return ax + c * bx - s * by, ay + s * bx + c * by, az + bz, ayaw + byaw


def parse_sdf_obstacles(sdf_path, z_band=(0.02, 0.5)):
    """List of obstacles in world coordinates:
    ('box', x, y, yaw, size_x, size_y) or ('cyl', x, y, radius)."""
    root = ET.parse(sdf_path).getroot()
    world = root.find('world')
    out = []
    for model in world.findall('model'):
        mp = _pose(model)
        for link in model.findall('link'):
            lp = _compose(mp, _pose(link))
            for col in link.findall('collision'):
                cx, cy, cz, cyaw = _compose(lp, _pose(col))
                geom = col.find('geometry')
                if geom is None:
                    continue
                box, cyl = geom.find('box'), geom.find('cylinder')
                if box is not None:
                    sx, sy, sz = [float(t) for t in box.find('size').text.split()]
                    if cz + sz / 2 < z_band[0] or cz - sz / 2 > z_band[1]:
                        continue
                    out.append(('box', cx, cy, cyaw, sx, sy))
                elif cyl is not None:
                    r = float(cyl.find('radius').text)
                    ln = float(cyl.find('length').text)
                    if cz + ln / 2 < z_band[0] or cz - ln / 2 > z_band[1]:
                        continue
                    out.append(('cyl', cx, cy, r))
    return out


class GridMap:
    """Boolean occupancy grid (True = obstacle) in a 2D frame with metric helpers."""

    def __init__(self, occ, resolution, origin):
        self.occ = occ.astype(bool)
        self.res = float(resolution)
        self.ox, self.oy = float(origin[0]), float(origin[1])
        self.h, self.w = self.occ.shape
        # Distance [m] from each cell centre to the nearest obstacle cell (0 inside obstacles).
        self.clearance = ndimage.distance_transform_edt(~self.occ) * self.res

    def world_to_cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def cell_to_world(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.h and 0 <= c < self.w

    def clearance_at(self, x, y):
        r, c = self.world_to_cell(x, y)
        if not self.inside(r, c):
            return 0.0
        return float(self.clearance[r, c])

    def with_extra_obstacles(self, discs):
        """Copy with extra circular obstacles [(x, y, radius)] (e.g. parked teammates)."""
        occ = self.occ.copy()
        rr, cc = np.mgrid[0:self.h, 0:self.w]
        for x, y, rad in discs:
            r0, c0 = self.world_to_cell(x, y)
            n = int(math.ceil(rad / self.res)) + 1
            r1, r2 = max(0, r0 - n), min(self.h, r0 + n + 1)
            c1, c2 = max(0, c0 - n), min(self.w, c0 + n + 1)
            if r1 >= r2 or c1 >= c2:
                continue
            wx = self.ox + (cc[r1:r2, c1:c2] + 0.5) * self.res
            wy = self.oy + (rr[r1:r2, c1:c2] + 0.5) * self.res
            occ[r1:r2, c1:c2] |= (wx - x) ** 2 + (wy - y) ** 2 <= rad ** 2
        return GridMap(occ, self.res, (self.ox, self.oy))


def rasterize(obstacles, bounds, resolution=0.05, extra_boxes=()):
    """GridMap of the obstacles inside bounds = (xmin, ymin, xmax, ymax) [world]."""
    xmin, ymin, xmax, ymax = bounds
    w = int(math.ceil((xmax - xmin) / resolution))
    h = int(math.ceil((ymax - ymin) / resolution))
    occ = np.zeros((h, w), dtype=bool)
    cc, rr = np.meshgrid(np.arange(w), np.arange(h))
    X = xmin + (cc + 0.5) * resolution
    Y = ymin + (rr + 0.5) * resolution
    items = list(obstacles) + [('box', b[0], b[1], b[2], b[3], b[4]) for b in extra_boxes]
    for ob in items:
        if ob[0] == 'box':
            _, x, y, yaw, sx, sy = ob
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = X - x, Y - y
            u, v = c * dx + s * dy, -s * dx + c * dy
            # Half a cell of slack so thin walls (8 cm) are never lost between cell centres.
            occ |= (np.abs(u) <= sx / 2 + resolution / 2) & (np.abs(v) <= sy / 2 + resolution / 2)
        else:
            _, x, y, r = ob
            occ |= (X - x) ** 2 + (Y - y) ** 2 <= (r + resolution / 2) ** 2
    # The border of the grid counts as an obstacle (nothing is known outside the bounds).
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    return GridMap(occ, resolution, (xmin, ymin))


def load_prior_map(world_sdf, bounds, resolution=0.05, extra_boxes=()):
    return rasterize(parse_sdf_obstacles(world_sdf), bounds, resolution, extra_boxes)


# ---------------------------------------------------------------- formation geometry
def column_slots(rendezvous, num_followers, spacing):
    """[(x, y, yaw)] for leader + followers of a straight column ending at the rendezvous."""
    x, y, yaw = rendezvous
    return [(x - k * spacing * math.cos(yaw), y - k * spacing * math.sin(yaw), yaw)
            for k in range(num_followers + 1)]


def reachable_mask(grid, start_xy, min_clearance):
    """Cells connected to start_xy through cells with clearance >= min_clearance."""
    free = grid.clearance >= min_clearance
    labels, _ = ndimage.label(free)
    r, c = grid.world_to_cell(*start_xy)
    if not grid.inside(r, c) or labels[r, c] == 0:
        return np.zeros_like(free)
    return labels == labels[r, c]


def validate_rendezvous(grid, slots, clearance, approach=1.2):
    """Raise ValueError unless the whole column (plus an approach lane behind it) is free."""
    x0, y0, yaw = slots[0]
    xl, yl, _ = slots[-1]
    length = math.hypot(x0 - xl, y0 - yl) + approach
    n = int(length / (grid.res / 2)) + 1
    for i in range(n + 1):
        d = length * i / n
        px, py = x0 - d * math.cos(yaw), y0 - d * math.sin(yaw)
        if grid.clearance_at(px, py) < clearance:
            raise ValueError(f'assembly column blocked at ({px:.2f}, {py:.2f}): clearance '
                             f'{grid.clearance_at(px, py):.2f} m < {clearance:.2f} m')


def sample_spawn_poses(grid, n, rng, region, clearance, min_separation, reach_mask=None,
                       keepout=(), max_tries=20000):
    """n collision-free random poses [(x, y, yaw)] in region = (xmin, ymin, xmax, ymax).

    Each pose: obstacle clearance >= clearance, inside reach_mask (if given), at least
    min_separation from every other pose, outside the keep-out segments
    [((x1, y1), (x2, y2), half_width)] (the assembly column)."""
    xmin, ymin, xmax, ymax = region
    poses = []
    tries = 0
    while len(poses) < n:
        tries += 1
        if tries > max_tries:
            raise RuntimeError(f'could only place {len(poses)}/{n} robots in {region} '
                               f'(clearance {clearance} m, separation {min_separation} m)')
        x, y = rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)
        if grid.clearance_at(x, y) < clearance:
            continue
        if reach_mask is not None:
            r, c = grid.world_to_cell(x, y)
            if not reach_mask[r, c]:
                continue
        if any(math.hypot(x - p[0], y - p[1]) < min_separation for p in poses):
            continue
        if any(_dist_to_segment(x, y, a, b) < hw for a, b, hw in keepout):
            continue
        poses.append((x, y, rng.uniform(-math.pi, math.pi)))
    return poses


def _dist_to_segment(px, py, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def deployment(cfg, world_sdf, seed):
    """Random deployment from a swarm config dict. Returns (poses, grid, slots): poses[0] is
    the leader. Deterministic for a given seed."""
    a = cfg['assembly']
    pm = cfg['prior_map']
    grid = load_prior_map(world_sdf, pm['bounds'], pm.get('resolution', 0.05),
                          [tuple(b) for b in pm.get('extra_obstacles', [])])
    n_f = int(cfg.get('num_followers', 6))
    slots = column_slots(tuple(a['rendezvous']), n_f, float(a['spacing']))
    validate_rendezvous(grid, slots, float(a['column_clearance']))
    d = cfg['deployment']
    reach = reachable_mask(grid, slots[0][:2], float(a['plan_clearance']))
    keep = [((slots[0][0], slots[0][1]),
             (slots[-1][0] - 1.0 * math.cos(slots[0][2]), slots[-1][1] - 1.0 * math.sin(slots[0][2])),
             float(d.get('column_keepout', 0.6)))]
    rng = random.Random(int(seed))
    poses = sample_spawn_poses(grid, n_f + 1, rng, d.get('region', pm['bounds']),
                               float(d['clearance']), float(d['min_separation']), reach, keep)
    return poses, grid, slots
