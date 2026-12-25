"""Pure functions of the team mapping stack (no ROS). Nothing here reads a world file or ground truth."""
import math

import cv2
import numpy as np

# Robot names come from layouts.names(n) and start poses from config/start_layouts.yaml (layouts.py).

# Merge canvas: no bounds chosen in advance and nothing per world (owner, 2026-12-19). The merger's canvas is the
# union of the robots' local SLAM map extents (placed by the known spawn poses), on a lattice anchored at the map
# frame origin, growing and never shrinking (grow_canvas). CANVAS_ORIGIN / CANVAS_SIZE remain only as the default
# scoring canvas of eval/score.py for runs recorded before this change (their manifests hold their own canvas).
CANVAS_RES = 0.05
CANVAS_ORIGIN = (-20.0, -20.0)      # eval/score.py only
CANVAS_SIZE = (1400, 1200)          # eval/score.py only

UNKNOWN = -1
COMPLETED, NO_FRONTIER, STUCK, TIME_LIMIT = 'COMPLETED', 'NO_FRONTIER', 'STUCK', 'TIME_LIMIT'


def resample_into(canvas, data, res, origin, pose, canvas_res=CANVAS_RES, canvas_origin=CANVAS_ORIGIN):
    """Composite one local grid into the canvas: occupied over free over unknown.

    data[row, col] in the robot's map frame with cell (0, 0) lower-left at origin; pose is the
    known spawn pose (x, y, yaw) of that map frame in the canvas frame. Nearest neighbour: each
    canvas cell looks up the local cell under its centre."""
    h, w = data.shape
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xs = np.array([origin[0], origin[0] + w * res, origin[0], origin[0] + w * res])
    ys = np.array([origin[1], origin[1], origin[1] + h * res, origin[1] + h * res])
    wx, wy = pose[0] + c * xs - s * ys, pose[1] + s * xs + c * ys
    c0 = max(0, int(math.floor((wx.min() - canvas_origin[0]) / canvas_res)))
    c1 = min(canvas.shape[1], int(math.ceil((wx.max() - canvas_origin[0]) / canvas_res)) + 1)
    r0 = max(0, int(math.floor((wy.min() - canvas_origin[1]) / canvas_res)))
    r1 = min(canvas.shape[0], int(math.ceil((wy.max() - canvas_origin[1]) / canvas_res)) + 1)
    if c0 >= c1 or r0 >= r1:
        return canvas
    px = canvas_origin[0] + (np.arange(c0, c1) + 0.5) * canvas_res - pose[0]
    py = canvas_origin[1] + (np.arange(r0, r1) + 0.5) * canvas_res - pose[1]
    px, py = np.meshgrid(px, py)
    col = np.floor((c * px + s * py - origin[0]) / res + 1e-6).astype(int)
    row = np.floor((-s * px + c * py - origin[1]) / res + 1e-6).astype(int)
    inside = (row >= 0) & (col >= 0) & (row < h) & (col < w)
    local = np.full(px.shape, UNKNOWN, np.int8)
    local[inside] = data[row[inside], col[inside]]
    view = canvas[r0:r1, c0:c1]
    occupied = (local >= 65) | (view >= 65)
    free = ((local >= 0) & (local < 65)) | ((view >= 0) & (view < 65))
    view[free] = 0
    view[occupied] = 100
    return canvas


# Planning map (launch argument planning_map, default false; owner's choice (a), 2026-12-19). LiDAR rays are 1 deg apart
# (360 samples) and slam_toolbox rasterises them to max_laser_range 10 m at 0.05 m: beyond ~2.9 m the rays are more than
# one cell apart, so known free space in open areas is striped and unknown cells sit beside every path.
PLAN_MAX_GAP_CELLS = 3        # [cells] 0.15 m < the ray spacing at 10 m (10 m x 1 deg = 0.175 m)
PLAN_OCC_MARGIN_CELLS = 2     # [cells] 0.10 m: never fill this close to an occupied cell
PLAN_FREE_BELOW = 25          # occupancy < 25 is free, >= 65 occupied (the thresholds of explorer.py and allocator.py)
PLAN_OCC_FROM = 65


def gap_fill(data, max_gap=PLAN_MAX_GAP_CELLS, occ_margin=PLAN_OCC_MARGIN_CELLS):
    """Planning copy of an occupancy grid (int8, -1 unknown): an UNKNOWN cell becomes free (0) when it lies in a run of
    at most max_gap non-free cells between two free cells along a row, a column or a diagonal, and no occupied cell
    is within occ_margin cells. Occupied, uncertain (25..64) and free cells never change. Returns (grid, cells filled).
    For Nav2, the explorer and the allocator's reachability only: never for exploration accounting or scoring."""
    data = np.asarray(data, np.int8)
    free = ((data >= 0) & (data < PLAN_FREE_BELOW)).astype(np.uint8)
    unknown = data < 0
    occupied = data >= PLAN_OCC_FROM
    h, w = data.shape
    pad = max_gap + 1
    freep = np.zeros((h + 2 * pad, w + 2 * pad), bool)          # outside the grid: not free
    freep[pad:pad + h, pad:pad + w] = free.astype(bool)

    def nearest_free(dr, dc):
        """Steps (1..pad) to the nearest free cell along (dr, dc); pad + 1 if none within pad."""
        out = np.full((h, w), pad + 1, np.int32)
        for k in range(pad, 0, -1):
            out[freep[pad + k * dr:pad + k * dr + h, pad + k * dc:pad + k * dc + w]] = k
        return out
    closed = np.zeros((h, w), bool)
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a, b = nearest_free(dr, dc), nearest_free(-dr, -dc)
        closed |= (a <= pad) & (b <= pad) & (a + b - 1 <= max_gap)    # a run of a + b - 1 non-free cells
    near_occ = cv2.dilate(occupied.astype(np.uint8), np.ones((2 * occ_margin + 1,) * 2, np.uint8)).astype(bool)
    fill = closed & unknown & ~near_occ
    out = data.copy()
    out[fill] = 0
    return out, int(fill.sum())


def window(data, origin, res, out_origin, out_size):
    """Cells of grid data (rows x cols, origin [x, y], res) on the window out_origin [x, y], out_size (width, height)
    of the same lattice (both grids share the merge canvas); cells outside data are unknown (-1)."""
    dc = int(round((out_origin[0] - origin[0]) / res))
    dr = int(round((out_origin[1] - origin[1]) / res))
    w, h = out_size
    out = np.full((h, w), -1, np.int8)
    r0, c0 = max(dr, 0), max(dc, 0)
    r1, c1 = min(dr + h, data.shape[0]), min(dc + w, data.shape[1])
    if r1 > r0 and c1 > c0:
        out[r0 - dr:r1 - dr, c0 - dc:c1 - dc] = data[r0:r1, c0:c1]
    return out


def local_extent(width, height, res, origin, pose):
    """(xmin, xmax, ymin, ymax) in the canvas frame of a local grid (width x height cells, origin [x, y] in its own
    map frame) whose map frame sits at pose (x, y, yaw) of the canvas frame."""
    xs = np.array([0.0, width * res, 0.0, width * res]) + origin[0]
    ys = np.array([0.0, 0.0, height * res, height * res]) + origin[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wx, wy = pose[0] + c * xs - s * ys, pose[1] + s * xs + c * ys
    return float(wx.min()), float(wx.max()), float(wy.min()), float(wy.max())


def grow_canvas(extents, box, res=CANVAS_RES, margin=20, step=20):
    """Canvas box (r0, r1, c0, c1) in absolute lattice cells (cell (0, 0) has its corner at the map frame origin):
    the union of extents [(xmin, xmax, ymin, ymax)] plus `margin` cells, snapped outward to `step` cells, never
    shrinking (box: the previous box or None). The same margin and step as grow_crop, so a crop of the known cells
    always lies inside the canvas."""
    if not extents:
        return box
    e = np.array(extents, float)
    c0, c1 = math.floor(e[:, 0].min() / res + 1e-9), math.ceil(e[:, 1].max() / res - 1e-9)
    r0, r1 = math.floor(e[:, 2].min() / res + 1e-9), math.ceil(e[:, 3].max() / res - 1e-9)
    new = [(r0 - margin) // step * step, -(-(r1 + margin) // step) * step,
           (c0 - margin) // step * step, -(-(c1 + margin) // step) * step]
    if box is not None:
        new = [min(new[0], box[0]), max(new[1], box[1]), min(new[2], box[2]), max(new[3], box[3])]
    return tuple(int(v) for v in new)


# clear_no_return (planning-map option, launch argument clear_no_return, default false; owner, 2026-12-19).
# SIMULATION ASSUMPTION: a +inf range means "nothing within the sensor range" (true for the Gazebo gpu_lidar); on a
# real LiDAR +inf can also come from glass, dark or specular surfaces.
# [m] = slam_toolbox max_laser_range (ackermann_bringup/config/slam.yaml): the range up to which SLAM itself clears
# free space along long readings
NO_RETURN_RANGE = 10.0


def compose2d(a, b):
    """Planar pose a (x, y, yaw) composed with b given in a's frame: a * b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    yaw = a[2] + b[2]
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(yaw), math.cos(yaw))


def clear_no_return(layer, occupied, raw, filtered, angle_min, angle_inc, sensor_pose, origin, res=CANVAS_RES,
                    max_range=NO_RETURN_RANGE):
    """Mark in `layer` (bool, canvas shape) the cells along every ray that is +inf in BOTH the raw and the filtered
    scan (no return; a ray the teammate filter removed has a finite raw range and is skipped), from the sensor up to
    max_range, stopping before the first cell that is occupied in `occupied` (bool, same shape: /map occupied) and
    at the canvas edge. sensor_pose (x, y, yaw) in the canvas frame (SLAM estimate), origin: canvas corner [x, y].
    Never marks an occupied cell. Returns the number of rays used."""
    raw, filtered = np.asarray(raw, float), np.asarray(filtered, float)
    use = np.isposinf(raw) & np.isposinf(filtered)
    if not use.any():
        return 0
    ang = sensor_pose[2] + angle_min + angle_inc * np.flatnonzero(use)
    s = np.arange(0.0, max_range + 1e-9, res / 2)                 # half-cell steps: no cell skipped
    xs = sensor_pose[0] + np.outer(np.cos(ang), s)
    ys = sensor_pose[1] + np.outer(np.sin(ang), s)
    cols = np.floor((xs - origin[0]) / res).astype(int)
    rows = np.floor((ys - origin[1]) / res).astype(int)
    h, w = layer.shape
    inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    blocked = np.zeros(rows.shape, bool)
    blocked[inside] = occupied[rows[inside], cols[inside]]
    stop = ~inside | blocked                                       # the ray ends at the first edge or occupied cell
    keep = ~np.logical_or.accumulate(stop, axis=1)
    layer[rows[keep], cols[keep]] = True
    return int(use.sum())


def grow_crop(known_rows, known_cols, crop, margin=20, step=20):
    """Bounding box (r0, r1, c0, c1) of the published part of the canvas. Snapped to `step` cells and
    never shrinking, so that subscribers see few size changes."""
    if len(known_rows) == 0:
        return crop
    box = [(int(known_rows.min()) - margin) // step * step,
           -(-(int(known_rows.max()) + 1 + margin) // step) * step,
           (int(known_cols.min()) - margin) // step * step,
           -(-(int(known_cols.max()) + 1 + margin) // step) * step]
    if crop is not None:
        box = [min(box[0], crop[0]), max(box[1], crop[1]), min(box[2], crop[2]), max(box[3], crop[3])]
    return tuple(box)


def cut_out(canvas, box, crop, fill=-1):
    """The part crop (r0, r1, c0, c1) of a canvas that covers box (both in absolute lattice cells); what lies outside the canvas is `fill`. A plain
    slice came out smaller than announced: 480 rows for 500 (n7_pictures_front4 2026-12-23, the recorder died of it). Since merger.py no_return_free known
    cells can reach the very edge of the canvas, and the crop keeps a margin round them."""
    R0, R1, C0, C1 = box                                            # noqa: N806
    r0, r1, c0, c1 = crop
    out = np.full((r1 - r0, c1 - c0), fill, canvas.dtype)
    a, b, c, d = max(r0, R0), min(r1, R1), max(c0, C0), min(c1, C1)
    if a < b and c < d:
        out[a - r0:b - r0, c - c0:d - c0] = canvas[a - R0:b - R0, c - C0:d - C0]
    return out


def filter_ranges(ranges, angle_min, angle_inc, sensor_pose, others, radius):
    """Replace returns that hit a teammate (within `radius` of its position) by inf.
    sensor_pose (x, y, yaw) and others [(x, y)] are in the same frame. Returns (ranges, n_removed)."""
    out = np.array(ranges, dtype=float)
    if not others:
        return out, 0
    ang = sensor_pose[2] + angle_min + angle_inc * np.arange(out.size)
    finite = np.isfinite(out)
    r = np.where(finite, out, 0.0)
    ex, ey = sensor_pose[0] + r * np.cos(ang), sensor_pose[1] + r * np.sin(ang)
    hit = np.zeros(out.size, bool)
    for ox, oy in others:
        hit |= (ex - ox) ** 2 + (ey - oy) ** 2 < radius ** 2
    hit &= finite
    out[hit] = np.inf
    return out, int(hit.sum())


def free_rays(raw, filtered, range_max):
    """Scan for SLAM of a short-range sensor (sensor:=rgbd): a ray that is +inf in BOTH the raw and the teammate-filtered
    scan saw nothing up to the sensor's range. slam_toolbox drops +inf; a finite reading between its max_laser_range
    (FREE_RAY_MAP x range) and range_max marks the ray free and puts no obstacle at its end. That works inside the
    map only: slam_toolbox gives the map the size of what was HIT. Where nothing stands within 6 m it stays empty; there the merger
    makes the floor free (merger.py no_return_free). NaN stays unknown."""
    raw, out = np.asarray(raw, float), np.array(filtered, float)
    out[np.isposinf(raw) & np.isposinf(out)] = FREE_RAY_READING * range_max
    return out


FREE_RAY_MAP, FREE_RAY_READING = 0.90, 0.95       # shares of range_max: slam_toolbox max_laser_range, value of a free ray


# Teammates in the planner's map (team_awareness.py -> /<robot>/map_nav). Nav2's obstacle layer took teammates only within
# 8 m and never removed an old mark that no LiDAR ray crossed: long routes were planned through parked robots (57 refusals
# "parked conflict" and 123 "no Nav2 path" in the runs of 2026-12-21).
MATE_PARKED_R = 0.70    # [m] occupied disc of a parked teammate: with the planner's robot_radius 0.20 the route stays
#                         interrobot.R_PARK 0.90 m away, so the route reservation accepts it
MATE_MOVING_R = 0.20    # [m] a moving teammate (or relaxed planning): its body only; crossing in time is the reservation's job
MATE_START_GAP = 0.50   # [m] kept between a disc and this robot's own position (planner radius 0.30 + two 0.1 m cells)


PLANNER_START_M = 0.45       # [m] around the robot unmapped cells stay unknown (it may start next to unmapped space)


def planner_grid(data, res, origin, me, free_thr=25, occ_thr=65):
    """The map as the robot's own path check sees it (frontiers.effective_free), for the planner: unmapped specks of 1-2 cells
    are free, real unmapped space is an obstacle, so that the planner keeps the same distance from it. Before, the planner
    drove along unmapped cells and the check refused the path: 15 of 24 "too narrow or through unknown" refusals of
    2026-12-22 were at places with 0.3-0.85 m of true clearance."""
    data = np.asarray(data, np.int8)
    unknown = (data < 0) | ((data > free_thr) & (data < occ_thr))
    space = cv2.morphologyEx(unknown.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8),
                             borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
    out = data.copy()
    out[unknown & ~space] = 0
    out[space] = 100
    r, c = int((me[1] - origin[1]) / res), int((me[0] - origin[0]) / res)
    n = int(PLANNER_START_M / res)
    ra, rb, ca, cb = max(0, r - n), max(0, r + n + 1), max(0, c - n), max(0, c + n + 1)
    near = out[ra:rb, ca:cb]
    near[space[ra:rb, ca:cb]] = -1
    return out


def stamp_teammates(data, res, origin, me, mates, relaxed=False):
    """Copy of an occupancy grid (rows x cols, int8) with every teammate as an occupied disc. me (x, y); mates
    [(x, y, parked)]. relaxed: small discs for parked teammates too (no way around them: the route is then refused by the
    reservation, which makes the parked robot move)."""
    out = np.array(data, np.int8)
    h, w = out.shape
    for x, y, parked in mates:
        r = MATE_PARKED_R if parked and not relaxed else MATE_MOVING_R
        r = min(r, max(0.0, math.hypot(x - me[0], y - me[1]) - MATE_START_GAP))
        n = int(math.ceil(r / res)) + 1
        c0, r0 = int(math.floor((x - origin[0]) / res)), int(math.floor((y - origin[1]) / res))
        ra, rb, ca, cb = max(0, r0 - n), min(h, r0 + n + 1), max(0, c0 - n), min(w, c0 + n + 1)
        if ra >= rb or ca >= cb:
            continue
        yy = origin[1] + (np.arange(ra, rb) + 0.5) * res - y
        xx = origin[0] + (np.arange(ca, cb) + 0.5) * res - x
        out[ra:rb, ca:cb][yy[:, None] ** 2 + xx[None, :] ** 2 <= r * r] = 100
    return out


TEAM_GRID_M, TEAM_GRID_STEP_M, TEAM_GRID_RES = 6.0, 1.0, 0.05       # [m] covers the 4 x 4 m local costmap wherever the robot is within a step


def outline_points(x, y, yaw, length, width):
    """Points on a robot's floor area, 5 cm apart, in the frame of its pose."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx in (-length / 2 + i * length / 7 for i in range(8)) for dy in (-width / 2 + j * width / 4 for j in range(5))]


def team_grid(me, mates, length, width):
    """Teammates [(x, y, yaw)] where they are NOW on an otherwise free grid around me (x, y): (data rows x cols, origin). For the collision check
    of a robot with a forward camera: Nav2's obstacle layer forgets a mark only when a ray passes through it, so teammates that had left the
    picture stayed as ghosts (n7_rgbd_wedge_w2 2026-12-23, "collision ahead" with nobody there). The origin moves in whole steps."""
    n = int(round(TEAM_GRID_M / TEAM_GRID_RES))
    ox, oy = (math.floor(v / TEAM_GRID_STEP_M + 0.5) * TEAM_GRID_STEP_M - TEAM_GRID_M / 2 for v in me[:2])
    out = np.zeros((n, n), np.int8)
    for mate in mates:
        for x, y in outline_points(*mate, length, width):
            c, r = math.floor((x - ox) / TEAM_GRID_RES), math.floor((y - oy) / TEAM_GRID_RES)
            if 0 <= r < n and 0 <= c < n:
                out[r, c] = 100
    return out, (ox, oy)


# Teammate filter, second stage (bug fix: the 0.30 m disc around a PUBLISHED pose misses a teammate whose published
# pose is off by more than about 0.10 m, so its returns were written into the map).
# Numbers fixed from the robot geometry before any measurement of the fix, none tuned on results:
CLUSTER_GATE = 1.00     # [m] a scan cluster is a candidate teammate only if it has a point this close to a published pose
CLUSTER_GAP = 0.12      # [m] consecutive returns further apart than this start a new cluster
CLUSTER_MAX = 0.45      # [m] largest extent of a robot-sized cluster (circumscribed diameter 0.39 m + 0.06 m)


def cluster_points(xy, gap=CLUSTER_GAP):
    """Split an ordered list of end points [(x, y)] (None = no return) into runs of consecutive returns
    that are no more than `gap` apart. Returns [[index, ...], ...]."""
    runs, cur, last = [], [], None
    for i, p in enumerate(xy):
        if p is None:
            if cur:
                runs.append(cur)
            cur, last = [], None
            continue
        if last is not None and math.hypot(p[0] - last[0], p[1] - last[1]) > gap:
            runs.append(cur)
            cur = []
        cur.append(i)
        last = p
    if cur:
        runs.append(cur)
    return runs


def filter_clusters(ranges, angle_min, angle_inc, sensor_pose, others, gate=CLUSTER_GATE, max_extent=CLUSTER_MAX):
    """Remove scan clusters that are robot-sized AND near a published teammate pose (error-tolerant: `gate`, not the
    outline). A wall, however close to a teammate, is longer than `max_extent` and stays. Returns (ranges, n_removed).
    Uses only the scan and published poses. No map, no ground truth."""
    out = np.array(ranges, dtype=float)
    orig = out.copy()                                      # neighbour tests use the unfiltered scan
    if not others or out.size == 0:
        return out, 0
    ang = sensor_pose[2] + angle_min + angle_inc * np.arange(out.size)
    fin = np.isfinite(out) & (out > 0.0)
    ex = sensor_pose[0] + np.where(fin, out, 0.0) * np.cos(ang)
    ey = sensor_pose[1] + np.where(fin, out, 0.0) * np.sin(ang)
    pts = [(ex[i], ey[i]) if fin[i] else None for i in range(out.size)]
    removed = 0
    for run in cluster_points(pts):
        xs, ys = ex[run], ey[run]
        near = any(((xs - ox) ** 2 + (ys - oy) ** 2 < gate ** 2).any() for ox, oy in others)
        if not near:
            continue
        extent = math.hypot(xs.max() - xs.min(), ys.max() - ys.min())
        # an object stands in front of its background: no nearer return may touch either end. A wall fragment left
        # beside a teammate has the teammate (nearer) at one end and is not removed.
        lo, hi = run[0] - 1, run[-1] + 1
        occluded = any(0 <= j < out.size and fin[j] and orig[j] < orig[i] - CLUSTER_GAP
                       for j, i in ((lo, run[0]), (hi, run[-1])))
        if extent <= max_extent and not occluded:
            out[run] = np.inf
            removed += len(run)
    return out, removed


def coverage_estimate(data, known_free_threshold=65):
    """Approximate coverage of the merged map, from the map alone (never ground truth):
    known free cells / (known free cells + unknown cells in an unknown region that touches known free space).
    Unknown regions sealed off by occupied cells (outside closed walls) are not counted. Returns
    (estimate or None, free cells, open unknown cells). The denominator is an approximation: unknown space
    behind an unmapped gap in a wall counts until the gap is seen."""
    a = np.asarray(data, np.int8)
    free = (a >= 0) & (a < known_free_threshold)
    unknown = (a < 0).astype(np.uint8)
    n_free = int(free.sum())
    if n_free == 0:
        return None, 0, 0
    _, labels = cv2.connectedComponents(unknown, connectivity=4)
    touch = cv2.dilate(free.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=1).astype(bool) & (unknown > 0)
    open_labels = np.unique(labels[touch])
    n_open = int(np.isin(labels, open_labels[open_labels > 0]).sum())
    return n_free / (n_free + n_open), n_free, n_open


# ---------------------------------------------------------------- scan-limited start-up / nudge drive (boot_mode)
# base_footprint -> lidar: base.xacro base_joint x -0.13 + sensors.xacro lidar_joint x 0.125, yaw pi
LIDAR_IN_BASE = (-0.005, 0.0, math.pi)
# [m] swept corridor: chassis width 0.20 m (ultrasonic.yaml half_width 0.10) + 0.10 m each side (owner, 2026-12-19)
CREEP_HALF_WIDTH = 0.20
FRONT_OVERHANG, REAR_OVERHANG = 0.171, 0.175   # [m] ultrasonic.yaml defaults: base_footprint -> bumper
CREEP_SPEED = 0.15            # [m/s] explorer.step_creep command
US_LATENCY, US_BRAKE, US_STOP_MARGIN = 0.15, 0.8, 0.08   # ultrasonic.yaml latency, worst brake_decel, stop_margin
CREEP_EXTRA_MARGIN = 0.3      # [m] owner-approved proposal: margin = ultrasonic stopping distance + 0.3 m
CREEP_MIN_M = 0.5             # [m] owner: skip the drive if less than this is free

TURN_ROOM_M = 1.2              # [m] free in front of the bumper that a car needs to turn away from a wall: 0.80 turning radius + 0.35 that a goal keeps
#                                free (alloc: turn_radius, corridor_clearance) - 0.17 from the middle to the bumper = 0.98; 0.22 more for the map, one
#                                cell of 0.05 m, the position and the braking


def creep_margin(speed=CREEP_SPEED):
    """Ultrasonic supervisor stopping distance at speed (latency travel + braking + kept gap) plus the extra margin."""
    return speed * US_LATENCY + speed * speed / (2 * US_BRAKE) + US_STOP_MARGIN + CREEP_EXTRA_MARGIN


def direction_seen(angle, ranges, angle_min, angle_inc, margin=0.1):
    """Is the direction angle [rad, sensor frame] inside the scan's field of view and measured there (a finite range or
    +inf = nothing within range; NaN = no measurement)? A scan with 2 pi of rays sees every direction."""
    r = np.asarray(ranges, dtype=float)
    if r.size == 0:
        return False
    span = angle_inc * r.size
    if span < 2 * math.pi - 0.05:
        a = math.remainder(angle - (angle_min + 0.5 * angle_inc * (r.size - 1)), 2 * math.pi)
        if abs(a) > 0.5 * span - margin:
            return False
        near = np.abs(angle_inc * (np.arange(r.size) - 0.5 * (r.size - 1)) - a) <= margin
        return bool((~np.isnan(r[near])).mean() >= 0.5)
    return True


def free_along(ranges, angle_min, angle_inc, direction=1, lidar=LIDAR_IN_BASE, half_width=CREEP_HALF_WIDTH,
               range_min=0.0):
    """Free travel [m] of base_footprint straight ahead (direction 1) or back (-1) before a bumper reaches the
    nearest scan return inside the swept corridor |y| <= half_width. Rays with no return (inf / NaN) give no point,
    so with nothing in the corridor the result is inf. A direction outside the sensor's field of view, or without any
    measurement, is NOT SEEN: 0.0, never free (sensor:=rgbd looks forward only, 2026-12-22)."""
    if not direction_seen((0.0 if direction > 0 else math.pi) - lidar[2], ranges, angle_min, angle_inc):
        return 0.0
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(r.size) + lidar[2]
    ok = np.isfinite(r) & (r >= range_min)
    x = lidar[0] + r[ok] * np.cos(a[ok])
    y = lidar[1] + r[ok] * np.sin(a[ok])
    along = direction * x
    overhang = FRONT_OVERHANG if direction > 0 else REAR_OVERHANG
    hit = (np.abs(y) <= half_width) & (along > 0)
    if not hit.any():
        return math.inf
    return max(0.0, float(along[hit].min()) - overhang)


START_FREE_M = 0.40     # [m] planner radius 0.30 + 0.1: closer to an obstacle the planner may refuse every plan
ESCAPE_LOOK_M = 0.5     # [m] how far ahead and behind the escape looks


BACK_OUT_M = 3.0        # [m] n1_rgbd_w2 2026-12-23: from a 1.5 m aisle the planner found a way only 3 m farther back


def escape_direction(clearance, res, origin, pose, need=START_FREE_M, look=ESCAPE_LOOK_M):
    """A robot whose own place is too close to something gets no plan ("Starting point in lethal space", 24 of robot4's goals in
    n4_rgbd_c8 2026-12-22). 0: its place is free enough; 1 / -1: creep ahead / back, to the side with more clearance.
    clearance: distance [m] to the nearest cell that is not free, rows x cols."""
    def at(d):
        c = int((pose[0] + d * math.cos(pose[2]) - origin[0]) / res)
        r = int((pose[1] + d * math.sin(pose[2]) - origin[1]) / res)
        return float(clearance[r, c]) if 0 <= r < clearance.shape[0] and 0 <= c < clearance.shape[1] else 0.0
    if at(0.0) >= need:
        return 0
    return 1 if at(look) >= at(-look) else -1


def freer_side(clearance, res, origin, pose, look=0.7):
    """1 / -1: creep ahead / back, whichever leads to more clearance (more room for a forward turn). Run n7_factory_w2 2026-12-22:
    robot7 faced a wall 1.2 m away and crept ahead, back, ahead for 90 s; one creep back would have given it room."""
    def at(d):
        c = int((pose[0] + d * math.cos(pose[2]) - origin[0]) / res)
        r = int((pose[1] + d * math.sin(pose[2]) - origin[1]) / res)
        return float(clearance[r, c]) if 0 <= r < clearance.shape[0] and 0 <= c < clearance.shape[1] else 0.0
    return -1 if at(-look) > at(look) + 0.1 else 1


def free_in_map(clearance, res, origin, pose, direction, need=0.28, limit=BACK_OUT_M):
    """[m] a robot can go straight ahead (1) or back (-1) with the clearance of a path, by its own map; at most limit."""
    for k in range(int(round(limit / res)) + 1):
        d = k * res * direction
        c = math.floor((pose[0] + d * math.cos(pose[2]) - origin[0]) / res)
        r = math.floor((pose[1] + d * math.sin(pose[2]) - origin[1]) / res)
        if not (0 <= r < clearance.shape[0] and 0 <= c < clearance.shape[1]) or clearance[r, c] < need:
            return max(0, k - 1) * res
    return limit


def creep_length(want, free, margin=None, min_m=CREEP_MIN_M):
    """Length of a scan-limited drive: min(want, free - margin), or 0.0 (skip) if that is below min_m."""
    margin = creep_margin() if margin is None else margin
    drive = min(want, free - margin)
    return drive if drive >= min_m else 0.0
