"""Outlines of robots and obstacles, gaps between them, and maps brought into the true frame (scoring only: score.py)."""
import math
import os

import cv2
import numpy as np

import worldmap as w

LEN, WID = 0.34, 0.20          # robot outline centred on base_footprint (as the validation probe)
CONTACT, NEAR = 0.005, 0.10    # [m]


def read_map(yaml_path):
    meta = dict(line.split(':', 1) for line in open(yaml_path) if ':' in line)
    res = float(meta['resolution'])
    origin = [float(v) for v in meta['origin'].strip(' []\n').split(',')][:2]
    pgm = cv2.imread(os.path.join(os.path.dirname(yaml_path), meta['image'].strip()), cv2.IMREAD_GRAYSCALE)
    img = np.flipud(pgm)
    data = np.full(img.shape, -1, np.int8)
    data[img == 254] = 0
    data[img == 0] = 100
    return w.Grid(data, res, tuple(origin))


def to_truth_frame(est, truth, map_pose):
    xs, ys = truth.centres()
    c, s = math.cos(map_pose[2]), math.sin(map_pose[2])
    dx, dy = xs - map_pose[0], ys - map_pose[1]
    col = np.floor((c * dx + s * dy - est.origin[0]) / est.res).astype(int)
    row = np.floor((-s * dx + c * dy - est.origin[1]) / est.res).astype(int)
    inside = (row >= 0) & (col >= 0) & (row < est.data.shape[0]) & (col < est.data.shape[1])
    out = np.full(truth.data.shape, -1, np.int8)
    out[inside] = est.data[row[inside], col[inside]]
    return w.Grid(out, truth.res, truth.origin)


def iou(a, b):
    union = np.count_nonzero(a | b)
    return float(np.count_nonzero(a & b) / union) if union else float('nan')


def near_mask(mask, res, tol):
    if not mask.any():
        return np.zeros(mask.shape, bool)
    return cv2.distanceTransform((~mask).astype(np.uint8), cv2.DIST_L2, 5) * res <= tol


def corners(x, y, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2), (sx / 2, -sy / 2))]


def point_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def separated(a, b):
    for poly in (a, b):
        for i in range(4):
            ax, ay = poly[i][1] - poly[(i + 1) % 4][1], poly[(i + 1) % 4][0] - poly[i][0]
            pa = [ax * x + ay * y for x, y in a]
            pb = [ax * x + ay * y for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return True
    return False


def gap(pose, shape):
    """Gap between the robot outline and one world shape, 0 when they overlap."""
    robot = corners(pose[0], pose[1], pose[2], LEN, WID)
    if shape[0] == 'box':
        box = corners(shape[1], shape[2], shape[3], shape[4], shape[5])
        if not separated(robot, box):
            return 0.0
        return min(point_segment(p, o[i], o[(i + 1) % 4])
                   for pts, o in ((robot, box), (box, robot)) for p in pts for i in range(4))
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = shape[1] - pose[0], shape[2] - pose[1]
    u, v = c * dx + s * dy, -s * dx + c * dy
    d = math.hypot(max(abs(u) - LEN / 2, 0.0), max(abs(v) - WID / 2, 0.0))
    return max(d - shape[3], 0.0)


def safety(track, shapes):
    reach = math.hypot(LEN, WID) / 2 + NEAR
    radii = [s[3] if s[0] == 'cyl' else math.hypot(s[4], s[5]) / 2 for s in shapes]
    hit = close = False
    out = {'collisions': 0, 'near_collisions': 0, 'min_gap_m': None}
    best = math.inf
    for p in track:
        g = min((gap(p, s) for s, r in zip(shapes, radii, strict=False)
                 if math.hypot(s[1] - p[0], s[2] - p[1]) <= r + reach + 0.5), default=math.inf)
        best = min(best, g)
        out['collisions'] += (g <= CONTACT) and not hit
        out['near_collisions'] += (g < NEAR) and not close
        hit, close = g <= CONTACT, g < NEAR
    out['min_gap_m'] = None if best == math.inf else round(best, 3)
    return out
