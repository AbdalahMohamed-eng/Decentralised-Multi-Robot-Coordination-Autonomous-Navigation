"""Oriented-box geometry: BEV polygon intersection x vertical overlap = 3D IoU for yaw-only boxes."""
import math

import numpy as np


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_error_deg(pred, gt):
    """Smallest angle between two box axes modulo 180 deg (a box is symmetric under a half turn): [0, 90]."""
    d = abs(wrap_pi(pred - gt))
    return math.degrees(min(d, math.pi - d))


def corners(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = sx / 2, sy / 2
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def poly_area(p):
    return abs(sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))) / 2


def clip(subject, clipper):
    """Sutherland-Hodgman; clipper must be convex and counter-clockwise."""
    out = subject
    for i in range(len(clipper)):
        a, b = clipper[i], clipper[(i + 1) % len(clipper)]
        inp, out = out, []
        if not inp:
            break

        def inside(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0

        def cross(p, q):
            d1 = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
            d2 = (b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0])
            t = d1 / (d1 - d2)
            return (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))
        for j in range(len(inp)):
            p, q = inp[j], inp[(j + 1) % len(inp)]
            if inside(q):
                if not inside(p):
                    out.append(cross(p, q))
                out.append(q)
            elif inside(p):
                out.append(cross(p, q))
    return out


def iou3d(a, b):
    """a, b = (cx, cy, cz, yaw, sx, sy, sz)."""
    va, vb = a[4] * a[5] * a[6], b[4] * b[5] * b[6]
    if math.hypot(a[0] - b[0], a[1] - b[1]) > 0.5 * (math.hypot(a[4], a[5]) + math.hypot(b[4], b[5])):
        return 0.0
    zo = min(a[2] + a[6] / 2, b[2] + b[6] / 2) - max(a[2] - a[6] / 2, b[2] - b[6] / 2)
    if zo <= 0:
        return 0.0
    inter_poly = clip(corners(a[0], a[1], a[3], a[4], a[5]), corners(b[0], b[1], b[3], b[4], b[5]))
    if len(inter_poly) < 3:
        return 0.0
    inter = poly_area(inter_poly) * zo
    return inter / (va + vb - inter)


def make_grid(x_range, y_range, res):
    nx, ny = round((x_range[1] - x_range[0]) / res), round((y_range[1] - y_range[0]) / res)
    return dict(x0=x_range[0], y0=y_range[0], res=res, nx=nx, ny=ny)


def rasterise(rects, grid):
    """Boolean BEV mask of the union of rectangles (cx, cy, yaw, sx, sy); cell centre inside => set."""
    m = np.zeros((grid["nx"], grid["ny"]), dtype=bool)
    r = grid["res"]
    for cx, cy, yaw, sx, sy in rects:
        c, s = math.cos(yaw), math.sin(yaw)
        ex, ey = abs(c) * sx / 2 + abs(s) * sy / 2, abs(s) * sx / 2 + abs(c) * sy / 2
        i0, i1 = max(0, int((cx - ex - grid["x0"]) / r) - 1), min(grid["nx"], int((cx + ex - grid["x0"]) / r) + 2)
        j0, j1 = max(0, int((cy - ey - grid["y0"]) / r) - 1), min(grid["ny"], int((cy + ey - grid["y0"]) / r) + 2)
        if i0 >= i1 or j0 >= j1:
            continue
        xs = grid["x0"] + (np.arange(i0, i1) + 0.5) * r - cx
        ys = grid["y0"] + (np.arange(j0, j1) + 0.5) * r - cy
        px, py = np.meshgrid(xs, ys, indexing="ij")
        u, v = c * px + s * py, -s * px + c * py
        m[i0:i1, j0:j1] |= (np.abs(u) <= sx / 2) & (np.abs(v) <= sy / 2)
    return m


def point_box_distance(q, centre, yaw, dims):
    """Euclidean distance from point q to the solid yaw-only box (0 inside)."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy, dz = q[0] - centre[0], q[1] - centre[1], q[2] - centre[2]
    u, v = dx * c + dy * s, -dx * s + dy * c
    a, b, e = max(abs(u) - dims[0] / 2, 0.0), max(abs(v) - dims[1] / 2, 0.0), max(abs(dz) - dims[2] / 2, 0.0)
    return math.sqrt(a * a + b * b + e * e)
