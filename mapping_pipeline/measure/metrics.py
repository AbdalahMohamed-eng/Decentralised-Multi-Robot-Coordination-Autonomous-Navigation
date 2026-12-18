"""Mapping and safety metrics. Occupancy convention of nav_msgs: -1 unknown, 0..100 occupancy."""
import bisect
import math

import cv2
import numpy as np

from worldmap import FREE, OCC, Grid

OCC_THRESHOLD = 65
LEN, WID = 0.34, 0.20     # same outline as the validation probe
CLOSE_PASS = 0.10         # [m] outline gap limit used in Tier 2


def to_truth_frame(est, truth, map_pose):
    """Resample an estimated map onto the truth grid. map_pose = (x, y, yaw) of the map frame in world."""
    xs, ys = truth.centres()
    c, s = math.cos(map_pose[2]), math.sin(map_pose[2])
    dx, dy = xs - map_pose[0], ys - map_pose[1]
    mx, my = c * dx + s * dy, -s * dx + c * dy
    col = np.floor((mx - est.origin[0]) / est.res).astype(int)
    row = np.floor((my - est.origin[1]) / est.res).astype(int)
    inside = (row >= 0) & (col >= 0) & (row < est.data.shape[0]) & (col < est.data.shape[1])
    out = np.full(truth.data.shape, -1, np.int8)
    out[inside] = est.data[row[inside], col[inside]]
    return Grid(out, truth.res, truth.origin)


def coverage(est, reach):
    """Fraction of the reachable free cells that the map knows (free or occupied)."""
    return float(np.count_nonzero((est.data >= 0) & reach) / np.count_nonzero(reach))


def _distance_to(mask, res):
    if not mask.any():
        return np.full(mask.shape, np.inf)
    return cv2.distanceTransform((~mask).astype(np.uint8), cv2.DIST_L2, 5) * res


def wall_scores(est, truth, reach, tol=0.10):
    """Precision: share of mapped wall cells near a true wall (1 - precision = ghost/doubled walls).
    Recall: share of the true wall cells that border reachable space and were mapped."""
    mapped = est.data >= OCC_THRESHOLD
    true = truth.data == OCC
    visible = true & (cv2.dilate(reach.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    precision = float(np.mean(_distance_to(true, truth.res)[mapped] <= tol)) if mapped.any() else float('nan')
    recall = float(np.mean(_distance_to(mapped, truth.res)[visible] <= tol)) if visible.any() else float('nan')
    return precision, recall


def free_iou(est, truth, reach):
    a = (est.data >= 0) & (est.data < OCC_THRESHOLD)
    b = (truth.data == FREE) & reach
    union = np.count_nonzero(a | b)
    return float(np.count_nonzero(a & b) / union) if union else float('nan')


def time_to(curve, level=0.90):
    """curve = [(t, coverage)]; first t at or above level, None if never (a timeout is a result)."""
    return next((t for t, c in curve if c >= level), None)


def position_rmse(pairs):
    """pairs = [((x, y), (x_true, y_true))] in the same frame."""
    if not pairs:
        return float('nan')
    return math.sqrt(sum((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 for a, b in pairs) / len(pairs))


def to_map_frame(x, y, map_pose):
    """World point -> map frame, map_pose = (x, y, yaw) of the map frame in world."""
    c, s = math.cos(map_pose[2]), math.sin(map_pose[2])
    dx, dy = x - map_pose[0], y - map_pose[1]
    return c * dx + s * dy, -s * dx + c * dy


def position_pairs(rows, map_pose, max_gap=0.5):
    """{robot: [((x_est, y_est), (x_true, y_true))]} in the map frame, from recorder rows.

    row['p'] = world ground truth, row['pt'] = its sim time per robot (row['t'] if absent),
    row['e'] = {robot: [x, y, yaw, sim time]} estimates in the map frame. Truth is interpolated at
    the estimate's time, so robot motion between the two samples does not count as error. An
    estimate with no truth on both sides within max_gap seconds is left out.
    """
    truth, estimates = {}, {}
    for row in rows:
        for name, p in row['p'].items():
            track = truth.setdefault(name, [])
            t = row.get('pt', {}).get(name, row['t'])
            if not track or t > track[-1][0]:
                track.append((t, p[0], p[1]))
        for name, e in row.get('e', {}).items():
            estimates.setdefault(name, {})[e[3]] = (e[0], e[1])     # one per time stamp
    pairs = {}
    for name, samples in estimates.items():
        track = truth.get(name, [])
        times = [s[0] for s in track]
        for t, est in sorted(samples.items()):
            i = bisect.bisect_left(times, t)
            if i < len(times) and times[i] == t:
                x, y = track[i][1:]
            elif 0 < i < len(times) and times[i] - times[i - 1] <= max_gap:
                (t0, x0, y0), (t1, x1, y1) = track[i - 1], track[i]
                f = (t - t0) / (t1 - t0)
                x, y = x0 + f * (x1 - x0), y0 + f * (y1 - y0)
            else:
                continue
            pairs.setdefault(name, []).append((est, to_map_frame(x, y, map_pose)))
    return pairs


def _corners(p):
    x, y, yaw = p
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((LEN / 2, WID / 2), (-LEN / 2, WID / 2), (-LEN / 2, -WID / 2), (LEN / 2, -WID / 2))]


def _seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _overlap(a, b):
    for poly in (a, b):
        for i in range(4):
            ax, ay = poly[i][1] - poly[(i + 1) % 4][1], poly[(i + 1) % 4][0] - poly[i][0]
            pa = [ax * x + ay * y for x, y in a]
            pb = [ax * x + ay * y for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def outline_gap(p, q):
    """Gap between two robot rectangles, 0 if they touch or overlap."""
    a, b = _corners(p), _corners(q)
    if _overlap(a, b):
        return 0.0
    return min(_seg(pt, o[i], o[(i + 1) % 4]) for pts, o in ((a, b), (b, a)) for pt in pts for i in range(4))


def safety(rows):
    """rows = [{'t':, 'p': {robot: [x, y, yaw]}}] (recorder format).

    collisions / close_passes count separate events per pair (a new one after the pair separates).
    Sampled at the recording rate, so very brief contacts can be missed.
    """
    best, events = math.inf, {'collisions': 0, 'close_passes': 0}
    state = {}
    for row in rows:
        names = sorted(row['p'])
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                pa, pb = row['p'][a], row['p'][b]
                if math.hypot(pa[0] - pb[0], pa[1] - pb[1]) > 1.0:
                    state.pop((a, b), None)
                    continue
                gap = outline_gap(pa, pb)
                best = min(best, gap)
                was_hit, was_close = state.get((a, b), (False, False))
                hit, close = gap <= 0.0, gap < CLOSE_PASS
                events['collisions'] += hit and not was_hit
                events['close_passes'] += close and not was_close
                state[(a, b)] = (hit, close)
    return {'min_gap_m': None if best == math.inf else round(best, 3), **events}


def path_length(rows):
    last, total = {}, 0.0
    for row in rows:
        for name, p in row['p'].items():
            if name in last:
                total += math.hypot(p[0] - last[name][0], p[1] - last[name][1])
            last[name] = p
    return total
