#!/usr/bin/env python3
"""Score one run against the true world. Offline, after the run; ground truth is read only here.

    score.py <run_dir> --world factory.sdf --start X Y YAW  ->  <run_dir>/metrics.json, map.png

Definitions
  coverage_pct       known (free or occupied) cells / true free cells reachable from the start
  unknown_pct        unknown cells / all cells of the hall rectangle (--hall), obstacle interiors included
  free_iou           IoU of mapped free and true reachable free
  occupied_iou       strict cell IoU of mapped occupied and true occupied (cells bordering reachable space)
  wall_precision/recall   the same with 0.10 m tolerance
  mapped_free_m2     area of cells the saved map marks free
  collisions         separate episodes of robot outline within 5 mm of a true obstacle (20 Hz samples)
  near_collisions    separate episodes of outline gap under 0.10 m
"""
import argparse
import csv
import json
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
    half = math.hypot(LEN, WID) / 2
    radii = [s[3] if s[0] == 'cyl' else math.hypot(s[4], s[5]) / 2 for s in shapes]
    hit = close = False
    out = {'collisions': 0, 'near_collisions': 0, 'min_gap_m': None}
    best = math.inf
    for p in track:
        g = math.inf
        # nearest first; stop once no farther shape can be closer than the gap already found
        for bound, k in sorted((math.hypot(s[1] - p[0], s[2] - p[1]) - r - half, k)
                               for k, (s, r) in enumerate(zip(shapes, radii))):
            if bound >= g:
                break
            g = min(g, gap(p, shapes[k]))
        best = min(best, g)
        out['collisions'] += (g <= CONTACT) and not hit
        out['near_collisions'] += (g < NEAR) and not close
        hit, close = g <= CONTACT, g < NEAR
    out['min_gap_m'] = None if best == math.inf else round(best, 3)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--world', required=True)
    ap.add_argument('--start', type=float, nargs=3, required=True)
    ap.add_argument('--hall', type=float, nargs=4, default=[0.0, 0.0, 30.0, 20.0])
    a = ap.parse_args()
    ex = json.load(open(os.path.join(a.run_dir, 'mapping', 'exploration.json')))
    truth = w.true_map(a.world)
    reach = w.reachable(truth, a.start[:2])
    saved = read_map(os.path.join(a.run_dir, 'mapping', 'map.yaml'))
    est = to_truth_frame(saved, truth, a.start)
    free, occ = est.data == 0, est.data == 100
    true_free = (truth.data == w.FREE) & reach
    true_occ = (truth.data == w.OCC) & (cv2.dilate(reach.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    xs, ys = truth.centres()
    hall = (xs > a.hall[0]) & (xs < a.hall[2]) & (ys > a.hall[1]) & (ys < a.hall[3])

    with open(os.path.join(a.run_dir, 'trajectory.csv')) as fh:
        rows = [r for r in csv.DictReader(fh)]
    t0, t1 = ex['t_start'], ex['t_end']
    all_track = [(float(r['true_x']), float(r['true_y']), float(r['true_yaw'])) for r in rows]
    window = [(float(r['t']), float(r['true_x']), float(r['true_y'])) for r in rows if t0 <= float(r['t']) <= t1]
    steps = [(math.hypot(b[1] - c[1], b[2] - c[2]), b[0] - c[0]) for c, b in zip(window, window[1:])]
    length = sum(d for d, _ in steps)
    moving = [(d, dt) for d, dt in steps if dt > 0 and d / dt > 0.02]
    errors = [math.hypot(float(r['est_x']) - (math.cos(a.start[2]) * (float(r['true_x']) - a.start[0])
                                              + math.sin(a.start[2]) * (float(r['true_y']) - a.start[1])),
                         float(r['est_y']) - (-math.sin(a.start[2]) * (float(r['true_x']) - a.start[0])
                                              + math.cos(a.start[2]) * (float(r['true_y']) - a.start[1])))
              for r in rows if r['est_x']]
    # collisions use every collision body up to the robot's height, not only what the LiDAR plane cuts
    shapes = []
    for z in (0.02, 0.08, 0.14, 0.214):
        shapes += [s for s in w.shapes(a.world, z=z) if s not in shapes]
    events = []
    path = os.path.join(a.run_dir, 'safety_events.jsonl')
    if os.path.exists(path):
        events = [json.loads(line) for line in open(path)]
    by_result = {}
    for g in ex['goals']:
        by_result[g['result']] = by_result.get(g['result'], 0) + 1

    out = {
        'stop_condition': ex['result'],
        'total_time_sim_s': round(t1 - t0, 1),
        'coverage_pct': round(100 * np.count_nonzero((est.data >= 0) & reach) / np.count_nonzero(reach), 2),
        'unknown_pct': round(100 * np.count_nonzero((est.data < 0) & hall) / np.count_nonzero(hall), 2),
        'free_iou': round(iou(free, true_free), 4),
        'occupied_iou': round(iou(occ, true_occ), 4),
        'wall_precision_10cm': round(float(near_mask(truth.data == w.OCC, truth.res, 0.10)[occ].mean()), 4)
        if occ.any() else None,
        'wall_recall_10cm': round(float(near_mask(occ, truth.res, 0.10)[true_occ].mean()), 4),
        'mapped_free_m2': round(float(np.count_nonzero(saved.data == 0)) * saved.res ** 2, 2),
        'true_reachable_free_m2': round(float(np.count_nonzero(true_free)) * truth.res ** 2, 2),
        'path_length_m': round(length, 2),
        'mean_linear_velocity_mps': round(length / (t1 - t0), 3) if t1 > t0 else None,
        'mean_velocity_while_moving_mps': round(sum(d for d, _ in moving) / sum(t for _, t in moving), 3)
        if moving else None,
        'frontier_goals_attempted': len(ex['goals']),
        'goal_results': by_result,
        **safety(all_track, shapes),
        'safety_supervisor_status_changes': len(events),
        'safety_supervisor_status_counts': {str(k): sum(e['status'] == k for e in events)
                                            for k in sorted({e['status'] for e in events})},
        'position_error_rmse_m': round(float(np.sqrt(np.mean(np.square(errors)))), 3) if errors else None,
        'first_true_pose': [round(v, 3) for v in all_track[0]] if all_track else None,
    }
    with open(os.path.join(a.run_dir, 'metrics.json'), 'w') as fh:
        json.dump(out, fh, indent=1)

    # picture: grey unknown, white free, black occupied; true obstacles outlined green; path blue
    img = np.full(truth.data.shape, 190, np.uint8)
    img[free], img[occ] = 255, 0
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    edge = (truth.data == w.OCC) & ~(cv2.erode((truth.data == w.OCC).astype(np.uint8),
                                               np.ones((3, 3), np.uint8)) > 0)
    img[edge & ~occ] = (80, 170, 80)
    cells = [truth.cell(x, y) for x, y, _ in all_track]
    for p, q in zip(cells, cells[1:]):
        cv2.line(img, (p[1], p[0]), (q[1], q[0]), (200, 90, 0), 2)
    if cells:
        cv2.circle(img, (cells[0][1], cells[0][0]), 6, (0, 0, 220), -1)
    cv2.imwrite(os.path.join(a.run_dir, 'map.png'), np.flipud(img))
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
