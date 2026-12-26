#!/usr/bin/env python3
"""Score one run against the true world, offline. Definitions: ../METRICS.md (frozen; additions dated).

    score.py <run_dir> --world factory.sdf  ->  <run_dir>/metrics.json, map.png

Start poses, merge canvas and scoring box come from <run_dir>/manifest.json (what the run used). A run without
them is scored with the 1/2/7 campaign values (factory row_default, logic.py canvas, 30 x 20 m hall).
"""
import argparse
import csv
import glob
import itertools
import json
import math
import os
import sys
from collections import namedtuple

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), HERE]
import robot_shapes as s1                                     # noqa: E402
import worldmap as w                                          # noqa: E402
import layouts  # noqa: E402
from logic import CANVAS_ORIGIN, CANVAS_RES, CANVAS_SIZE, resample_into  # noqa: E402

HALL = (0.0, 0.0, 30.0, 20.0)          # campaign scoring box (factory); per world: manifest score_box
COVERAGE_LEVELS = (25, 50, 75, 90, 95)  # [%] time-to-coverage levels (90 and 95 added in the gap-closure Phase 2)
UTILIZATION = {'idle': ('WAIT', 'IDLE', 'SETTLE'), 'exploring': ('PLAN', 'RESERVE', 'DRIVE'),
               'navigating': ('BOOT',), 'recovery': ('NUDGE', 'REPLAN_WAIT')}
SEARCH_XY, STEP_XY = 0.6, 0.025          # [m] map registration search
SEARCH_YAW, STEP_YAW = 5.0, 0.25         # [deg]
CONVERGED_XY, CONVERGED_YAW = 0.20, 2.0  # [m], [deg] per robot pair
SHARED_M, SHARED_CELLS = 0.30, 200       # walls of two robot maps this near to each other are the same wall; fewer cells say nothing
SHIFT_CELLS = 800                        # so many cells are laid on the other map; more take longer
SHIFT_XY, SHIFT_YAW = 0.45, 3.0          # [m], [deg] search: walls farther apart than SHARED_M are not compared anyway
SHIFT_SLACK, LOOSE_M = 0.025, 0.30       # n7_fact_dc4: robot5 and robot7 share one wall of 16 m, which fits with 0.753 to 0.771 at any shift along it
Grid = namedtuple('Grid', 'origin res')


def nc(reason):
    return {'not_computed': reason}


def on_truth_grid(data, res, origin, truth):
    return s1.to_truth_frame(w.Grid(data, res, origin), truth, (0.0, 0.0, 0.0))


def map_scores(est, truth, reach, box=HALL):
    free, occ = est.data == 0, est.data >= 65
    true_free = (truth.data == w.FREE) & reach
    true_occ = (truth.data == w.OCC) & (cv2.dilate(reach.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    xs, ys = truth.centres()
    hall = (xs > box[0]) & (xs < box[2]) & (ys > box[1]) & (ys < box[3])
    return {
        'coverage_pct': round(100 * np.count_nonzero((est.data >= 0) & reach) / np.count_nonzero(reach), 2),
        'unknown_pct': round(100 * np.count_nonzero((est.data < 0) & hall) / np.count_nonzero(hall), 2),
        'free_iou': round(s1.iou(free, true_free), 4),
        'occupied_iou': round(s1.iou(occ, true_occ), 4),
    }


def register(cells_xy, anchor, dist, truth, slack=0.0, search_xy=SEARCH_XY, search_yaw=SEARCH_YAW):
    """Rigid correction (dx, dy, dyaw about anchor) that best lays a map's occupied cells on the true
    walls: maximises mean exp(-d^2 / 2 sigma^2), sigma 0.05 m. Returns (dx, dy, dyaw_rad) or None
    when the optimum is on the border of the search range. slack: corrections that fit within this share of the best one are as
    good as it; when they lie more than LOOSE_M apart the cells do not say which one it is, and the smallest counts."""
    rng = np.random.default_rng(0)
    if len(cells_xy) > 3000:
        cells_xy = cells_xy[rng.choice(len(cells_xy), 3000, replace=False)]
    score = np.exp(-(dist ** 2) / (2 * 0.05 ** 2)).astype(np.float32)
    rows, cols = score.shape
    shifts = np.arange(-search_xy, search_xy + 1e-9, STEP_XY)
    best, tried = (-1.0, None), []
    for yaw in np.radians(np.arange(-search_yaw, search_yaw + 1e-9, STEP_YAW)):
        c, s = math.cos(yaw), math.sin(yaw)
        rel = cells_xy - anchor
        px = c * rel[:, 0] - s * rel[:, 1] + anchor[0] - truth.origin[0]
        py = s * rel[:, 0] + c * rel[:, 1] + anchor[1] - truth.origin[1]
        col = np.floor((px[None, :] + shifts[:, None]) / truth.res).astype(np.int64)
        row = np.floor((py[None, :] + shifts[:, None]) / truth.res).astype(np.int64)
        col_ok, row_ok = (col >= 0) & (col < cols), (row >= 0) & (row < rows)
        col, row = np.clip(col, 0, cols - 1), np.clip(row, 0, rows - 1)
        for j in range(len(shifts)):
            values = (score[row[j][None, :], col] * col_ok * row_ok[j][None, :]).mean(axis=1)
            if slack:
                tried.append((values, float(shifts[j]), float(yaw)))
            i = int(values.argmax())
            if values[i] > best[0]:
                best = (float(values[i]), (float(shifts[i]), float(shifts[j]), float(yaw)))
    if slack:
        good = [(math.hypot(shifts[i], dy), abs(yaw), float(shifts[i]), dy, yaw) for v, dy, yaw in tried for i in np.flatnonzero(v >= (1.0 - slack) * best[0])]
        if max(max(q[k] for q in good) - min(q[k] for q in good) for k in (2, 3)) > LOOSE_M:
            best = (best[0], min(good)[2:])
    dx, dy, yaw = best[1]
    if abs(dx) > search_xy - 1e-6 or abs(dy) > search_xy - 1e-6 or abs(math.degrees(yaw)) > search_yaw - 1e-6:
        return None
    return best[1]


def map_shift(a, b, res, origin):
    """How far the occupied cells of map a (bool canvas) have to move to lie on those of map b, for walls that both have (SHARED_M): (dx, dy, dyaw_rad,
    number of cells), None for dx when it is out of range; None with fewer than SHARED_CELLS. No true walls are needed. Two maps that share one
    straight wall fit at any shift along it: then the smallest correction counts (register)."""
    near = np.ones((2 * int(round(SHARED_M / res)) + 1,) * 2, np.uint8)
    rows, cols = np.nonzero(a & (cv2.dilate(b.astype(np.uint8), near) > 0))
    if len(rows) < SHARED_CELLS:
        return None
    wall = b & (cv2.dilate(a.astype(np.uint8), near) > 0)
    keep = np.random.default_rng(0).permutation(len(rows))[:SHIFT_CELLS]
    xy = np.stack([origin[0] + (cols[keep] + 0.5) * res, origin[1] + (rows[keep] + 0.5) * res], axis=1)
    got = register(xy, xy.mean(axis=0), cv2.distanceTransform((~wall).astype(np.uint8), cv2.DIST_L2, 5) * res, Grid(origin, res),
                   SHIFT_SLACK, SHIFT_XY, SHIFT_YAW)
    return (*(got or (None, None, None)), len(rows))


def uncorrect(point, anchor, corr):
    """Where a true point sits in a map whose correction is corr."""
    dx, dy, yaw = corr
    px, py = point[0] - anchor[0] - dx, point[1] - anchor[1] - dy
    c, s = math.cos(yaw), math.sin(yaw)
    return anchor[0] + c * px + s * py, anchor[1] - s * px + c * py


def read_tracks(path):
    tracks = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            tracks.setdefault(r['robot'], []).append((float(r['t']), float(r['x']), float(r['y']),
                                                      float(r['yaw'])))
    return {k: np.array(sorted(v)) for k, v in tracks.items()}


def at_times(track, times):
    return np.stack([np.interp(times, track[:, 0], track[:, 1]), np.interp(times, track[:, 0], track[:, 2]),
                     np.interp(times, track[:, 0], np.unwrap(track[:, 3]))], axis=1)


def penetration_m(p, q):
    """Depth by which two robot outlines overlap [m] (smallest translation that separates them); 0 if they do not."""
    a, b = s1.corners(p[0], p[1], p[2], s1.LEN, s1.WID), s1.corners(q[0], q[1], q[2], s1.LEN, s1.WID)
    depth = math.inf
    for poly in (a, b):
        for i in range(4):
            ax, ay = poly[i][1] - poly[(i + 1) % 4][1], poly[(i + 1) % 4][0] - poly[i][0]
            n = math.hypot(ax, ay)
            pa = [(ax * x + ay * y) / n for x, y in a]
            pb = [(ax * x + ay * y) / n for x, y in b]
            over = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if over <= 0:
                return 0.0
            depth = min(depth, over)
    return depth


def episodes(gaps):
    hit = close = False
    collisions = near = 0
    for g in gaps:
        collisions += (g <= s1.CONTACT) and not hit
        near += (g < s1.NEAR) and not close
        hit, close = g <= s1.CONTACT, g < s1.NEAR
    return collisions, near


def division(run_dir, names, tracks, t0, t1, spawn, canvases, truth, canvas_origin=CANVAS_ORIGIN,
             canvas_size=CANVAS_SIZE, box=HALL):
    """How the work was shared. Uses the robots' own local maps (snapshots every 5 sim s) and the true tracks."""
    CANVAS_ORIGIN, CANVAS_SIZE = canvas_origin, canvas_size   # noqa: N806 (same names as the campaign constants)
    files = sorted(glob.glob(os.path.join(run_dir, 'robot_maps', '*.npz')))
    shape = (CANVAS_SIZE[1], CANVAS_SIZE[0])
    first = {n: np.full(shape, np.inf, np.float32) for n in names}
    for path in files:
        t = int(os.path.basename(path)[:-4])
        m = np.load(path)
        for n in names:
            if n not in m.files:
                continue
            r, x, y = m[n + '_info']
            canvas = resample_into(np.full(shape, -1, np.int8), m[n], float(r), (float(x), float(y)), spawn[n],
                                   CANVAS_RES, CANVAS_ORIGIN)
            first[n][(canvas >= 0) & np.isinf(first[n])] = t
    if not files or any(n not in canvases for n in names):
        return nc('no per-robot map snapshots or final maps recorded')
    out = {'snapshot_resolution_sim_s': 5}
    # --- duplicated exploration: path cells already observed before the robot got there
    dup = {}
    for n in names:
        tr = tracks[n]
        tt = np.arange(max(t0, tr[0, 0]), min(t1, tr[-1, 0]), 0.5)
        x, y = np.interp(tt, tr[:, 0], tr[:, 1]), np.interp(tt, tr[:, 0], tr[:, 2])
        col = np.clip(np.floor((x - CANVAS_ORIGIN[0]) / CANVAS_RES).astype(int), 0, shape[1] - 1)
        row = np.clip(np.floor((y - CANVAS_ORIGIN[1]) / CANVAS_RES).astype(int), 0, shape[0] - 1)
        seg = np.hypot(np.diff(x), np.diff(y), dtype=float)
        other = np.zeros(len(tt), bool)
        for j in names:
            if j != n:
                other |= first[j][row, col] <= tt
        own = first[n][row, col] <= tt
        w8 = seg
        total = float(w8.sum()) or 1.0
        dup[n] = {'path_m': round(total, 2),
                  'in_cells_observed_earlier_by_another_robot': round(float(w8[other[1:]].sum()) / total, 4),
                  'in_cells_observed_earlier_by_any_robot_incl_self': round(float(w8[(other | own)[1:]].sum()) / total, 4)}
    out['duplicated_exploration_per_robot'] = dup
    allp = sum(d['path_m'] for d in dup.values()) or 1.0
    out['duplicated_exploration_team_by_another_robot'] = round(
        sum(d['path_m'] * d['in_cells_observed_earlier_by_another_robot'] for d in dup.values()) / allp, 4)
    out['duplicated_exploration_note'] = ('"by any robot incl. self" is high for every run (a robot drives through '
                                          'space it has already mapped to reach a frontier); '
                                          '"by another robot" is the measure of two robots working the same place')
    # --- overlap and unique shares of the mapped free cells
    stack = np.stack([canvases[n] for n in names])
    known = stack >= 0
    free_u = ((stack >= 0) & (stack < 65)).any(axis=0) & ~(stack >= 65).any(axis=0)
    cells = int(free_u.sum()) or 1
    seen = known.sum(axis=0)
    out['mapped_free_cells'] = int(free_u.sum())
    out['overlap_ratio'] = round(float((free_u & (seen >= 2)).sum()) / cells, 4)
    out['unique_coverage_share'] = {n: round(float((free_u & known[i] & (seen == 1)).sum()) / cells, 4)
                                    for i, n in enumerate(names)}
    order = np.stack([first[n] for n in names])
    credited = np.argmin(order, axis=0)
    out['first_observer_share'] = {n: round(float((free_u & np.isfinite(order.min(axis=0)) & (credited == i)).sum()) / cells, 4)
                                   for i, n in enumerate(names)}
    # --- how many robots observed each mapped free cell (final local maps)
    hist = np.bincount(seen[free_u], minlength=len(names) + 1)[1:]
    out['cell_multiplicity'] = {
        'definition': 'mapped free cells (final merged) by the number of robots whose final local map knows them',
        'cells_by_observers': {str(k): int(v) for k, v in enumerate(hist, 1)},
        'share_by_observers': {str(k): round(float(v) / cells, 4) for k, v in enumerate(hist, 1)}}
    # --- picture: mapped free space coloured by first observer, tracks on top
    x0, x1, y0, y1 = box[0] - 1.0, box[2] + 1.0, box[1] - 1.0, box[3] + 1.0
    c0, c1 = int((x0 - CANVAS_ORIGIN[0]) / CANVAS_RES), int((x1 - CANVAS_ORIGIN[0]) / CANVAS_RES)
    r0, r1 = int((y0 - CANVAS_ORIGIN[1]) / CANVAS_RES), int((y1 - CANVAS_ORIGIN[1]) / CANVAS_RES)
    img = np.full((r1 - r0, c1 - c0, 3), 235, np.uint8)
    colours = layouts.colours_bgr(len(names))
    light = [tuple(int(0.45 * c + 0.55 * 255) for c in col) for col in colours]
    fu, cr = free_u[r0:r1, c0:c1], credited[r0:r1, c0:c1]
    for i in range(len(names)):
        img[fu & (cr == i)] = light[i]
    img[((stack >= 65).any(axis=0))[r0:r1, c0:c1]] = (0, 0, 0)
    img[(free_u & (seen >= 2))[r0:r1, c0:c1]] = (img[(free_u & (seen >= 2))[r0:r1, c0:c1]] * 0.8).astype(np.uint8)
    img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    for i, n in enumerate(names):
        tr = tracks[n][(tracks[n][:, 0] >= t0) & (tracks[n][:, 0] <= t1)][::5]
        pts = [(int((x - x0) / CANVAS_RES * 2 / 1), int((y - y0) / CANVAS_RES * 2 / 1)) for _, x, y, _ in tr]
        for p, q in zip(pts, pts[1:], strict=False):
            cv2.line(img, p, q, colours[i], 2)
        cv2.putText(img, n[5:], pts[0], 0, 0.8, colours[i], 2)
    cv2.imwrite(os.path.join(run_dir, 'division.png'), np.flipud(img))
    return out


def efficiency(out, est, truth, reach, t0, t1):
    """Team rates of the final merged map: known reachable area per sim second and per metre driven."""
    area = float(np.count_nonzero((est.data >= 0) & reach)) * truth.res ** 2
    dur, path = t1 - t0, out['path_length_m']['team']
    first = out['division'].get('first_observer_share', {}) if isinstance(out['division'], dict) else {}
    free_m2 = out['division'].get('mapped_free_cells', 0) * truth.res ** 2 if first else 0.0
    per = {n: round(first[n] * free_m2 / out['path_length_m']['per_robot'][n], 3)
           if out['path_length_m']['per_robot'][n] > 0 else None for n in first}
    return {'efficiency': {
        'definition': 'known reachable area of the final merged map (m^2, the coverage numerator) per sim second '
                      'from start to stop, and per metre of team path; per robot: first-observed free area per '
                      'metre of its own path',
        'known_reachable_m2': round(area, 2),
        'exploration_m2_per_s': round(area / dur, 4) if dur > 0 else None,
        'travel_m2_per_m': round(area / path, 3) if path > 0 else None,
        'travel_first_observed_m2_per_m_per_robot': per}}


def utilization(path, names, t0, t1):
    """Share of [t0, t1] each robot spent in each explorer state class (explorer_states.csv, receive times; the
    recorder writes COMMS_DOWN when a robot's status is silent for COMMS_GAP_S, from its last receipt)."""
    if not os.path.exists(path):
        return nc('explorer_states.csv missing (recorded from the gap-closure Phase 2 on)')
    rows = list(csv.DictReader(open(path)))
    cls = {s: k for k, v in UTILIZATION.items() for s in v}
    cls['COMMS_DOWN'] = 'comms_down'
    out = {'definition': dict({k: list(v) for k, v in UTILIZATION.items()}, comms_down=['COMMS_DOWN'],
                              other='any other state', unknown='no status received yet'),
           'per_robot_share': {}}
    for n in names:
        ev = [(float(r['t']), r['state']) for r in rows if r['robot'] == n]
        acc = {k: 0.0 for k in list(UTILIZATION) + ['comms_down', 'other', 'unknown']}
        state, t_prev = None, t0
        for t, s in ev:
            if t <= t0:
                state = s
                continue
            if t > t1:
                break
            acc['unknown' if state is None else cls.get(state, 'other')] += t - t_prev
            state, t_prev = s, t
        acc['unknown' if state is None else cls.get(state, 'other')] += max(0.0, t1 - t_prev)
        total = t1 - t0
        out['per_robot_share'][n] = {k: round(v / total, 4) for k, v in acc.items()} if total > 0 else None
    shares = [v for v in out['per_robot_share'].values() if v]
    out['team_mean_share'] = {k: round(float(np.mean([s[k] for s in shares])), 4) for k in shares[0]} if shares else None
    return out


def latencies(run_dir):
    """Per-tick processing times logged by the nodes (wall-clock ms, measured inside the node)."""
    out = {}
    path = os.path.join(run_dir, 'allocator.json')
    if os.path.exists(path):
        a = json.load(open(path))
        out['allocator_working_tick'] = a.get('working_tick_time', nc('not logged before the overlap-reduction work'))
        out['allocator_phase'] = a.get('phase_time', nc('not logged before the gap-closure Phase 2'))
    else:
        out['allocator_working_tick'] = nc('allocator.json missing')
    path = os.path.join(run_dir, 'merger.json')
    out['merge'] = json.load(open(path)) if os.path.exists(path) else nc('merger.json missing (logged from Phase 2 on)')
    if 'merges' in out['merge']:
        out['merge'] = {k: out['merge'][k] for k in ('merges', 'mean_ms', 'p95_ms', 'max_ms')}
    out['note'] = 'wall-clock time inside the node per tick (perf_counter), not end-to-end message latency'
    return out


def bandwidth(path, t0, t1):
    """Bytes and messages per topic between start and stop (bandwidth.csv, 5 s buckets; record.py --bandwidth)."""
    if not os.path.exists(path):
        return nc('not recorded (record.py --bandwidth, BANDWIDTH=1)')
    acc = {}
    for r in csv.DictReader(open(path)):
        b = float(r['t_bucket'])
        if t0 - 5 < b < t1:
            m, n = acc.get(r['topic'], (0, 0))
            acc[r['topic']] = (m + int(r['messages']), n + int(r['bytes']))
    dur = t1 - t0
    per = {k: {'messages': m, 'bytes': n, 'bytes_per_s': round(n / dur, 1), 'messages_per_s': round(m / dur, 3)}
           for k, (m, n) in sorted(acc.items())}
    groups = {}
    for k, v in per.items():
        g = '/robotK/' + k.split('/')[-1] if k.startswith('/robot') else k
        groups.setdefault(g, 0.0)
        groups[g] += v['bytes_per_s']
    return {'definition': 'serialized (CDR) bytes received by the recorder per topic, start to stop; no DDS or '
                          'transport overhead, one subscriber', 'per_topic': per,
            'bytes_per_s_by_topic_kind': {k: round(v, 1) for k, v in groups.items()}}


GROUP_NAMES = ('gazebo', 'nav_stack', 'slam', 'team_nodes', 'interrobot', 'safety', 'measurement', 'other_ros')


def resources(path):
    """Mean and peak CPU / RAM over the run (psutil samples every 5 wall s)."""
    if not os.path.exists(path):
        return nc('resources.csv missing')
    rows = list(csv.DictReader(open(path)))
    if not rows:
        return nc('resources.csv empty')
    col = lambda k: np.array([float(r.get(k, 0.0)) for r in rows])  # noqa: E731
    return {'samples': len(rows), 'cpu_total_pct_of_8_cores_mean': round(float(col('cpu_total_pct').mean()), 1),
            'cpu_total_pct_peak': round(float(col('cpu_total_pct').max()), 1),
            'load1_peak': round(float(col('load1').max()), 2),
            'ram_used_gb_mean': round(float(col('ram_used_gb').mean()), 2),
            'ram_used_gb_peak': round(float(col('ram_used_gb').max()), 2), 'ram_total_gb': float(rows[0]['ram_total_gb']),
            'by_group_cpu_pct_of_one_core_mean': {g: round(float(col(f'{g}_cpu').mean()), 1)
                                                  for g in GROUP_NAMES},
            'by_group_rss_gb_peak': {g: round(float(col(f'{g}_rss_gb').max()), 2)
                                     for g in GROUP_NAMES}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--world', required=True)
    a = ap.parse_args()
    run = json.load(open(os.path.join(a.run_dir, 'run.json')))
    names = run['robots']
    man_path = os.path.join(a.run_dir, 'manifest.json')
    man = json.load(open(man_path)) if os.path.exists(man_path) else {}
    campaign = layouts.poses(layouts.load(os.path.join(HERE, '..', 'config', 'start_layouts.yaml')), 'factory',
                             layouts.DEFAULT_LAYOUT, len(names))
    spawn = {k: tuple(v) for k, v in man.get('start_poses_world', dict(zip(names, campaign, strict=False))).items()}
    origin = tuple(man['canvas']['origin']) if 'canvas' in man else CANVAS_ORIGIN
    size = tuple(man['canvas']['size_cells']) if 'canvas' in man else CANVAS_SIZE
    box = tuple(man.get('score_box', HALL))
    truth = w.true_map(a.world)
    # reachable from ANY start (gap-closure Phase 2; was robot1's start only: the same for every campaign run,
    # whose starts are all in one region)
    reach = np.zeros(truth.data.shape, bool)
    for n in names:
        reach |= w.reachable(truth, spawn[n][:2])
    maps = np.load(os.path.join(a.run_dir, 'maps.npz'))
    out = {'robots': len(names), 'stop_condition': run['result'] or 'NONE (run did not finish)'}
    t0, t1 = run['t_start'], run['t_end']
    out['time_start_to_stop_sim_s'] = round(t1 - t0, 1) if run['result'] else nc('no stop condition fired')
    out['wall_to_sim_time_ratio'] = round(run['wall_elapsed_s'] / (t1 - t0), 2)

    res, ox, oy = maps['merged_info']
    est = on_truth_grid(maps['merged'], float(res), (float(ox), float(oy)), truth)
    out.update(map_scores(est, truth, reach, box))
    out['scoring'] = {'start_poses_from': 'manifest' if 'start_poses_world' in man else 'campaign default',
                      'canvas_origin': list(origin), 'canvas_size_cells': list(size), 'score_box': list(box),
                      'reachable_from': 'union of all start poses',
                      'reachable_m2': round(float(reach.sum()) * truth.res ** 2, 2)}

    tracks = read_tracks(os.path.join(a.run_dir, 'truth.csv'))
    missing = [n for n in names if n not in tracks]
    if missing:
        raise SystemExit(f'no ground truth recorded for {missing}')
    lengths = {}
    for n in names:
        t = tracks[n]
        t = t[(t[:, 0] >= t0) & (t[:, 0] <= t1)]
        lengths[n] = round(float(np.hypot(np.diff(t[:, 1]), np.diff(t[:, 2])).sum()), 2)
    out['path_length_m'] = {'per_robot': lengths, 'team': round(sum(lengths.values()), 2)}

    # collisions: every sample from spawn to the end of the recording, on a common 20 Hz time grid
    lo, hi = max(tracks[n][0, 0] for n in names), min(tracks[n][-1, 0] for n in names)
    times = np.arange(lo, hi, 0.05)
    poses = {n: at_times(tracks[n], times) for n in names}
    shapes = []
    for z in (0.02, 0.08, 0.14, 0.214):
        shapes += [x for x in w.shapes(a.world, z=z) if x not in shapes]
    safety = {'collisions': 0, 'near_collisions': 0, 'obstacle': {}, 'robot_pairs': {}, 'min_gap_m': None}
    best = math.inf
    for n in names:
        res_n = s1.safety(poses[n], shapes)
        safety['obstacle'][n] = res_n
        safety['collisions'] += res_n['collisions']
        safety['near_collisions'] += res_n['near_collisions']
        if res_n['min_gap_m'] is not None:
            best = min(best, res_n['min_gap_m'])
    for i, j in itertools.combinations(names, 2):
        pi, pj = poses[i], poses[j]
        close = np.hypot(pi[:, 0] - pj[:, 0], pi[:, 1] - pj[:, 1]) < 0.8
        gaps = [s1.gap(p, ('box', q[0], q[1], q[2], s1.LEN, s1.WID)) if c else 1.0
                for p, q, c in zip(pi, pj, close, strict=False)]
        col, near = episodes(gaps)
        low = min(gaps)
        centre = np.hypot(pi[:, 0] - pj[:, 0], pi[:, 1] - pj[:, 1])
        k = int(np.argmin(centre))
        pen = max((penetration_m(p, q) for p, q, c in zip(pi, pj, close, strict=False) if c), default=0.0)
        worst = int(np.argmin(gaps))
        safety['robot_pairs'][f'{i}-{j}'] = {'collisions': col, 'near_collisions': near,
                                             'min_gap_m': round(low, 3) if low < 1.0 else None,
                                             'min_centre_distance_m': round(float(centre[k]), 3),
                                             'min_centre_distance_t': round(float(times[k]), 1),
                                             'closest_gap_t': round(float(times[worst]), 2) if low < 1.0 else None,
                                             'deepest_penetration_mm': round(1000 * pen, 1)}
        safety['collisions'] += col
        safety['near_collisions'] += near
        best = min(best, low)
    safety['min_gap_m'] = None if best == math.inf else round(best, 3)
    prs = safety['robot_pairs'].values()
    safety['min_robot_gap_m'] = min((v['min_gap_m'] for v in prs if v['min_gap_m'] is not None), default=None)
    safety['min_robot_centre_distance_m'] = min((v['min_centre_distance_m'] for v in prs), default=None)
    safety['robot_contacts'] = sum(v['collisions'] for v in prs)
    safety['deepest_robot_penetration_mm'] = max((v['deepest_penetration_mm'] for v in prs), default=0.0)
    out['safety'] = safety
    out['run_failed_collision'] = safety['collisions'] > 0

    # per-robot maps on the canvas (same placement as the merger)
    canvases, missing_maps = {}, [n for n in names if n not in maps.files]
    for n in names:
        if n in missing_maps:
            continue
        r, x, y = maps[n + '_info']
        canvas = np.full((size[1], size[0]), -1, np.int8)
        canvases[n] = resample_into(canvas, maps[n], float(r), (float(x), float(y)), spawn[n], CANVAS_RES, origin)
    dist = cv2.distanceTransform((truth.data != w.OCC).astype(np.uint8), cv2.DIST_L2, 5) * truth.res

    if len(names) < 2:
        reason = 'one robot: there is no robot pair'
        out['inter_robot_alignment_error'] = nc(reason)
        out['multi_observed_disagreement'] = nc('one robot: no cell can be observed by two robots')
        out['map_merge_converged'] = nc(reason)
    elif missing_maps:
        reason = f'no local map recorded for {missing_maps}'
        out['inter_robot_alignment_error'] = nc(reason)
        out['multi_observed_disagreement'] = nc(reason)
        out['map_merge_converged'] = nc(reason)
    else:
        corr = {}
        for n in names:
            rows, cols = np.nonzero(canvases[n] >= 65)
            xy = np.stack([origin[0] + (cols + 0.5) * CANVAS_RES,
                           origin[1] + (rows + 0.5) * CANVAS_RES], axis=1)
            corr[n] = (register(xy, np.array(spawn[n][:2]), dist, truth) if len(xy) >= 200 else None,
                       len(xy), xy)
        pairs, ok = {}, True
        for i, j in itertools.combinations(names, 2):
            key = f'{i}-{j}'
            (ci, _, xi), (cj, _, xj) = corr[i], corr[j]
            if ci is None or cj is None:
                pairs[key] = nc('registration to the true walls failed (under 200 occupied cells, or '
                                'optimum outside +-0.6 m / +-5 deg)')
                ok = False
                continue
            mid = (np.vstack([xi, xj])).mean(axis=0)
            pi, pj = uncorrect(mid, spawn[i][:2], ci), uncorrect(mid, spawn[j][:2], cj)
            d, dy = math.hypot(pi[0] - pj[0], pi[1] - pj[1]), abs(math.degrees(ci[2] - cj[2]))
            pairs[key] = {'translation_m': round(d, 3), 'yaw_deg': round(dy, 2)}
            ok = ok and d <= CONVERGED_XY and dy <= CONVERGED_YAW
        out['inter_robot_alignment_error'] = pairs
        out['map_correction_per_robot'] = {
            n: None if c[0] is None else {'dx_m': round(c[0][0], 3), 'dy_m': round(c[0][1], 3),
                                          'yaw_deg': round(math.degrees(c[0][2]), 2)} for n, c in corr.items()}
        out['map_merge_converged'] = ok
        direct = {f'{i}-{j}': map_shift(canvases[i] >= 65, canvases[j] >= 65, CANVAS_RES, origin) for i, j in itertools.combinations(names, 2)}
        shifts = {k: {'translation_m': round(math.hypot(v[0], v[1]), 3), 'yaw_deg': round(abs(math.degrees(v[2])), 2), 'shared_wall_cells': v[3]}
                  if v[0] is not None else {'translation_m': None, 'shared_wall_cells': v[3]} for k, v in direct.items() if v is not None}
        out['robot_map_shift'] = shifts
        out['robot_maps_agree'] = all(v['translation_m'] is not None and v['translation_m'] <= CONVERGED_XY and v['yaw_deg'] <= CONVERGED_YAW
                                      for v in shifts.values()) if shifts else nc('no two robot maps share enough walls')
        stack = np.stack([canvases[n] for n in names])
        observers = (stack >= 0).sum(axis=0)
        multi = observers >= 2
        disagree = multi & (stack >= 65).any(axis=0) & ((stack >= 0) & (stack < 65)).any(axis=0)
        out['multi_observed_disagreement'] = {
            'cells_observed_by_2_or_more': int(multi.sum()), 'cells_disagreeing': int(disagree.sum()),
            'fraction': round(float(disagree.sum() / multi.sum()), 4)} if multi.any() else \
            nc('no cell observed by two robots')

    pub = run['messages_published']
    peers = len(names) - 1
    out['inter_robot_messages'] = {
        'definition': "deliveries of one robot's pose message to each other robot (goal claims no longer exist: "
                      "the allocator owns them)",
        'pose': sum(pub['pose'].values()) * peers, 'total': sum(pub['pose'].values()) * peers,
        'published_per_robot': {'pose': pub['pose']}}
    out['robot_to_central_messages'] = {'map_uploads': sum(pub['map_upload'].values()),
                                        'status': sum(pub['status'].values()), 'goal_results': sum(pub['result'].values())}
    out['central_to_robot_messages'] = {'assignments': pub['assign']}
    out['goal_attempts'] = run.get('goal_attempts')
    out['stop_rule'] = run.get('stop_rule')

    # coverage over time, and the time at which fixed coverage levels were reached
    series = []
    for path in sorted(glob.glob(os.path.join(a.run_dir, 'coverage_maps', '*.npz'))):
        t = int(os.path.basename(path)[:-4])
        if t < t0:
            continue
        m = np.load(path)
        r, x, y = m['merged_info']
        g = on_truth_grid(m['merged'], float(r), (float(x), float(y)), truth)
        series.append([round(t - t0, 1),
                       round(100 * np.count_nonzero((g.data >= 0) & reach) / np.count_nonzero(reach), 2)])
    out['coverage_over_time_s_pct'] = series

    levels = {}
    for lvl in COVERAGE_LEVELS:
        hit = [t for t, pct in series if pct >= lvl]
        levels[f'{lvl}_pct'] = hit[0] if hit else nc(f'not reached (final {out["coverage_pct"]} %)')
    out['time_to_coverage_sim_s'] = {'resolution_s': 5, 'since_team_start': levels}
    out['division'] = division(a.run_dir, names, tracks, t0, t1, spawn, canvases, truth, origin, size, box)
    out.update(efficiency(out, est, truth, reach, t0, t1))
    out['robot_utilization'] = utilization(os.path.join(a.run_dir, 'explorer_states.csv'), names, t0, t1)
    out['latency_ms'] = latencies(a.run_dir)
    out['bandwidth'] = bandwidth(os.path.join(a.run_dir, 'bandwidth.csv'), t0, t1)
    out['resources'] = resources(os.path.join(a.run_dir, 'resources.csv'))

    events = os.path.join(a.run_dir, 'safety_events.jsonl')
    if os.path.exists(events):
        out['safety_supervisor_status_changes'] = sum(1 for _ in open(events))
    with open(os.path.join(a.run_dir, 'metrics.json'), 'w') as fh:
        json.dump(out, fh, indent=1)

    img = np.full(truth.data.shape, 190, np.uint8)
    img[est.data == 0], img[est.data >= 65] = 255, 0
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    occ = truth.data == w.OCC
    edge = occ & ~(cv2.erode(occ.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    img[edge & ~(est.data >= 65)] = (80, 170, 80)
    for n, colour in zip(names, layouts.colours_bgr(len(names)), strict=False):
        cells = [truth.cell(x, y) for _, x, y, _ in tracks[n][::5]]
        for p, q in zip(cells, cells[1:], strict=False):
            cv2.line(img, (p[1], p[0]), (q[1], q[0]), colour, 2)
        cv2.circle(img, (cells[0][1], cells[0][0]), 5, colour, -1)
    cv2.imwrite(os.path.join(a.run_dir, 'map.png'), np.flipud(img))
    print(json.dumps({k: v for k, v in out.items() if k != 'coverage_over_time_s_pct'}, indent=1))


if __name__ == '__main__':
    main()
