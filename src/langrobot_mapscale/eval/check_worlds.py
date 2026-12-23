#!/usr/bin/env python3
"""Offline checks of the worlds and start layouts against the true map (ground truth: evaluation side only).

    check_worlds.py [--write-ground-truth] [--out report.json]

For every world in config/worlds.yaml:
  * worldmap.py builds the true map (fails on meshes / unknown includes) and the region reachable from the starts
  * the score box contains every start; the canvas contains the whole true map
  * --write-ground-truth: worlds/ground_truth/<world>.pgm/.yaml (occupancy at LiDAR height) and
    <world>_traversable.pgm/.yaml (coverage denominator), in the format of export_ground_truth.py
    (feature/factory-world 7f8df26); the copied factory_large files are reproduced and compared byte for byte
For every layout of that world (all its poses), check_layout():
  * clearance at each start >= START_CLEARANCE, and along the 2.0 m start-up drive (explorer.py BOOT) >= LANE_CLEARANCE
  * starts >= MIN_START_SEPARATION apart, start-up drives >= MIN_LANE_SEPARATION apart
  * every start in the region reachable (robot radius ROBOT_RADIUS) from start 1
For every narrow passage of the world (worlds.yaml passages), check_passage() on the true map: the straight line start
-> through -> goal keeps ROBOT_RADIUS clearance; eval/drive_through.py applies the same function to the driven track.
Exit status 1 if anything fails. eval/manifest.py calls check_layout() before every run.
"""
import argparse
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
REPO = os.path.dirname(PKG)
sys.path[:0] = [os.path.join(PKG, 'langrobot_mapscale'), os.path.join(REPO, 'langrobot_stage1', 'eval')]
import layouts  # noqa: E402
import worldmap as w  # noqa: E402

ROBOT_RADIUS = 0.20          # [m] leader_nav2_params.yaml robot_radius (Nav2 costmaps)
START_CLEARANCE = 0.30       # [m] robot radius + 0.10 m
BOOT_M = 2.0                 # [m] explorer.py: open-loop start-up drive (BOOT, `want = 2.0`)
LANE_CLEARANCE = 0.25        # [m] robot radius + 0.05 m along that drive
MIN_START_SEPARATION = 1.0   # [m] centre distance (the campaign row is 1.2 m apart)
MIN_LANE_SEPARATION = 0.6    # [m] between two start-up drives: two robot radii + 0.2 m
METRIC_RADIUS = 0.115        # [m] METRICS.md coverage disc
PGM_OCC, PGM_UNKNOWN, PGM_FREE = 0, 205, 254
GOAL_TOLERANCE = 0.25        # [m] leader_nav2_params.yaml general_goal_checker xy_goal_tolerance
DRIVE_MIN_CLEARANCE = 0.5    # [m] owner, 2026-12-19: drive-through pass criterion, track clearance to the true map


def world_path(name, cfg):
    rel = cfg['file']
    if rel.startswith('bringup/'):
        return os.path.join(REPO, 'langrobot_bringup', 'worlds', rel[len('bringup/'):])
    return os.path.join(PKG, rel)


def world_config(table, name, world_file):
    """The entry of config/worlds.yaml, or for a world without one: the scoring canvas (with 5 m around the true map)
    and the score box (the true map without its margin) computed from the world file. EVAL ONLY, never a runtime input."""
    if name in table:
        return table[name]
    t = w.true_map(world_file)
    rows, cols = t.data.shape
    x0, y0 = t.origin
    x1, y1 = x0 + cols * t.res, y0 + rows * t.res
    m = 0.5                                                     # worldmap.true_map margin
    return {'file': os.path.abspath(world_file), 'computed_from_world_file': True,
            'canvas': {'origin': [round(x0 - 5.0, 2), round(y0 - 5.0, 2)], 'size': [cols + 200, rows + 200]},
            'score_box': [round(v, 2) for v in (x0 + m, y0 + m, x1 - m, y1 - m)], 'overhead_camera': None}


def seg_dist(a, b, c, d):
    """Distance between segments ab and cd (2-D, no intersection test needed for parallel-ish lanes)."""
    def ps(p, q, r):
        dx, dy = r[0] - q[0], r[1] - q[1]
        n = dx * dx + dy * dy
        t = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - q[0]) * dx + (p[1] - q[1]) * dy) / n))
        return math.dist(p, (q[0] + t * dx, q[1] + t * dy))

    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    if cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0:
        return 0.0
    return min(ps(a, c, d), ps(b, c, d), ps(c, a, b), ps(d, a, b))


def check_layout(truth, start):
    """Problems (strings) of a list of start poses on a true map; [] if none."""
    free = (truth.data == w.FREE).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * truth.res
    rows, cols = dist.shape

    def clear(x, y):
        r, c = truth.cell(x, y)
        return float(dist[r, c]) if 0 <= r < rows and 0 <= c < cols else 0.0
    out, lanes = [], []
    for k, (x, y, yaw) in enumerate(start, 1):
        if clear(x, y) < START_CLEARANCE:
            out.append(f'robot{k}: clearance {clear(x, y):.2f} m < {START_CLEARANCE} m at the start')
        lane = [(x + s * math.cos(yaw), y + s * math.sin(yaw)) for s in np.arange(0.0, BOOT_M + 1e-9, truth.res)]
        worst = min(clear(*p) for p in lane)
        if worst < LANE_CLEARANCE:
            out.append(f'robot{k}: clearance {worst:.2f} m < {LANE_CLEARANCE} m on its {BOOT_M} m start-up drive')
        lanes.append((lane[0], lane[-1]))
    for i in range(len(start)):
        for j in range(i + 1, len(start)):
            d = math.dist(start[i][:2], start[j][:2])
            if d < MIN_START_SEPARATION:
                out.append(f'robot{i + 1}-robot{j + 1}: starts {d:.2f} m apart < {MIN_START_SEPARATION} m')
            ld = seg_dist(*lanes[i], *lanes[j])
            if ld < MIN_LANE_SEPARATION:
                out.append(f'robot{i + 1}-robot{j + 1}: start-up drives {ld:.2f} m apart < {MIN_LANE_SEPARATION} m')
    r0, c0 = truth.cell(*start[0][:2])
    if not (0 <= r0 < rows and 0 <= c0 < cols):
        return out + ['robot1: outside the true map']
    try:
        reach = w.reachable(truth, start[0][:2], robot_radius=ROBOT_RADIUS)
        for k, (x, y, _) in enumerate(start[1:], 2):
            r, c = truth.cell(x, y)
            if not (0 <= r < rows and 0 <= c < cols) or not reach[r, c]:
                out.append(f'robot{k}: not reachable from robot1 (robot radius {ROBOT_RADIUS} m)')
    except ValueError as e:
        out.append(str(e))
    return out


def check_passage(truth, track, passage, robot_radius=ROBOT_RADIUS, goal_tolerance=GOAL_TOLERANCE):
    """Did a track [(x, y), ...] pass through a narrow passage (worlds.yaml passages entry) without touching anything?

    through: the track comes within width / 2 of the passage centre; clear: its smallest distance to an occupied or
    unknown cell of the true map stays >= robot_radius (the robot as the Nav2 circle, not its rectangle: a lower bound
    on contact, not proof of no contact); arrived: the last point is within goal_tolerance of the goal."""
    free = (truth.data == w.FREE).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * truth.res
    rows, cols = dist.shape

    def clear(x, y):
        r, c = truth.cell(x, y)
        return float(dist[r, c]) if 0 <= r < rows and 0 <= c < cols else 0.0
    if not track:
        return {'ok': False, 'problems': ['empty track']}
    through_m = min(math.dist(p, passage['through']) for p in track)
    min_clear = min(clear(*p) for p in track)
    arrive_m = math.dist(track[-1], passage['goal'][:2])
    problems = []
    if through_m > passage['width'] / 2:
        problems.append(f'did not pass through: closest {through_m:.2f} m from the centre > {passage["width"] / 2} m')
    if min_clear < robot_radius:
        problems.append(f'clearance {min_clear:.2f} m < robot radius {robot_radius} m')
    if arrive_m > goal_tolerance:
        problems.append(f'ended {arrive_m:.2f} m from the goal > {goal_tolerance} m')
    return {'ok': not problems, 'problems': problems, 'closest_to_centre_m': round(through_m, 3),
            'min_clearance_m': round(min_clear, 3), 'end_to_goal_m': round(arrive_m, 3), 'points': len(track)}


def drive_through_verdict(track_check, passage, end_to_path_end, min_clearance=DRIVE_MIN_CLEARANCE,
                          goal_tolerance=GOAL_TOLERANCE):
    """Drive-through pass criterion (owner, 2026-12-19): the track crossed the passage (within width / 2 of its
    centre), kept >= min_clearance from the true map, and ended within goal_tolerance of the LAST planned path's end.

    The controller's goal checker tests the path's last pose, not the requested goal (nav2_controller
    controller_server.cpp:455, :589-607), and Smac Hybrid ends a path within its tolerance (default 0.25 m) of the
    goal, so the distance to the requested goal (track_check['end_to_goal_m']) is logged but not judged."""
    problems = []
    if not track_check.get('points'):
        return {'ok': False, 'problems': ['empty track']}
    crossed = track_check['closest_to_centre_m'] <= passage['width'] / 2
    if not crossed:
        problems.append(f"did not pass through: closest {track_check['closest_to_centre_m']:.2f} m from the centre")
    if track_check['min_clearance_m'] < min_clearance:
        problems.append(f"clearance {track_check['min_clearance_m']:.2f} m < {min_clearance} m")
    if end_to_path_end is None:
        problems.append('no planned path end')
    elif end_to_path_end > goal_tolerance:
        problems.append(f'ended {end_to_path_end:.2f} m from the path end > {goal_tolerance} m')
    return {'ok': not problems, 'problems': problems, 'crossed': crossed,
            'min_clearance_m': track_check['min_clearance_m'], 'end_to_path_end_m': end_to_path_end,
            'end_to_goal_m': track_check['end_to_goal_m'],
            'criterion': f'crossed, clearance >= {min_clearance} m, end within {goal_tolerance} m of the path end'}


def straight(points, step):
    """Points every step [m] along the polyline points [(x, y), ...]."""
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    return out + [tuple(points[-1])]


def next_leg(line, xy, passable):
    """Index of the end of the next drive-through leg: from the point of line [(x, y), ...] nearest to xy, the last
    point of the unbroken run of points with passable(x, y) True (eval/drive_through.py: known and not lethal in the
    global costmap). The goal is line[-1]."""
    k = min(range(len(line)), key=lambda i: math.dist(line[i], xy))
    while k + 1 < len(line) and passable(*line[k + 1]):
        k += 1
    return k


def write_map(path, image, grid):
    if not cv2.imwrite(path + '.pgm', image[::-1]):
        raise OSError(f'cannot write {path}.pgm')
    with open(path + '.yaml', 'w') as fh:
        fh.write(f'image: {os.path.basename(path)}.pgm\nmode: trinary\nresolution: {grid.res}\n'
                 f'origin: [{grid.origin[0]:.3f}, {grid.origin[1]:.3f}, 0.0]\n'
                 'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def ground_truth_images(world, start_xy):
    """As export_ground_truth.py (7f8df26): occupancy (free = connected to start_xy) and traversable mask."""
    grid = w.true_map(world, res=0.05)
    inside = w.reachable(grid, start_xy, robot_radius=0.0)
    occ = np.full(grid.data.shape, PGM_UNKNOWN, np.uint8)
    occ[inside] = PGM_FREE
    occ[grid.data == w.OCC] = PGM_OCC
    trav = np.where(w.reachable(grid, start_xy, robot_radius=METRIC_RADIUS), PGM_FREE, PGM_OCC).astype(np.uint8)
    return grid, occ, trav


def reproduce_factory_large():
    """The copied factory_large ground truth must be what this code makes from the copied world (start 0, 0)."""
    gt = os.path.join(PKG, 'worlds', 'ground_truth')
    grid, occ, trav = ground_truth_images(os.path.join(PKG, 'worlds', 'factory_large.sdf'), (0.0, 0.0))
    tmp = os.path.join(gt, '.reproduce_factory_large')
    write_map(tmp, occ, grid)
    write_map(tmp + '_traversable', trav, grid)
    same = {}
    for suffix in ('.pgm', '.yaml', '_traversable.pgm', '_traversable.yaml'):
        a, b = open(tmp + suffix, 'rb').read(), open(os.path.join(gt, 'factory_large' + suffix), 'rb').read()
        b_text = b.replace(b'factory_large', b'.reproduce_factory_large')
        same[suffix] = a == b_text
        os.remove(tmp + suffix)
    return same


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--write-ground-truth', action='store_true')
    ap.add_argument('--out')
    a = ap.parse_args()
    worlds = layouts.load(os.path.join(PKG, 'config', 'worlds.yaml'))
    table = layouts.load(os.path.join(PKG, 'config', 'start_layouts.yaml'))
    report, failed = {}, False
    for name, cfg in worlds.items():
        path = world_path(name, cfg)
        truth = w.true_map(path)
        rec = {'file': os.path.relpath(path, REPO), 'true_map_cells': list(truth.data.shape[::-1]),
               'true_map_origin': [round(v, 3) for v in truth.origin], 'layouts': {}}
        x0, y0 = cfg['canvas']['origin']
        x1, y1 = x0 + cfg['canvas']['size'][0] * 0.05, y0 + cfg['canvas']['size'][1] * 0.05
        hi = (truth.origin[0] + truth.data.shape[1] * truth.res, truth.origin[1] + truth.data.shape[0] * truth.res)
        inside = x0 <= truth.origin[0] and y0 <= truth.origin[1] and hi[0] <= x1 and hi[1] <= y1
        rec['canvas_contains_true_map'] = inside
        failed |= not rec['canvas_contains_true_map']
        bx = cfg['score_box']
        all_starts = []
        for lay, poses in table.get(name, {}).items():
            start = layouts.poses(table, name, lay, len(poses))
            problems = check_layout(truth, start)
            problems += [f'robot{k}: outside score_box' for k, (x, y, _) in enumerate(start, 1)
                         if not (bx[0] < x < bx[2] and bx[1] < y < bx[3])]
            rec['layouts'][lay] = {'robots': len(start), 'sha256_7': layouts.layout_record(start)['sha256'],
                                   'problems': problems}
            failed |= bool(problems)
            all_starts += start
        rec['passages'] = {}
        for ps in cfg.get('passages', []):
            s = layouts.poses(table, name, ps['layout'], 1)[0]
            line = straight([s[:2], ps['through'], ps['goal'][:2]], truth.res)
            rec['passages'][ps['name']] = check_passage(truth, line, ps)
            failed |= not rec['passages'][ps['name']]['ok']
        reach = np.zeros(truth.data.shape, bool)
        for x, y, _ in all_starts:
            reach |= w.reachable(truth, (x, y), robot_radius=METRIC_RADIUS)
        rec['reachable_m2_union_of_starts'] = round(float(reach.sum()) * truth.res ** 2, 2)
        if a.write_ground_truth and name != 'factory':
            grid, occ, trav = ground_truth_images(path, all_starts[0][:2])
            base = os.path.join(PKG, 'worlds', 'ground_truth', name)
            write_map(base, occ, grid)
            write_map(base + '_traversable', trav, grid)
            rec['ground_truth_written'] = os.path.relpath(base, REPO) + '{,_traversable}.{pgm,yaml}'
        report[name] = rec
    report['factory_large_reproduced_byte_identical'] = reproduce_factory_large()
    failed |= not all(report['factory_large_reproduced_byte_identical'].values())
    text = json.dumps(report, indent=1)
    print(text)
    if a.out:
        with open(a.out, 'w') as fh:
            fh.write(text + '\n')
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
