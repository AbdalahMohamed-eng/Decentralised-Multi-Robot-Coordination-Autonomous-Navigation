#!/usr/bin/env python3
"""Per-run report and summary table from recorded run directories.

    report.py <run_dir>... [--world W.sdf] [--summary summary.md] [--plots DIR]

Writes <run_dir>/report.json. Mapping scores need --world and a recorded map; they are left out
otherwise. A run with no result file or no poses is listed as such, never dropped.
A world that cannot be scored (see worldmap.py) still gives a report: the reason is written as
mapping_error and listed under the table.
Position RMSE (estimated pose against ground truth) needs poses recorded with estimates.
--plots writes coverage_over_time.png and speed_accuracy.png (see plots.py); both need --world.
"""
import argparse
import glob
import json
import os

import numpy as np

import metrics as m
import resources
import worldmap as w

SPAWN_RADIUS = 0.115


def read_jsonl(path):
    if not os.path.exists(path):
        return []
    with open(path) as fh:
        return [json.loads(line) for line in fh if line.endswith('\n')]


def read_map(path):
    with np.load(path) as z:
        return w.Grid(z['data'], float(z['res']), tuple(float(v) for v in z['origin'])), float(z['t'])


def mapping_scores(run_dir, world, map_pose):
    truth = w.true_map(world)
    reach = w.reachable(truth, map_pose[:2], SPAWN_RADIUS)
    history = []
    for path in sorted(glob.glob(os.path.join(run_dir, 'map_*.npz'))):
        est, t = read_map(path)
        history.append((t, m.coverage(m.to_truth_frame(est, truth, map_pose), reach)))
    est, t = read_map(os.path.join(run_dir, 'map.npz'))
    est = m.to_truth_frame(est, truth, map_pose)
    history.append((t, m.coverage(est, reach)))
    precision, recall = m.wall_scores(est, truth, reach)
    return {'coverage': round(history[-1][1], 4), 'time_to_90_s': m.time_to(history),
            'wall_precision': round(precision, 4), 'wall_recall': round(recall, 4),
            'free_iou': round(m.free_iou(est, truth, reach), 4),
            'coverage_curve': [(round(a, 1), round(b, 4)) for a, b in history]}


def report(run_dir, world=None):
    out = {'run': os.path.basename(os.path.normpath(run_dir)), 'verdict': 'NO RESULT'}
    result = os.path.join(run_dir, 'result.json')
    if os.path.exists(result):
        with open(result) as fh:
            res = json.load(fh)
        out['verdict'] = 'PASS' if res.get('pass') else 'FAIL'
        out['probe_collisions'] = len(res.get('_collisions', []))
        out['sim_time_s'], out['wall_time_s'] = res.get('_sim_time_s'), res.get('_wall_time_s')
        if out['sim_time_s'] and out['wall_time_s']:
            out['real_time_factor'] = round(out['sim_time_s'] / out['wall_time_s'], 3)
    rows = [r for r in read_jsonl(os.path.join(run_dir, 'poses.jsonl')) if r['p']]
    if rows:
        out['robots_seen'] = max(len(r['p']) for r in rows)
        out['path_length_m'] = round(m.path_length(rows), 2)
        out.update(m.safety(rows))
    start = next((r['p']['leader'] for r in rows if 'leader' in r['p']), None)
    if start:                       # map frame = leader start pose in the world
        pairs = m.position_pairs(rows, tuple(start))
        if pairs:
            out['position_rmse_m'] = {k: round(m.position_rmse(v), 4) for k, v in sorted(pairs.items())}
            out['position_samples'] = {k: len(v) for k, v in sorted(pairs.items())}
    out.update(resources.summarise(read_jsonl(os.path.join(run_dir, 'resources.jsonl'))))
    if world and start and os.path.exists(os.path.join(run_dir, 'map.npz')):
        try:
            out['mapping'] = mapping_scores(run_dir, world, tuple(start))
        except ValueError as e:     # unsupported world or start pose: keep the rest of the report
            out['mapping_error'] = str(e)
    with open(os.path.join(run_dir, 'report.json'), 'w') as fh:
        json.dump(out, fh, indent=1)
    return out


COLUMNS = [('run', 'Run'), ('verdict', 'Verdict'), ('sim_time_s', 'Sim s'), ('wall_time_s', 'Wall s'),
           ('real_time_factor', 'RTF'), ('robots_seen', 'Robots'), ('path_length_m', 'Path m'),
           ('min_gap_m', 'Min gap m'), ('collisions', 'Collisions'), ('cpu_mean_pct', 'CPU %'),
           ('ram_max_mb', 'RAM MB')]


def table(reports):
    cols = [(k, h) for k, h in COLUMNS if any(k in r for r in reports)]
    lines = ['| ' + ' | '.join(h for _, h in cols) + ' |', '|' + '---|' * len(cols)]
    lines += ['| ' + ' | '.join('-' if r.get(k) is None else str(r[k]) for k, _ in cols) + ' |' for r in reports]
    return '\n'.join(lines) + '\n'


def rmse_table(reports):
    """Position RMSE, one row per run and one column per robot; '' if no run has estimates."""
    robots = sorted({k for r in reports for k in r.get('position_rmse_m', {})},
                    key=lambda n: (n != 'leader', n))
    if not robots:
        return ''
    lines = ['Position RMSE [m], estimated pose against ground truth', '',
             '| Run | ' + ' | '.join(robots) + ' |', '|' + '---|' * (len(robots) + 1)]
    lines += ['| ' + r['run'] + ' | ' + ' | '.join(str(r.get('position_rmse_m', {}).get(k, '-')) for k in robots) + ' |'
              for r in reports]
    return '\n'.join(lines) + '\n'


def unscored_list(reports):
    """Why mapping scores are missing, one line per affected run; '' if none."""
    lines = [f"- {r['run']}: {r['mapping_error']}" for r in reports if 'mapping_error' in r]
    return '\n'.join(['Mapping not scored', ''] + lines) + '\n' if lines else ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dirs', nargs='+')
    ap.add_argument('--world')
    ap.add_argument('--summary')
    ap.add_argument('--plots', metavar='DIR')
    a = ap.parse_args()
    reports = [report(d, a.world) for d in a.run_dirs if os.path.isdir(d)]
    text = table(reports)
    for extra in (rmse_table(reports), unscored_list(reports)):
        if extra:
            text += '\n' + extra
    if a.summary:
        with open(a.summary, 'w') as fh:
            fh.write(text)
    print(text, end='')
    if a.plots:
        import plots          # matplotlib is loaded only when plots are asked for
        for path in plots.save(reports, a.plots, a.world):
            print(path)


if __name__ == '__main__':
    main()
