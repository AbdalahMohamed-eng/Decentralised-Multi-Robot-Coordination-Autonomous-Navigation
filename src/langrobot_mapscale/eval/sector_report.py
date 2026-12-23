#!/usr/bin/env python3
"""EVAL ONLY: report of a strategy:=sector run (reads the run folder; the true map only for scoring).

    sector_report.py <run_dir>     -> sector_report.json and a text report on stdout

Coverage over time (metrics.json), each sector's share of the mapped free area of the final merged map and its own
coverage of the true free area in that sector, idle time per robot (share and the longest wait for a goal,
explorer_states.csv), overlap (metrics division: overlap_ratio raw; "by another robot" duplicated exploration, the
closest available measure of avoidable overlap), collisions, and every help-mode switch (allocator.json).
"""
import csv
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'langrobot_mapscale')]
import check_worlds  # noqa: E402
import layouts  # noqa: E402
import sectors  # noqa: E402
import worldmap as w  # noqa: E402  (path set by check_worlds)

FREE_BELOW = 25          # OccupancyGrid value < this = free (as the allocator's ExploreParams.free_threshold)
EVERY_S = 60             # coverage table step [sim s]


def sector_cells(shape, origin, res, frame, n):
    """Sector index of every cell centre of a grid (sectors.sector_indices, the allocator's own rule)."""
    rows, cols = np.mgrid[0:shape[0], 0:shape[1]]
    return sectors.sector_indices(origin[0] + (cols + 0.5) * res, origin[1] + (rows + 0.5) * res, frame, n)


def main(run):
    man = json.load(open(os.path.join(run, 'manifest.json')))
    plan = man['sector_plan']
    if plan is None:
        raise SystemExit('not a strategy:=sector run (manifest sector_plan is null)')
    n, frame = plan['n'], (plan['centre'][0], plan['centre'][1], plan['heading_rad'])
    m = json.load(open(os.path.join(run, 'metrics.json')))
    out = {'plan': plan}
    curve = m.get('coverage_over_time_s_pct') or []
    out['coverage_over_time'] = [c for c in curve if int(c[0]) % EVERY_S < 5] + ([curve[-1]] if curve else [])
    out['final_coverage_pct'] = m.get('coverage_pct')
    # sectors: share of the mapped free area (final merged map) and coverage of the true free area in each
    snap = sorted(glob.glob(os.path.join(run, 'coverage_maps', '*.npz')))[-1]
    z = np.load(snap)
    merged, info = z['merged'], z['merged_info']
    res, origin = float(info[0]), (float(info[1]), float(info[2]))
    free = (merged >= 0) & (merged < FREE_BELOW)
    sec = sector_cells(merged.shape, origin, res, frame, n)
    wname = man['world']['name']
    cfg = layouts.load(os.path.join(HERE, '..', 'config', 'worlds.yaml'))[wname]
    truth = w.true_map(check_worlds.world_path(wname, cfg))
    tfree = truth.data == w.FREE
    tsec = sector_cells(tfree.shape, truth.origin, truth.res, frame, n)
    total = int(free.sum())
    rows = []
    for s in plan['sectors']:
        k = s['index']
        mapped_m2 = float((free & (sec == k)).sum()) * res * res
        true_m2 = float((tfree & (tsec == k)).sum()) * truth.res ** 2
        rows.append({'sector': k, 'name': s['name'], 'robot': s['robot'], 'mapped_free_m2': round(mapped_m2, 1),
                     'share_of_mapped': round(mapped_m2 / (total * res * res), 4) if total else None,
                     'true_free_m2': round(true_m2, 1),
                     'mapped_over_true_free': round(mapped_m2 / true_m2, 4) if true_m2 else None})
    out['sectors'] = rows
    # idle per robot
    util = m['robot_utilization']['per_robot_share']
    states = list(csv.DictReader(open(os.path.join(run, 'explorer_states.csv'))))
    idle = {}
    for robot in sorted(util, key=lambda s: int(s[5:])):
        st = [(float(r['t']), r['state']) for r in states if r['robot'] == robot]
        waits = [t1 - t0 for (t0, s0), (t1, _) in zip(st, st[1:], strict=False) if s0 == 'IDLE']
        idle[robot] = {'idle_share': util[robot]['idle'], 'idle_waits': len(waits),
                       'mean_wait_s': round(float(np.mean(waits)), 1) if waits else 0.0,
                       'longest_wait_s': round(max(waits), 1) if waits else 0.0}
    out['idle'] = idle
    div = m.get('division') or {}
    out['overlap'] = {'overlap_ratio_raw': div.get('overlap_ratio'),
                      'duplicated_exploration_by_another_robot': div.get('duplicated_exploration_team_by_another_robot'),
                      'avoidable_overlap': 'not available (no separate measure yet)'}
    out['collisions'] = m['safety']['collisions']
    out['near_collisions'] = m['safety']['near_collisions']
    alloc = json.load(open(os.path.join(run, 'allocator.json')))
    out['sector_switches'] = alloc.get('sector_switches', [])
    out['stop'] = {'condition': m.get('stop_condition'), 'sim_s': m.get('time_start_to_stop_sim_s')}
    with open(os.path.join(run, 'sector_report.json'), 'w') as fh:
        json.dump(out, fh, indent=1)
    print(f"stop {out['stop']}, final coverage {out['final_coverage_pct']} %, collisions {out['collisions']}")
    print('coverage over time [t since start s, %]:', out['coverage_over_time'])
    for r in rows:
        print(f"  sector {r['sector']} {r['name']:<12} {r['robot']}: {r['mapped_free_m2']} m2 mapped "
              f"({r['share_of_mapped']}), true free {r['true_free_m2']} m2, mapped/true {r['mapped_over_true_free']}")
    for robot, s in idle.items():
        print(f'  {robot}: {s}')
    print('overlap', out['overlap'])
    print('switches', out['sector_switches'])


if __name__ == '__main__':
    main(sys.argv[1])
