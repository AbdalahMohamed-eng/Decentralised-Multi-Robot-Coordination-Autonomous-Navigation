#!/usr/bin/env python3
"""Collect every run's result.json into one CSV (no interpretation, no hand-typed numbers).

    summarize.py <log dir> <out.csv>
Columns: run, group, scenario, verdict, sim_s, wall_s, collisions, min_pair_centre_m, started, notes
verdict: PASS / FAIL from the scenario's own 'pass' field; NO_RESULT if the run produced none.
"""
import csv
import json
import os
import re
import sys

GROUPS = {'B0': 'baseline', 'B06base': 'baseline', 'F0': 'fixed-smoke', 'G1': 'post-fix safety',
          'G2': 'post-fix safety (INVALID: scan filter crash)', 'G3': 'post-fix safety', 'G4': 'leadership',
          'G5': 'formation integrity', 'G6': 'regression', 'H1': 'formation (formation_dev)',
          'D': 'integrated demonstration'}


def group(run):
    for k in sorted(GROUPS, key=len, reverse=True):
        if run.startswith(k):
            return GROUPS[k]
    return 'other'


def main(root, out):
    rows = []
    for run in sorted(os.listdir(root)):
        d = os.path.join(root, run)
        if not os.path.isdir(d) or not os.path.exists(os.path.join(d, 'meta.txt')):
            continue
        meta = open(os.path.join(d, 'meta.txt')).read()
        started = re.search(r'date: (\S+)', meta)
        row = {'run': run, 'group': group(run), 'scenario': (re.search(r'probe\.py (\S+(?: \S+)?)', meta) or [None, ''])[1],
               'started': started[1] if started else '', 'verdict': 'NO_RESULT', 'sim_s': '', 'wall_s': '',
               'collisions': '', 'min_pair_centre_m': '', 'notes': ''}
        f = os.path.join(d, 'result.json')
        if os.path.exists(f):
            r = json.load(open(f))
            row.update(verdict='PASS' if r.get('pass') else ('FAIL' if 'pass' in r else 'MEASURED'),
                       sim_s=r.get('_sim_time_s', ''), wall_s=r.get('_wall_time_s', ''),
                       collisions=len(r.get('_collisions', [])), min_pair_centre_m=r.get('_min_pair_centre_m', ''))
        else:
            row['notes'] = 'no result.json (aborted or harness timeout)'
        if 'G2' in run:
            row['notes'] = 'superseded: teammate_scan_filter startup crash invalidated the block (rerun as G3)'
        rows.append(row)
    with open(out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f'{len(rows)} runs -> {out}')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
