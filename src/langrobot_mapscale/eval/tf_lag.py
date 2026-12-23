#!/usr/bin/env python3
"""Summarise tf_lag.csv (eval/record.py) of a run: per robot, the SLAM map -> odom lag in sim seconds after the team
start (run.json t_start): mean, p95, max and the share of samples over the Nav2 transform_tolerance (0.5 s).

    tf_lag.py <run_dir>     ->  tf_lag.json, and a table on stdout
"""
import csv
import json
import os
import sys

import numpy as np

NAV2_TRANSFORM_TOLERANCE_S = 0.5   # leader_nav2_params.yaml transform_tolerance (the same for every robotK)


def summarise(rows, t_start):
    out = {}
    for robot in sorted({r['robot'] for r in rows}, key=lambda s: (len(s), s)):
        lag = np.array([float(r['lag_s']) for r in rows if r['robot'] == robot and float(r['t']) >= t_start])
        if lag.size == 0:
            out[robot] = None
            continue
        out[robot] = {'samples': int(lag.size), 'mean_s': round(float(lag.mean()), 3),
                      'p95_s': round(float(np.percentile(lag, 95)), 3), 'max_s': round(float(lag.max()), 3),
                      'share_over_tolerance': round(float((lag > NAV2_TRANSFORM_TOLERANCE_S).mean()), 4)}
    return out


def main(run):
    rows = list(csv.DictReader(open(os.path.join(run, 'tf_lag.csv'))))
    t_start = float(json.load(open(os.path.join(run, 'run.json'))).get('t_start') or 0.0)
    res = {'tolerance_s': NAV2_TRANSFORM_TOLERANCE_S, 't_start': t_start, 'robots': summarise(rows, t_start)}
    with open(os.path.join(run, 'tf_lag.json'), 'w') as fh:
        json.dump(res, fh, indent=1)
    for robot, s in res['robots'].items():
        print(robot, s)
    worst = max((s['max_s'] for s in res['robots'].values() if s), default=None)
    print(f'max lag {worst} s; pass (every robot max < {NAV2_TRANSFORM_TOLERANCE_S} s): '
          f'{worst is not None and worst < NAV2_TRANSFORM_TOLERANCE_S}')


if __name__ == '__main__':
    main(sys.argv[1])
