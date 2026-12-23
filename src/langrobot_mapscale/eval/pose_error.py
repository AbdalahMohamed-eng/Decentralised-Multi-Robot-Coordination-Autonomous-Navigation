#!/usr/bin/env python3
"""EVALUATOR ONLY. Pose error of every robot's SLAM + known-spawn pose against ground truth.

  pose_error.py <run_dir> [<run_dir> ...] [--after 35] [--margin 0.13]  ->  pose_error.json in each run dir, table on stdout

estimate.csv (what the stack believes: map frame = world frame through the known spawn pose) is compared with truth.csv
at the estimate's times. ATE = RMSE of the position difference without any alignment (the frame is defined by the spawn
pose, so a drifting frame is part of the error). RPE = RMSE of the error of the displacement over DELTA seconds
(drift rate, independent of a constant offset). 'over_margin' = share of samples with position error above the guard's
margin (0.13 m); 'over_0p5' above 0.5 m."""
import argparse
import json
import math
import os

import numpy as np

DELTA = 10.0


def load(path):
    d = {}
    with open(path) as fh:
        next(fh)
        for line in fh:
            t, r, x, y, yaw = line.strip().split(',')
            d.setdefault(r, []).append((float(t), float(x), float(y), float(yaw)))
    return {k: np.array(v) for k, v in d.items()}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def analyse(run, after, margin):
    est, tru = load(os.path.join(run, 'estimate.csv')), load(os.path.join(run, 'truth.csv'))
    out = {}
    for r, e in sorted(est.items()):
        t = tru.get(r)
        if t is None or len(t) < 2:
            continue
        e = e[e[:, 0] > after]
        if len(e) < 5:
            continue
        tt = t[:, 0]
        ok = (e[:, 0] >= tt[0]) & (e[:, 0] <= tt[-1])
        e = e[ok]
        gx, gy = np.interp(e[:, 0], tt, t[:, 1]), np.interp(e[:, 0], tt, t[:, 2])
        gyaw = np.interp(e[:, 0], tt, np.unwrap(t[:, 3]))
        err = np.hypot(e[:, 1] - gx, e[:, 2] - gy)
        yaw_err = np.abs(wrap(e[:, 3] - gyaw))
        # RPE over DELTA s
        rpe = []
        for i in range(len(e)):
            j = np.searchsorted(e[:, 0], e[i, 0] + DELTA)
            if j >= len(e) or abs(e[j, 0] - e[i, 0] - DELTA) > 1.0:
                continue
            dex, dey = e[j, 1] - e[i, 1], e[j, 2] - e[i, 2]
            dgx, dgy = gx[j] - gx[i], gy[j] - gy[i]
            rpe.append(math.hypot(dex - dgx, dey - dgy))
        out[r] = {'samples': int(len(e)), 'ate_rmse_m': round(float(np.sqrt((err ** 2).mean())), 3),
                  'ate_median_m': round(float(np.median(err)), 3), 'ate_max_m': round(float(err.max()), 3),
                  'rpe_10s_rmse_m': round(float(np.sqrt(np.mean(np.square(rpe)))), 3) if rpe else None,
                  'yaw_err_rmse_deg': round(float(np.degrees(np.sqrt((yaw_err ** 2).mean()))), 2),
                  'over_margin': round(float((err > margin).mean()), 3), 'over_0p5': round(float((err > 0.5).mean()), 3)}
    if out:
        v = list(out.values())
        out['_mean'] = {k: round(float(np.mean([x[k] for x in v if x[k] is not None])), 3)
                        for k in ('ate_rmse_m', 'rpe_10s_rmse_m', 'yaw_err_rmse_deg', 'over_margin', 'over_0p5')}
        out['_mean']['ate_max_m'] = round(max(x['ate_max_m'] for x in v), 3)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--after', type=float, default=35.0)
    ap.add_argument('--margin', type=float, default=0.13)
    a = ap.parse_args()
    for run in a.runs:
        res = analyse(run, a.after, a.margin)
        json.dump(res, open(os.path.join(run, 'pose_error.json'), 'w'), indent=1)
        m = res.get('_mean', {})
        print(f'{run}: mean ATE {m.get("ate_rmse_m")} m  RPE10 {m.get("rpe_10s_rmse_m")} m  yaw {m.get("yaw_err_rmse_deg")} deg  '
              f'>margin {m.get("over_margin")}  >0.5 {m.get("over_0p5")}  max {m.get("ate_max_m")}')


if __name__ == '__main__':
    main()
