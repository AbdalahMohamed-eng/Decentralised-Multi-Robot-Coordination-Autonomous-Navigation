#!/usr/bin/env python3
"""What do deadreckon.py and wallheading.py bring? Replays recorded camera runs offline: the true way (truth.csv) and the heading error of the estimate
(estimate.csv) come from Gazebo, the camera scans are calculated in the world file. The wheels are taken as exact. Label of the result: PLANNED (offline).

    heading_replay.py --world depot <run folder> [<run folder> ...]"""
import argparse
import collections
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), HERE]
import deadreckon  # noqa: E402
import fastsim  # noqa: E402
import wallheading  # noqa: E402

STEP_S, SCAN_S = 0.1, 0.4
LATE_S = 0.05                 # [s] the recorded heading is this much older than its time stamp (fitted)
RAYS, NOISE_M = 160, 0.01     # noise of a depth camera at 1 m; it grows with the square of the distance (0.01 + 0.0025 d^2)


def read(path):
    out = collections.defaultdict(list)
    with open(path) as fh:
        for r in csv.DictReader(fh):
            out[r['robot']].append([float(r[k]) for k in ('t', 'x', 'y', 'yaw')])
    return {k: np.array(v) for k, v in out.items()}


def cast(world, pose, prof, rng) -> np.ndarray:
    """Points a depth camera at pose sees, in the robot's frame, in the order of the rays."""
    ox, oy, oa = prof['pose_in_base']
    sx = pose[0] + ox * math.cos(pose[2]) - oy * math.sin(pose[2])
    sy = pose[1] + ox * math.sin(pose[2]) + oy * math.cos(pose[2])
    a = np.linspace(-prof['fov'] / 2, prof['fov'] / 2, RAYS) + oa
    d, live = np.full(RAYS, 0.05), np.ones(RAYS, bool)
    h, w = world.occ.shape
    for _ in range(80):
        r, c = world.cells(sx + d * np.cos(pose[2] + a), sy + d * np.sin(pose[2] + a))
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        gap = np.where(ok, world.dist[np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)], 0.0)
        live &= (gap > 0.03) & (d < prof['range'][1])
        if not live.any():
            break
        d = np.where(live, d + np.maximum(gap * 0.9, 0.02), d)
    hit = (d < prof['range'][1]) & (d > prof['range'][0])
    d = d + rng.normal(0, 1, RAYS) * (NOISE_M + 0.0025 * d * d)
    return np.column_stack([ox + d * np.cos(a), oy + d * np.sin(a)])[hit]


class Drive:
    """One robot: exact wheel way + the recorded heading drift, corrected by the walls or not."""

    def __init__(self, truth, est):
        self.t = np.arange(est[0, 0], truth[-1, 0] - 1.0, STEP_S)
        self.x, self.y, self.h = (np.interp(self.t, truth[:, 0], v) for v in (truth[:, 1], truth[:, 2], np.unwrap(truth[:, 3])))
        he = np.interp(self.t + LATE_S, est[:, 0], np.unwrap(est[:, 3]))
        ax, ay = (v - deadreckon.REAR_AXLE_M * f(self.h) for v, f in ((self.x, np.cos), (self.y, np.sin)))
        mid = (self.h[1:] + self.h[:-1]) / 2
        self.ds, self.turn = np.diff(ax) * np.cos(mid) + np.diff(ay) * np.sin(mid), np.diff(he)
        self.px, self.py, self.yaw, self.walls, self.err = ax[0], ay[0], he[0], wallheading.WallHeading(), []

    def step(self, k, look):
        if k >= len(self.ds):
            return
        self.px += self.ds[k] * math.cos(self.yaw + self.turn[k] / 2)
        self.py += self.ds[k] * math.sin(self.yaw + self.turn[k] / 2)
        self.yaw += self.turn[k]
        self.walls.moved(self.ds[k], self.turn[k])
        n = k + 1
        if look:
            self.yaw += self.walls.look(self.yaw, look((self.x[n], self.y[n], self.h[n])))
        self.err.append((math.hypot(self.px + deadreckon.REAR_AXLE_M * math.cos(self.yaw) - self.x[n],
                                    self.py + deadreckon.REAR_AXLE_M * math.sin(self.yaw) - self.y[n]),
                         abs(math.degrees(math.remainder(self.yaw - self.h[n], 2 * math.pi)))))


def play(world, prof, rng, truth, est, walls, share):
    team = {k: Drive(truth[k], est[k]) for k in sorted(est)}
    every = int(round(SCAN_S / STEP_S))
    for k in range(max(len(d.ds) for d in team.values())):
        look = walls and (k + 1) % every == 0
        for d in team.values():
            d.step(k, look and (lambda pose: cast(world, pose, prof, rng)))
        if look and share:
            for a in team.values():
                for b in team.values():
                    if a is not b and b.walls.own is not None:
                        a.walls.tell(*b.walls.own, str(id(b)))
    return team


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+')
    p.add_argument('--world', default='depot')
    a = p.parse_args()
    import yaml
    with open(os.path.join(HERE, '..', 'config', 'sensors.yaml')) as fh:
        prof = yaml.safe_load(fh)['rgbd']
    world, rng = fastsim.make_world(a.world), np.random.default_rng(0)
    print('PLANNED (offline replay). Error mean / largest / at the end')
    for run in a.runs:
        est, truth = read(os.path.join(run, 'estimate.csv')), read(os.path.join(run, 'truth.csv'))
        teams = [play(world, prof, rng, truth, est, *w) for w in ((False, False), (True, False), (True, True))]
        for k in sorted(est):
            old = np.hypot(np.interp(truth[k][:, 0], est[k][:, 0], est[k][:, 1]) - truth[k][:, 1],
                           np.interp(truth[k][:, 0], est[k][:, 0], est[k][:, 2]) - truth[k][:, 2])
            print(f'{os.path.basename(run)} {k}: recorded {old.mean():.2f} / {old.max():.2f} / {old[-1]:.2f} m')
            for name, team in zip(('wheels + gyro', '... and walls', '... and shared'), teams, strict=True):
                e, w = np.array(team[k].err), team[k].walls
                print(f'    {name:15s}' + ', '.join(f'{e[:, i].mean():.2f} / {e[:, i].max():.2f} / {e[-1, i]:.2f} {u}' for i, u in ((0, 'm'), (1, 'deg')))
                      + f'  ({w.used} walls used, {w.refused} refused, {w.relearned} times learned again)', flush=True)


if __name__ == '__main__':
    main()
