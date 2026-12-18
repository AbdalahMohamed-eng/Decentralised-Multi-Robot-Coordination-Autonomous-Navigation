"""Offline 1/2/7-robot exploration comparison on a grid world.

This is a *kinematic abstraction*: point robots (no Ackermann turning radius, no Nav2, no SLAM
drift, no wheel slip, no communication delay), perfect shared map each step. It exists to
(a) exercise the exploration/fusion/metrics code and (b) give an expectation of how the three
team sizes should compare. Its numbers are NOT Gazebo results and must never be reported as such.
"""
import json
import sys

import numpy as np

from . import grid_core as g

RES = 0.1          # m / cell
SPEED = 0.4        # m/s, same as the MPPI vx_max in the existing Nav2 config
DT = 1.0           # s per step (also the scan period)
ROBOT_RADIUS = 0.2  # m, inflation used for traversability
START_XY = [(2.0 + 0.8 * i, 2.0) for i in range(7)]  # same slots whatever the team size


def make_world(width_m=30.0, height_m=15.0):
    """Deterministic warehouse-like world: outer wall, two partition walls with doors, shelves."""
    h, w = int(height_m / RES), int(width_m / RES)
    t = np.zeros((h, w), dtype=np.int8)
    t[0, :] = t[-1, :] = t[:, 0] = t[:, -1] = g.OCC

    def rect(x0, y0, x1, y1):
        t[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = g.OCC

    # partition walls with 1.5 m doors
    rect(10.0, 0, 10.2, 5.0); rect(10.0, 6.5, 10.2, 15.0)
    rect(20.0, 0, 20.2, 8.0); rect(20.0, 9.5, 20.2, 15.0)
    # shelving blocks
    for x0 in (13.0, 16.0):
        rect(x0, 3.0, x0 + 1.0, 7.0); rect(x0, 9.0, x0 + 1.0, 13.0)
    rect(23.0, 2.0, 27.0, 3.0); rect(23.0, 6.0, 27.0, 7.0); rect(23.0, 10.0, 27.0, 11.0)
    rect(3.0, 8.0, 7.0, 9.0); rect(3.0, 11.0, 7.0, 12.0)
    return t


def run(n_robots, coordinate=True, target=0.95, t_max=1500.0, truth=None):
    truth = make_world() if truth is None else truth
    start_rc = (int(START_XY[0][1] / RES), int(START_XY[0][0] / RES))
    reach = g.reachable_free(truth, start_rc)
    pos = [np.array(START_XY[i], dtype=float) for i in range(n_robots)]
    paths = [[] for _ in range(n_robots)]
    shared = g.new_map(truth.shape)
    dist_travelled = np.zeros(n_robots)
    marks = {0.5: None, 0.8: None, target: None}
    t, rad = 0.0, int(round(ROBOT_RADIUS / RES))
    series = []
    while t < t_max:
        for i in range(n_robots):  # sense, then fuse into the shared map
            free, occ = g.raycast_scan(truth, RES, pos[i])
            g.integrate_scan(shared, free, occ)
        cov = g.coverage(shared, reach)
        series.append((t, cov))
        for k in marks:
            if marks[k] is None and cov >= k:
                marks[k] = t
        if cov >= target:
            break
        passable = ~g.inflate(shared == g.OCC, rad) & (shared == g.FREE)
        need = [i for i in range(n_robots) if not paths[i]]
        if need:
            clusters = g.frontier_clusters(shared)
            fields, parents = {}, {}
            for i in range(n_robots):
                rc = (int(pos[i][1] / RES), int(pos[i][0] / RES))
                # like Nav2's "clear costmap around robot": known-free cells near the robot stay
                # traversable even if a wall discovered later inflated over them
                pi = passable.copy()
                r0, c0 = max(rc[0] - 2 * rad, 0), max(rc[1] - 2 * rad, 0)
                win = (slice(r0, rc[0] + 2 * rad + 1), slice(c0, rc[1] + 2 * rad + 1))
                pi[win] |= shared[win] == g.FREE
                fields[i], parents[i] = g.bfs_field(pi, rc)
            goals = g.choose_frontiers(list(range(n_robots)), clusters, fields, RES, coordinate)
            for i in need:
                if goals[i] is not None:
                    rc = (int(pos[i][1] / RES), int(pos[i][0] / RES))
                    paths[i] = g.path_to(parents[i], rc, goals[i])[1:]
        if all(not p for p in paths):
            break  # nothing left to explore that is reachable
        for i in range(n_robots):  # move along path for DT seconds
            budget = SPEED * DT
            while budget > 0 and paths[i]:
                nxt = (np.array([paths[i][0][1], paths[i][0][0]]) + 0.5) * RES
                d = float(np.linalg.norm(nxt - pos[i]))
                if d <= budget:
                    pos[i], budget = nxt, budget - d
                    dist_travelled[i] += d
                    paths[i].pop(0)
                else:
                    pos[i] = pos[i] + (nxt - pos[i]) * (budget / d)
                    dist_travelled[i] += budget
                    budget = 0
        t += DT
    return {'robots': n_robots, 'coordinated': coordinate, 'final_coverage': round(series[-1][1], 4),
            'time_to_50pct_s': marks[0.5], 'time_to_80pct_s': marks[0.8],
            f'time_to_{int(target * 100)}pct_s': marks[target],
            'total_distance_m': round(float(dist_travelled.sum()), 1),
            'per_robot_distance_m': [round(float(d), 1) for d in dist_travelled],
            'finished_s': t}


def main():
    rows = [run(1), run(2), run(7), run(7, coordinate=False)]
    json.dump(rows, sys.stdout, indent=1)
    print()


if __name__ == '__main__':
    main()
