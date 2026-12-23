#!/usr/bin/env python3
"""PLANNED (recomputed, offline) values for the assemble-from-scattered experiment: the mission's own
feasibility
check + planner on the exact poses the simulator spawns for each seed. Run BEFORE any Gazebo session;
nothing is
executed.   assembly_plan_offline.py OUT.json [--seeds 1 2 3 4 5] [--workers 6]
Refuses to overwrite OUT.json."""

import argparse
import os
import sys
import time
from multiprocessing import Pool

import yaml
from ament_index_python.packages import get_package_share_directory as share

from langrobot_formation import assembly_experiment as ae

FORMATIONS = ['column', 'row', 'wedge', 'v', 'diamond', 'circle', 'cross', 'double_column', 'two_teams']
_P = {}


def _setup():
    if 'p' not in _P:
        b = share('langrobot_bringup')
        world = os.path.join(share('ackermann_simulation'), 'worlds/warehouse.sdf')
        cfg = yaml.safe_load(open(os.path.join(b, 'config/swarm_warehouse.yaml')))
        _P['p'] = (ae.OfflinePlanner(cfg, world, os.path.join(b, 'config/robots.yaml')), world)
    return _P['p']


def job(args):
    seed, formation = args
    planner, world = _setup()
    lay = planner.layout(seed, world)
    t0 = time.process_time()
    res = planner.plan(formation, lay)
    res['planning_cpu_s'] = round(time.process_time() - t0, 2)
    return seed, lay, res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2, 3, 4, 5])
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    if os.path.exists(a.out):
        sys.exit(f'{a.out} exists: results are never overwritten')
    with Pool(a.workers) as pool:
        out = pool.map(job, [(s, f) for s in a.seeds for f in FORMATIONS], chunksize=1)
    layouts = {str(s): lay for s, lay, _ in out}
    doc = {'label': ae.PLANNED, 'layouts': layouts, 'plans': [r for _, _, r in out]}
    ae.write_new(a.out, doc)
    for _, _lay, r in out:
        print(r['seed'], f"{r['formation']:14s}", r['level'], r.get('planned_makespan_s'), r['reason'][:70])


if __name__ == '__main__':
    main()
