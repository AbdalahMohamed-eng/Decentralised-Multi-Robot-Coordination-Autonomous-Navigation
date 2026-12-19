"""Offline spread of the planned assembly time under positioning noise. PLANNED, nothing is executed.

For every formation x layout the mission's planner (assembly_experiment.OfflinePlanner) is run on the exact
spawn poses and on ``--draws`` noisy copies of them. The same noise draw is used for every formation of a
layout, so formations are compared on equal inputs. ROS-free apart from locating the simulation world.

  python3 -m langrobot_formation.experiment.assembly_plan_spread --tag after --out-dir results/formation
"""
import argparse
import csv
import hashlib
import json
import math
import os
import random
import statistics
import subprocess
import sys
import time
from multiprocessing import Pool

from langrobot_formation.assembly_params import AssemblyRequest
from langrobot_formation.planning.robust_input import average_pose

LABEL = 'PLANNED (offline, noisy poses, not executed)'
FORMATIONS = ('column', 'two_teams', 'diamond', 'cross', 'double_column', 'v', 'wedge', 'circle', 'row')
LAYOUTS = (1, 2, 3, 4, 5)
OLD_CIRCLE = 'circle_r1.2'            # catalogue default radius, used before the CLI defined spacing on a circle
SIGMA_XY, SIGMA_YAW = 0.02, 0.01      # sim_positioning noise_xy [m] / noise_yaw [rad] defaults
_STATE = {}


def noisy_poses(poses, base_seed, layout, draw, samples=1, sigma_xy=SIGMA_XY, sigma_yaw=SIGMA_YAW):
    """``samples`` independent noisy readings per robot, averaged exactly as the mission averages them;
    reproducible from (base_seed, layout, draw)."""
    rng = random.Random(f'{base_seed}|{layout}|{draw}')
    out = {}
    for name in sorted(poses):
        x, y, yaw = poses[name]
        out[name] = average_pose([(x + rng.gauss(0, sigma_xy), y + rng.gauss(0, sigma_xy),
                                   yaw + rng.gauss(0, sigma_yaw)) for _ in range(samples)])
    return out


def quantile(values, q):
    """Linear-interpolation quantile of a non-empty list."""
    v = sorted(values)
    k = (len(v) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def summarise_pair(formation, layout, exact, draws):
    """One output row. ``exact`` and ``draws`` are OfflinePlanner.plan results."""
    ok = [d['planned_makespan_s'] for d in draws if d['assemblable']]
    reasons = [d['reason'] for d in [exact, *draws] if not d['assemblable']]
    row = {'formation': formation, 'layout': layout, 'status': 'ASSEMBLABLE' if ok else 'INFEASIBLE',
           'reason': max(set(reasons), key=reasons.count) if reasons else '',
           'n_draws': len(draws), 'n_infeasible_draws': len(draws) - len(ok),
           'exact_s': exact['planned_makespan_s'] if exact['assemblable'] else None}
    stats = dict.fromkeys(('min_s', 'p25_s', 'median_s', 'p75_s', 'max_s', 'std_s', 'spread_s'))
    if ok:
        stats = {'min_s': min(ok), 'p25_s': quantile(ok, 0.25), 'median_s': quantile(ok, 0.5),
                 'p75_s': quantile(ok, 0.75), 'max_s': max(ok),
                 'std_s': statistics.stdev(ok) if len(ok) > 1 else 0.0, 'spread_s': max(ok) - min(ok)}
    return dict(row, **{k: None if v is None else round(v, 2) for k, v in stats.items()})


def _setup(world, bringup, planning_margin=0.0):
    from dataclasses import replace

    import yaml

    from langrobot_formation import assembly_experiment as ae
    with open(os.path.join(bringup, 'config/swarm_warehouse.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    planner = ae.OfflinePlanner(cfg, world, os.path.join(bringup, 'config/robots.yaml'))
    if planning_margin:
        planner.mp = replace(planner.mp, planning_margin=planning_margin)
    _STATE.update(planner=planner, layouts={s: planner.layout(s, world) for s in LAYOUTS})


def _job(args):
    formation, layout, draw, cand, base_seed, samples = args
    lay = _STATE['layouts'][layout]
    if draw >= 0:
        lay = dict(lay, poses=noisy_poses(lay['poses'], base_seed, layout, draw if not cand else f'{draw}/{cand}',
                                           samples))
    t0 = time.process_time()
    old = formation == OLD_CIRCLE
    params = {} if old else AssemblyRequest(formation).catalogue_params()
    res = dict(_STATE['planner'].plan('circle' if old else formation, lay, params), formation=formation)
    return dict(res, layout=layout, draw=draw, candidate=cand, cpu_s=round(time.process_time() - t0, 2))


def best_of(plans):
    """The plan the mission would keep: the shortest feasible one, else the first."""
    ok = [p for p in plans if p['assemblable']]
    return min(ok, key=lambda p: p['planned_makespan_s']) if ok else plans[0]


def main(argv=None):
    from ament_index_python.packages import get_package_share_directory as share
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--tag', required=True, help='name of this run, e.g. before / after')
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--draws', type=int, default=20)
    ap.add_argument('--samples', type=int, default=1, help='pose readings averaged before planning')
    ap.add_argument('--candidates', type=int, default=1,
                    help='independent plans per draw; the shortest is kept (rows), the first alone is in rows_first')
    ap.add_argument('--planning-margin', type=float, default=0.0,
                    help='extra distance [m] for the start-delay search only (safety checks unchanged)')
    ap.add_argument('--base-seed', type=int, default=20261219)
    ap.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 3) - 2))
    ap.add_argument('--formations', nargs='+', default=[*FORMATIONS, OLD_CIRCLE])
    ap.add_argument('--layouts', type=int, nargs='+', default=list(LAYOUTS))
    ap.add_argument('--commit', default='', help='commit of the planner code (default: git HEAD)')
    a = ap.parse_args(argv)
    stem = os.path.join(a.out_dir, f'offline_spread_{a.tag}')
    if os.path.exists(stem + '.json'):
        sys.exit(f'{stem}.json exists: results are never overwritten')
    os.makedirs(a.out_dir, exist_ok=True)
    import langrobot_formation.multi_robot_assembly as mra
    world = os.path.join(share('ackermann_simulation'), 'worlds/warehouse.sdf')
    commit = a.commit or subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True,
                                        cwd=os.path.dirname(os.path.realpath(mra.__file__))).stdout.strip()
    dirty = subprocess.run(['git', 'status', '--porcelain', '--untracked-files=no'], capture_output=True, text=True,
                           cwd=os.path.dirname(os.path.realpath(mra.__file__))).stdout.split('\n')
    with open(mra.__file__, 'rb') as fh:
        planner_sha = hashlib.sha256(fh.read()).hexdigest()
    jobs = [(f, s, d, c, a.base_seed, a.samples) for d in range(-1, a.draws) for s in a.layouts for f in a.formations
            for c in range(a.candidates if d >= 0 else 1)]
    results, t0 = [], time.time()
    init = (world, share('langrobot_bringup'), a.planning_margin)
    with Pool(a.workers, _setup, init) as pool, open(stem + '.partial.jsonl', 'x') as fh:
        for r in pool.imap_unordered(_job, jobs):
            results.append(r)
            fh.write(json.dumps(r) + '\n')
            fh.flush()
    by = {(r['formation'], r['layout'], r['draw'], r['candidate']): r for r in results}

    def table(k):
        return [summarise_pair(f, s, by[f, s, -1, 0], [best_of([by[f, s, d, c] for c in range(k)])
                                                       for d in range(a.draws)])
                for s in a.layouts for f in a.formations]
    rows = table(a.candidates)
    doc = {'label': LABEL, 'tag': a.tag, 'base_seed': a.base_seed, 'draws': a.draws, 'samples': a.samples,
           'candidates': a.candidates,
           'planning_margin_m': a.planning_margin,
           'sigma_xy_m': SIGMA_XY, 'sigma_yaw_rad': SIGMA_YAW, 'planner_commit': commit,
           'git_dirty_files': [ln for ln in dirty if ln.strip()],
           'multi_robot_assembly_sha256': planner_sha, 'wall_s': round(time.time() - t0, 1), 'rows': rows,
           'rows_first': table(1),
           'plans': sorted(results, key=lambda r: (r['layout'], r['formation'], r['draw'], r['candidate']))}
    with open(stem + '.json', 'x') as fh:
        json.dump(doc, fh, indent=1)
    with open(stem + '.csv', 'x', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    os.remove(stem + '.partial.jsonl')
    print(f'{len(results)} plans in {doc["wall_s"]} s -> {stem}.json / .csv')


if __name__ == '__main__':
    main()
