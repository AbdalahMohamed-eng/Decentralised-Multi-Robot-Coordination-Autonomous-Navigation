#!/usr/bin/env python3
"""Driver of the assemble-from-scattered experiment: layouts (seeds) x formations, one fresh regress.sh
session per
(layout, formation), strictly one after another, formation order randomised per layout and recorded.

  assembly_run.py --run-dir DIR --planned planned_recomputed.json --seeds 2 [--gui] [--master-seed pilot-1]

Resumable and idempotent: state.jsonl is append-only; a finished (seed, formation) is never run again; a
session folder
without a 'session_done' record (driver killed mid-run) is logged as 'orphan' and counts as a LOST attempt;
at most two
attempts per (seed, formation) (a lost session is re-run ONCE, both records kept); one driver per run
folder (flock).
INFEASIBLE rows (the offline planner refuses) get NO Gazebo session; the planner's reason is recorded.
The driver refuses to start on a dirty worktree and stops if the commit changes between sessions: do not
commit to the
worktree during a run. Needs OVERLAY (the worktree's install/setup.bash) in the environment."""

import argparse
import fcntl
import json
import math
import os
import subprocess
import sys
import time
from datetime import datetime

from langrobot_formation import assembly_experiment as ae

HERE = os.path.dirname(os.path.abspath(__file__))
FORMATIONS = ['column', 'row', 'wedge', 'v', 'diamond', 'circle', 'cross', 'double_column', 'two_teams']
GUI_CONFIG = os.path.normpath(os.path.join(HERE, '..', '..', 'config', 'gazebo_gui_assembly.config'))
RVIZ = os.path.normpath(os.path.join(HERE, '..', '..', 'rviz', 'assembly_experiment.rviz'))
MAX_ATTEMPTS = 2


def git(*a):
    return subprocess.run(['git', '-C', HERE, *a], capture_output=True, text=True).stdout.strip()


def tree_state():
    return git('rev-parse', 'HEAD'), bool(git('status', '--porcelain'))


def log(run, rec):
    rec = dict(rec, at=datetime.now().astimezone().isoformat())
    with open(os.path.join(run, 'state.jsonl'), 'a') as fh:
        fh.write(json.dumps(rec, default=str) + '\n')
    print(json.dumps(rec, default=str), flush=True)


def read_state(run):
    """-> {(seed, formation, attempt): lost?}, plus infeasible and run-complete markers."""
    done, infeasible = {}, set()
    p = os.path.join(run, 'state.jsonl')
    if os.path.exists(p):
        for ln in open(p):
            r = json.loads(ln)
            if r['event'] in ('session_done', 'orphan'):
                done[(r['seed'], r['formation'], r['attempt'])] = r['lost']
            elif r['event'] == 'infeasible':
                infeasible.add((r['seed'], r['formation']))
    return done, infeasible


def session_dir(run, f, attempt, seed):
    return os.path.join(run, 'sessions', f'{f}_a{attempt}_uf_assemble_warehouse_{f}_{seed}_s{seed}')


def seed_rviz(run, seed, planned):
    """RViz config centred like the Gazebo camera: ae.view_centre of the layout (world frame) expressed in the
    leader's map frame (Mission.to_map: the map frame is the leader's spawn frame)."""
    poses = json.load(open(planned))['layouts'][str(seed)]['poses']
    cx, cy = ae.view_centre([(p[0], p[1]) for p in poses.values()])
    sx, sy, syaw = poses['leader']
    dx, dy = cx - sx, cy - sy
    mx = math.cos(-syaw) * dx - math.sin(-syaw) * dy
    my = math.sin(-syaw) * dx + math.cos(-syaw) * dy
    txt = open(RVIZ).read()
    txt = txt.replace('Target Frame: leader/base_footprint', 'Target Frame: map', 1)
    txt = txt.replace('      X: 0.0\n      Y: 0.0\n', f'      X: {mx:.3f}\n      Y: {my:.3f}\n', 1)
    out = os.path.join(run, f'rviz_s{seed}.rviz')
    with open(out, 'w') as fh:
        fh.write(txt)
    return out


def session(run, seed, f, order, attempt, gui, planned):
    sd = session_dir(run, f, attempt, seed)
    env = dict(
        os.environ,
        LOG_ROOT=os.path.join(run, 'sessions'),
        ASSEMBLY_PLANNED=planned,
        ASSEMBLY_ORDER=','.join(order),
        ASSEMBLY_ATTEMPT=str(attempt),
        GUI='1' if gui else '0',
    )
    if gui:
        env['RVIZ_CONFIG'] = seed_rviz(run, seed, planned)
        env['GUI_CONFIG'] = GUI_CONFIG
        env['RVIZ_SOFTWARE_GL'] = os.environ.get('RVIZ_SOFTWARE_GL', 'false')
    t0 = time.time()
    p = subprocess.run(
        ['./regress.sh', f'{f}_a{attempt}', f'uf_assemble:{f}:{seed}@warehouse#{seed}'],
        cwd=HERE,
        env=env,
        capture_output=True,
        text=True,
    )
    rp = os.path.join(sd, 'result.json')
    r = json.load(open(rp)) if os.path.exists(rp) else None
    return {
        'event': 'session_done',
        'seed': seed,
        'formation': f,
        'attempt': attempt,
        'session_dir': sd,
        'wall_clock_min': round((time.time() - t0) / 60, 2),
        'regress_stdout': p.stdout[-600:],
        'status': (r or {}).get('status', 'LOST'),
        'ready': (r or {}).get('ready'),
        'reason': (r or {}).get('reason', 'no result.json'),
        'lost': r is None or not r.get('ready'),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-dir', required=True)
    ap.add_argument('--planned', required=True)
    ap.add_argument('--seeds', type=int, nargs='+', required=True)
    ap.add_argument('--master-seed', default='formation-assembly')
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--fixed-order', action='store_true', help='run --formations in the given order (no shuffle)')
    ap.add_argument('--formations', nargs='+', default=FORMATIONS)
    a = ap.parse_args()
    if not os.environ.get('OVERLAY'):
        sys.exit('OVERLAY (worktree install/setup.bash) must be set: refusing to run from the live egg-link')
    run = os.path.abspath(a.run_dir)
    os.makedirs(os.path.join(run, 'sessions'), exist_ok=True)
    lock = open(os.path.join(run, '.driver.lock'), 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit('another driver is running on this run folder')
    head, dirty = tree_state()
    if dirty:
        sys.exit('the worktree is dirty: commit first, then start (nothing may change during a run)')
    plans = {(r['seed'], r['formation']): r for r in json.load(open(a.planned))['plans']}
    log(run, {'event': 'driver_start', 'commit': head, 'seeds': a.seeds, 'gui': a.gui})
    for seed in a.seeds:
        op = os.path.join(run, f'order_s{seed}.json')
        if os.path.exists(op):
            order = json.load(open(op))['order']
        else:
            order = list(a.formations) if a.fixed_order else ae.trial_order(seed, a.formations, a.master_seed)
            ae.write_new(op, {'seed': seed, 'master_seed': a.master_seed, 'order': order})
        for f in order:
            pl = plans[(seed, f)]
            done, infeasible = read_state(run)
            if not pl['assemblable']:
                if (seed, f) not in infeasible:
                    log(
                        run,
                        {
                            'event': 'infeasible',
                            'seed': seed,
                            'formation': f,
                            'label': ae.PLANNED,
                            'planner_level': pl['level'],
                            'planner_reason': pl['reason'],
                            'no_gazebo_session': True,
                        },
                    )
                continue
            for attempt in range(1, MAX_ATTEMPTS + 1):
                key = (seed, f, attempt)
                if key not in done and os.path.exists(session_dir(run, f, attempt, seed)):
                    log(
                        run,
                        {
                            'event': 'orphan',
                            'seed': seed,
                            'formation': f,
                            'attempt': attempt,
                            'lost': True,
                            'note': 'session folder without a session_done record (driver interrupted)',
                        },
                    )
                    done[key] = True
                if key in done:
                    if done[key]:
                        continue  # lost: the next attempt
                    break
                if tree_state() != (head, False):
                    sys.exit(
                        'the worktree changed during the run (commit or edit): '
                        'stopping before the next session'
                    )
                rec = session(run, seed, f, order, attempt, a.gui, a.planned)
                log(run, rec)
                if not rec['lost']:
                    break
            else:
                log(
                    run,
                    {
                        'event': 'gave_up',
                        'seed': seed,
                        'formation': f,
                        'reason': f'{MAX_ATTEMPTS} attempts lost',
                    },
                )
    log(run, {'event': 'run_complete', 'seeds': a.seeds})


if __name__ == '__main__':
    main()
