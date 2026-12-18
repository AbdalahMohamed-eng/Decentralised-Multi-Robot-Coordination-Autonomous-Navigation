#!/usr/bin/env python3
"""Driver of the assemble-from-scattered experiment: one layout (seed) x formations, one fresh regress.sh session per
(layout, formation), strictly one after another, order randomised and recorded, resumable, nothing overwritten.

  assembly_run.py --run-dir DIR --planned planned_recomputed.json --seed 2 [--gui] [--master-seed pilot-1]

INFEASIBLE (offline planner refuses) rows get NO Gazebo session; the planner's reason is recorded. A session that is
lost (no result, or the swarm never became ready - start-up race B-27) is re-run ONCE; both records are kept.
Needs OVERLAY (the worktree's install/setup.bash) in the environment."""
import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime

from langrobot_formation import assembly_experiment as ae

HERE = os.path.dirname(os.path.abspath(__file__))
FORMATIONS = ['column', 'row', 'wedge', 'v', 'diamond', 'circle', 'cross', 'double_column', 'two_teams']


def log(run, rec):
    rec = dict(rec, at=datetime.now().astimezone().isoformat())
    with open(os.path.join(run, 'state.jsonl'), 'a') as fh:
        fh.write(json.dumps(rec, default=str) + '\n')
    print(json.dumps(rec, default=str), flush=True)


def done(run):
    p = os.path.join(run, 'state.jsonl')
    out = {}
    if os.path.exists(p):
        for ln in open(p):
            r = json.loads(ln)
            if r.get('event') == 'session_done':
                out[(r['formation'], r['attempt'])] = r['lost']
            elif r.get('event') == 'infeasible':
                out[(r['formation'], 0)] = False
    return out


def session(run, seed, f, order, attempt, gui, planned):
    prefix = f'{f}_a{attempt}'
    sess = os.path.join(run, 'sessions')
    name = f'{prefix}_uf_assemble_warehouse_{f}_{seed}_s{seed}'
    if os.path.exists(os.path.join(sess, name)):
        raise SystemExit(f'{name} exists: runs are never overwritten')
    env = dict(os.environ, LOG_ROOT=sess, ASSEMBLY_PLANNED=planned, ASSEMBLY_ORDER=','.join(order),
               ASSEMBLY_ATTEMPT=str(attempt), GUI='1' if gui else '0')
    t0 = time.time()
    p = subprocess.run(['./regress.sh', prefix, f'uf_assemble:{f}:{seed}@warehouse#{seed}'], cwd=HERE, env=env,
                       capture_output=True, text=True)
    wall = round(time.time() - t0, 1)
    rp = os.path.join(sess, name, 'result.json')
    r = json.load(open(rp)) if os.path.exists(rp) else None
    return {'event': 'session_done', 'formation': f, 'attempt': attempt, 'session_dir': os.path.join(sess, name),
            'wall_clock_min': round(wall / 60, 2), 'regress_stdout': p.stdout[-600:],
            'status': (r or {}).get('status', 'LOST'), 'ready': (r or {}).get('ready'),
            'reason': (r or {}).get('reason', 'no result.json'), 'lost': r is None or not r.get('ready')}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-dir', required=True)
    ap.add_argument('--planned', required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--master-seed', default='formation-assembly')
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--formations', nargs='+', default=FORMATIONS)
    a = ap.parse_args()
    if not os.environ.get('OVERLAY'):
        sys.exit('OVERLAY (worktree install/setup.bash) must be set: refusing to run from the live egg-link')
    run = os.path.abspath(a.run_dir)
    os.makedirs(os.path.join(run, 'sessions'), exist_ok=True)
    plans = {(r['seed'], r['formation']): r for r in json.load(open(a.planned))['plans']}
    op = os.path.join(run, 'order.json')
    if os.path.exists(op):
        order = json.load(open(op))['order']
    else:
        order = ae.trial_order(a.seed, a.formations, a.master_seed)
        ae.write_new(op, {'seed': a.seed, 'master_seed': a.master_seed, 'order': order})
    finished = done(run)
    for f in order:
        pl = plans[(a.seed, f)]
        if not pl['assemblable']:
            if (f, 0) not in finished:
                log(run, {'event': 'infeasible', 'formation': f, 'seed': a.seed, 'label': ae.PLANNED,
                          'planner_level': pl['level'], 'planner_reason': pl['reason'],
                          'no_gazebo_session': True})
            continue
        for attempt in (1, 2):
            if (f, attempt) in finished:
                if finished[(f, attempt)]:
                    continue                      # lost: the second attempt follows
                break
            rec = session(run, a.seed, f, order, attempt, a.gui, a.planned)
            log(run, rec)
            if not rec['lost']:
                break
        # attempt 2 only runs when attempt 1 was lost (loop breaks otherwise)
    log(run, {'event': 'run_complete', 'order': order})


if __name__ == '__main__':
    main()
