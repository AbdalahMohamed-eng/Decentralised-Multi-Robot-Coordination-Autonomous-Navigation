#!/usr/bin/env python3
"""Does the leader choose the best direction? Plays the same mission without Gazebo (eval/fastsim.py): divided vertically and horizontally, each
--repeats times with another small map offset per robot, and once with the leader deciding (div_direction auto). The best direction is the one with
the shorter average time.

    direction_check.py --world depot                                   one hall
    direction_check.py --suite [--jobs 4] [--repeats 4]                the three worlds and halls the estimate was not tuned on
    options of one hall: --layout <start layout>  -n <robots>  --limit <s>  --formation <name:distance> --at <x> <y> <yaw>  --out <folder>

The same mission takes 10 to 100 s more or less by chance, so one run per direction decides little. A difference is called clear when it is larger
than CLEAR times the uncertainty of the two averages; with one run per direction nothing is clear.

Prints one line per hall and a summary, and writes results.json and results.md to --out. Exit code 0: every mission ended by itself without a
contact and the leader lost at most MAX_LOSS of the best time on average; 1 otherwise. Result label: PLANNED (offline)."""
import argparse
import json
import math
import os
import statistics
import subprocess
import sys
import threading
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
WAYS = ('vertical', 'horizontal', 'auto')
MAX_LOSS = 0.10               # mean extra time against the best direction, as a share of the best time
CLEAR = 2.0                   # a difference of two averages counts when it is this many times its standard error
POSE_ERROR_M = 0.03           # [m] largest map offset per robot in the repeats: the localisation error seen in Gazebo (median 1 to 3 cm)
SUITE = [('warehouse', ['--world', 'depot', '--layout', 'assembled_column_08', '--limit', '700']),
         ('warehouse, wedge start', ['--world', 'depot', '--formation', 'wedge:0.9', '--at', '-1', '1', '0', '--limit', '700']),
         ('warehouse, 4 robots', ['--world', 'depot', '--formation', 'column:1.0', '--at', '0', '0', '0', '-n', '4', '--limit', '900']),
         ('factory', ['--world', 'factory_real', '--layout', 'row_default', '--limit', '1200']),
         ('factory, 4 robots', ['--world', 'factory_real', '--layout', 'row_default', '-n', '4', '--limit', '1800']),
         ('plant', ['--world', 'factory_plant', '--layout', 'row_default', '--limit', '2400'])]
for _s in (21, 22, 23):       # seeds that were not used to choose the numbers in langrobot_mapscale/direction.py
    for _n, _w, _h in (('long', 30, 15), ('square', 21, 21), ('wide', 16, 30)):
        SUITE.append((f'{_n} hall {_s}', ['--world', f'hall:{_w}x{_h}:clutter={8 + _s % 5}:seed={_s}', '--formation', 'column', '--at', '5.6',
                                         str(round(_h / 2, 1)), '0', '--limit', '700']))


def mission(args: list, way: str, out: str) -> dict:
    """One mission; its result, and the leader's decision if it made one."""
    p = subprocess.run([sys.executable, os.path.join(HERE, 'fastsim.py'), *args, '--param', f'div_direction={way}', '--out', out,
                        '--png', out + '.png'], capture_output=True, text=True, check=False)
    try:
        r = json.loads(p.stdout.strip().splitlines()[-1])
    except (IndexError, ValueError):
        return {'result': 'CRASHED', 'time_s': math.inf, 'coverage_pct': 0.0, 'contacts': 0, 'error': (p.stderr or p.stdout)[-400:]}
    keep = {k: r[k] for k in ('result', 'time_s', 'coverage_pct', 'contacts')}
    div = os.path.join(out, 'division.json')
    if os.path.exists(div):
        with open(div) as fh:
            made = [e for e in json.load(fh)['events'] if e.get('event') == 'divide' and e.get('decision')]
        keep['decision'] = made[-1]['decision'] if made else None
    return keep


def compare(name: str, res: dict) -> dict:
    """One row from the missions {'vertical': [...], 'horizontal': [...], 'auto': [...]}: average times, the best direction, whether the difference
    is larger than chance, and what the leader's choice cost."""
    ok = {w: all(r['result'] == 'COMPLETED' and r['contacts'] == 0 for r in rs) for w, rs in res.items()}
    t = {w: [float(r['time_s']) for r in res[w]] for w in WAYS[:2]}
    mean = {w: statistics.fmean(t[w]) if ok[w] else math.inf for w in t}
    sd = {w: statistics.stdev(t[w]) if ok[w] and len(t[w]) > 1 else None for w in t}
    best = min(mean, key=mean.get)
    decision = res['auto'][0].get('decision') or {}
    chosen = decision.get('chosen')
    loss = mean[chosen] / mean[best] - 1.0 if math.isfinite(mean.get(chosen, math.inf)) else math.inf
    if not all(math.isfinite(m) for m in mean.values()):
        clear = any(math.isfinite(m) for m in mean.values())        # one direction failed, the other did not
    elif None in sd.values():
        clear = False
    else:
        error = math.sqrt(sum(sd[w] ** 2 / len(t[w]) for w in t))
        clear = abs(mean['vertical'] - mean['horizontal']) > CLEAR * error
    return {'hall': name, 'time_s': mean, 'sd_s': sd, 'runs': {w: len(t[w]) for w in t}, 'best': best, 'clear': clear, 'chosen': chosen,
            'why': decision.get('why'), 'loss': loss, 'right': chosen == best, 'all_ended': all(ok.values()), 'missions': res}


def summary(rows: list) -> dict:
    fixed = {w: [r['time_s'][w] / r['time_s'][r['best']] - 1.0 if math.isfinite(r['time_s'][w]) else math.inf for r in rows] for w in WAYS[:2]}
    loss, clear, mean = [r['loss'] for r in rows], [r for r in rows if r['clear']], statistics.fmean
    return {'halls': len(rows), 'right': sum(r['right'] for r in rows), 'clear': len(clear), 'right_of_clear': sum(r['right'] for r in clear),
            'mean_loss': mean(loss), 'largest_loss': max(loss),
            'mean_loss_always_vertical': mean(fixed['vertical']), 'mean_loss_always_horizontal': mean(fixed['horizontal']),
            'all_ended': all(r['all_ended'] for r in rows), 'passed': all(r['all_ended'] for r in rows) and mean(loss) <= MAX_LOSS}


def pct(v):
    return f'{100 * v:.0f} %' if math.isfinite(v) else 'not finished'


def sec(v):
    return f'{v:.0f}' if math.isfinite(v) else 'not finished'


def cell(r, way) -> str:
    return sec(r['time_s'][way]) + (f" ± {r['sd_s'][way]:.0f}" if r['sd_s'][way] is not None else '')


def verdict(r) -> str:
    if r['right']:
        return 'right' if r['clear'] else 'right, but within chance'
    return f"{pct(r['loss'])} slower" + ('' if r['clear'] else ', within chance')


def report(rows, s) -> str:
    n = rows[0]['runs']['vertical']
    out = ['PLANNED (offline, no Gazebo).', '', f'Average ± standard deviation of {n} mission{"s" if n > 1 else ""} per direction, in seconds.', '',
           '| hall | vertical | horizontal | better | leader chose | result |', '|---|---|---|---|---|---|']
    for r in rows:
        better = r['best'] + ('' if r['clear'] else ' (not clear)')
        out.append(f"| {r['hall']} | {cell(r, 'vertical')} | {cell(r, 'horizontal')} | {better} | {r['chosen']} | {verdict(r)} |")
    text = (f"The leader chose the better direction in {s['right']} of {s['halls']} halls. The difference is larger than chance in {s['clear']} halls; "
            f"there it was right in {s['right_of_clear']}. Average time lost against the better direction: leader {pct(s['mean_loss'])}, "
            f"always vertical {pct(s['mean_loss_always_vertical'])}, always horizontal {pct(s['mean_loss_always_horizontal'])}.")
    out += ['', text]
    return '\n'.join(out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--suite', action='store_true')
    p.add_argument('--world', default='depot')
    p.add_argument('--layout', default='')
    p.add_argument('--formation', default='')
    p.add_argument('--at', nargs=3, default=[])
    p.add_argument('-n', type=int, default=7)
    p.add_argument('--limit', type=int, default=1200)
    p.add_argument('--jobs', type=int, default=3, help='missions at the same time')
    p.add_argument('--repeats', type=int, default=3, help='missions per direction')
    p.add_argument('--out', required=True, help='new folder for the results')
    a = p.parse_args()
    if a.repeats < 1 or a.jobs < 1:
        p.error('--repeats and --jobs must be at least 1')
    if a.suite:
        halls = SUITE
    else:
        args = ['--world', a.world, '-n', str(a.n), '--limit', str(a.limit)]
        args += ['--formation', a.formation] if a.formation else ['--layout', a.layout or 'assembled_column_08']
        halls = [(a.world, args + (['--at', *a.at] if a.at else []))]
    os.makedirs(a.out)                                             # never overwrite an earlier result
    jobs = [(i, w, k) for i in range(len(halls)) for w, n in (('auto', 1), ('vertical', a.repeats), ('horizontal', a.repeats)) for k in range(n)]
    done = {i: {w: [] for w in WAYS} for i in range(len(halls))}
    rows = [None] * len(halls)
    print(f'{len(jobs)} missions, {a.jobs} at a time; each takes 1 to 10 minutes', flush=True)

    def one(job):
        i, way, k = job
        args = [*halls[i][1], '--seed', str(k + 1), '--pose-error', str(POSE_ERROR_M)]
        res = mission(args, way, os.path.join(a.out, f'{i:02d}_{way}_{k + 1}'))
        with lock:
            done[i][way].append({'seed': k + 1, **res})
            if sum(map(len, done[i].values())) < 2 * a.repeats + 1:
                return
            r = rows[i] = compare(halls[i][0], done[i])
        print(f"{r['hall']}: vertical {cell(r, 'vertical')} s, horizontal {cell(r, 'horizontal')} s; the leader chose {r['chosen']} ({r['why']}): {verdict(r)}",
              flush=True)
    lock = threading.Lock()
    with ThreadPoolExecutor(a.jobs) as ex:
        list(ex.map(one, jobs))
    s = summary(rows)
    text = report(rows, s)
    with open(os.path.join(a.out, 'results.json'), 'w') as fh:
        json.dump({'label': 'PLANNED (offline)', 'summary': s, 'halls': rows}, fh, indent=1)
    with open(os.path.join(a.out, 'results.md'), 'w') as fh:
        fh.write(text + '\n')
    print('\n' + text)
    return 0 if s['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
