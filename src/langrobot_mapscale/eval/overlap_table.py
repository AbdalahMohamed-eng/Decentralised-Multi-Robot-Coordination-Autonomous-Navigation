#!/usr/bin/env python3
"""Overlap-reduction sweep table, straight from the run folders (nothing typed by hand).

    overlap_table.py <root>      root = validation_logs/<tag>/overlap   ->  markdown on stdout, table.json in root

Reads <root>/<config>/n<N>_t<K>/{manifest.json, metrics.json, allocator.json}. Only runs with a metrics.json and a
stop condition count; the others are listed as not scored. mean +/- sd (sample sd, n-1) and the number of runs; no
significance is claimed. Note: the team's unique coverage share equals 1 - overlap_ratio by construction (score.py),
so the table shows the SMALLEST per-robot unique share instead (how unevenly the work was divided).

A configuration is flagged WORSE against c1 (same team size) when its mean coverage_pct is lower, when any of its
runs has a collision, or when its mean near-collision count is higher. A flag is a prompt to look, not a test.
"""
import glob
import json
import math
import os
import re
import sys

NAMES = {'c1': 'baseline', 'c2': 'radius 6', 'c3': 'radius 6 + discount + w 0.25', 'c4': 'c3 + stale release'}


def stats(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None
    m = sum(xs) / len(xs)
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1)) if len(xs) > 1 else 0.0
    return {'mean': m, 'sd': sd, 'n': len(xs)}


def fmt(s, digits=1):
    return 'n/a' if s is None else f"{s['mean']:.{digits}f} ± {s['sd']:.{digits}f} ({s['n']})"


def level(m, key):
    v = m['time_to_coverage_sim_s']['since_team_start'][key]
    return v if isinstance(v, (int, float)) else None


def row(run_dir):
    m = json.load(open(os.path.join(run_dir, 'metrics.json')))
    if str(m.get('stop_condition', '')).startswith('NONE'):
        return None
    a = {}
    if os.path.exists(os.path.join(run_dir, 'allocator.json')):
        a = json.load(open(os.path.join(run_dir, 'allocator.json')))
    div = m['division']
    return {'overlap_ratio': div['overlap_ratio'],
            'dup_by_another': div['duplicated_exploration_team_by_another_robot'],
            'min_unique_share': min(div['unique_coverage_share'].values()),
            'coverage_pct': m['coverage_pct'],
            't50': level(m, '50_pct'), 't75': level(m, '75_pct'),
            't75_reached': level(m, '75_pct') is not None,
            'goal_attempts': m['goal_attempts'],
            'collisions': m['safety']['collisions'], 'near_collisions': m['safety']['near_collisions'],
            'stale_releases': a.get('released', {}).get('STALE', 0),
            'tick_p95_ms': a.get('working_tick_time', {}).get('p95_ms')}


def main():
    root = sys.argv[1]
    table, missing = {}, []
    for run_dir in sorted(glob.glob(os.path.join(root, 'c*', 'n*_t*'))):
        config, name = run_dir.split(os.sep)[-2:]
        n = int(re.match(r'n(\d+)_t\d+$', name).group(1))
        r = row(run_dir) if os.path.exists(os.path.join(run_dir, 'metrics.json')) else None
        if r is None:
            missing.append(f'{config}/{name}')
            continue
        table.setdefault((n, config), []).append(r)
    summary = {}
    cols = ['overlap_ratio', 'dup_by_another', 'min_unique_share', 'coverage_pct', 't50', 't75', 'goal_attempts',
            'near_collisions', 'collisions', 'stale_releases', 'tick_p95_ms']
    for (n, config), rows in sorted(table.items()):
        summary[f'n{n}/{config}'] = s = {c: stats([r[c] for r in rows]) for c in cols}
        s['t75_reached_runs'] = sum(r['t75_reached'] for r in rows)
        s['runs'] = len(rows)
    for n in sorted({n for n, _ in table}):
        base = summary.get(f'n{n}/c1')
        print(f'\n### {n} robots\n')
        print('| config | runs | overlap ratio | dup. by another | min unique share | coverage % | t50 % (s) | '
              't75 % (s), runs reaching | goal attempts | near-coll. | collisions | stale releases | '
              'tick p95 (ms) | flag |')
        print('|' + '---|' * 14)
        for config in sorted(c for m, c in table if m == n):
            s = summary[f'n{n}/{config}']
            flags = []
            if base and config != 'c1':
                if s['coverage_pct']['mean'] < base['coverage_pct']['mean']:
                    flags.append('coverage lower')
                if s['near_collisions']['mean'] > base['near_collisions']['mean']:
                    flags.append('more near-collisions')
            if s['collisions']['mean'] > 0:
                flags.append('COLLISION')
            s['flags'] = flags
            print(f"| {config} {NAMES.get(config, '')} | {s['runs']} | {fmt(s['overlap_ratio'], 3)} | "
                  f"{fmt(s['dup_by_another'], 3)} | {fmt(s['min_unique_share'], 3)} | {fmt(s['coverage_pct'])} | "
                  f"{fmt(s['t50'], 0)} | {fmt(s['t75'], 0)}, {s['t75_reached_runs']}/{s['runs']} | "
                  f"{fmt(s['goal_attempts'], 0)} | {fmt(s['near_collisions'])} | {fmt(s['collisions'])} | "
                  f"{fmt(s['stale_releases'])} | {fmt(s['tick_p95_ms'], 0)} | {', '.join(flags) or '-'} |")
    if missing:
        print(f"\nNot scored (no metrics.json or no stop condition): {', '.join(missing)}")
    with open(os.path.join(root, 'table.json'), 'w') as fh:
        json.dump({'summary': summary, 'not_scored': missing}, fh, indent=1)


if __name__ == '__main__':
    main()
