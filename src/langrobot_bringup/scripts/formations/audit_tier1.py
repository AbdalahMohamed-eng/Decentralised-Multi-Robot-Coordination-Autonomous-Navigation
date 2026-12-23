#!/usr/bin/env python3
"""Tier 1 audit (read-only): integrity of the benchmark output and the statistics for FORMATION_RESULTS.md.

    python3 audit_tier1.py <tier1 output dir> [--final]

Integrity: every key of the trial matrix present exactly once (no duplicates, nothing missing), every record labelled
PLANNED, infeasible / excluded trials represented explicitly, start configurations reproducible in two separate
processes, and (with --final) trials.jsonl / summary.json identical to what trials_partial.jsonl implies.
Writes audit.json and audit.md into the output directory.
"""
import collections
import json
import math
import os
import statistics
import subprocess
import sys

from langrobot_formation import formation_benchmark as fb


def key(r):
    return fb._trial_key(r)


def stats(vals):
    v = [x for x in vals if isinstance(x, (int, float)) and math.isfinite(x)]
    if not v:
        return None
    return {'n': len(v), 'mean': round(statistics.fmean(v), 3), 'sd': round(statistics.stdev(v), 3) if len(v) > 1 else 0.0,
            'min': round(min(v), 3), 'max': round(max(v), 3)}


def category(problem):
    p = (problem or '').lower()
    for k, words in (('does not fit the condition area', ('area at any anchor',)),
                     ('slot not connected / outside map', ('not connected', 'outside the map')),
                     ('slot on or near an obstacle', ('obstacle clearance', 'chassis only')),
                     ('approach lane blocked', ('approach lane',)),
                     ('no Ackermann path for a robot', ('no path for robot',)),
                     ('no conflict-free schedule', ('no conflict-free start delay',)),
                     ('complete-footprint verification failed', ('footprints', 't =')),
                     ('start poses not sampled', ('start poses',)),
                     ('geometry invalid', ('overlap', 'same position', 'outside ['))):
        if any(w in p for w in words):
            return k
    return 'other: ' + p[:60] if p else ''


def reproducibility(sample):
    code = ('import json,sys; from langrobot_formation import formation_benchmark as fb; '
            'ks=json.loads(sys.argv[1]); print(json.dumps([[k, sorted((r, [round(v, 6) for v in p]) for r, p in '
            'fb.starts_for(k[0], k[1], k[2]).items())] for k in ks]))')
    arg = json.dumps(sample)
    runs = [subprocess.run([sys.executable, '-c', code, arg], capture_output=True, text=True, check=True).stdout
            for _ in range(2)]
    return runs[0] == runs[1], len(sample)


def main():
    out = sys.argv[1]
    final = '--final' in sys.argv
    cfg = json.load(open(os.path.join(out, 'config.json')))
    rows = [json.loads(line) for line in open(os.path.join(out, 'trials_partial.jsonl')) if line.strip()]
    matrix = fb.trial_matrix(cfg['conditions'], cfg['formations'], cfg['trials_per_configuration'], cfg['scales'])
    expected = {key(t) for t in matrix}
    counts = collections.Counter(key(r) for r in rows)
    a = {'expected_trials': len(expected), 'records': len(rows), 'unique_keys': len(counts),
         'duplicate_keys': sum(1 for c in counts.values() if c > 1), 'missing_keys': len(expected - set(counts)),
         'unexpected_keys': len(set(counts) - expected),
         'not_labelled_planned': sum(1 for r in rows if r.get('result_kind') != 'PLANNED' and r.get('level') not in
                                     ('GEOMETRY_INVALID', 'NO_START') and 'area at any anchor' not in
                                     (r.get('first_problem') or '')),
         'records_without_level': sum(1 for r in rows if not r.get('level')),
         'config': {k: cfg.get(k) for k in ('n_trials', 'started', 'finished', 'wall_s', 'result_kind')}}
    # labels: area-excluded and invalid records carry their reason explicitly; count them separately
    a['explicit_outcomes'] = collections.Counter(
        'ASSEMBLABLE' if r.get('assemblable') else ('EXCLUDED (area)' if 'area at any anchor' in (r.get('first_problem') or '')
                                                   else f'NOT ASSEMBLABLE ({r.get("level")})') for r in rows)
    sample = sorted({(t['start'], t['condition'], t['seed']) for t in matrix})[::7][:25]
    a['start_reproducibility'] = {'identical_in_two_processes': reproducibility([list(s) for s in sample])[0],
                                  'sampled_start_configurations': len(sample)}
    if final:
        tr = [json.loads(line) for line in open(os.path.join(out, 'trials.jsonl'))]
        a['trials_jsonl_matches_partial'] = sorted(map(key, tr)) == sorted(map(key, rows)) and \
            sorted(json.dumps(r, sort_keys=True) for r in tr) == sorted(json.dumps(r, sort_keys=True) for r in rows)
        a['summary_matches_partial'] = json.load(open(os.path.join(out, 'summary.json'))) == \
            json.loads(json.dumps(fb.summarize(sorted(rows, key=lambda r: (r['condition'], r['formation'], r['scale'],
                                                                           r['orientation'], r['start'], r['seed'])))))
    # ---- results
    ok = [r for r in rows if r.get('assemblable')]

    def rate(rs):
        return {'trials': len(rs), 'assemblable': sum(1 for r in rs if r.get('assemblable')),
                'rate': round(sum(1 for r in rs if r.get('assemblable')) / len(rs), 3) if rs else None}
    res = {'overall': rate(rows)}
    for field in ('condition', 'formation', 'start'):
        res[f'by_{field}'] = {v: rate([r for r in rows if r[field] == v]) for v in sorted({r[field] for r in rows})}
    res['by_condition_start'] = {f'{c}/{s}': rate([r for r in rows if r['condition'] == c and r['start'] == s])
                                 for c in sorted({r['condition'] for r in rows}) for s in fb.STARTS}
    res['by_formation_condition'] = {f: {c: rate([r for r in rows if r['formation'] == f and r['condition'] == c])['rate']
                                         for c in sorted({r['condition'] for r in rows})}
                                     for f in sorted({r['formation'] for r in rows})}
    res['limiting_constraints'] = collections.Counter(category(r.get('first_problem')) for r in rows
                                                      if not r.get('assemblable')).most_common()
    res['unreachable_slots'] = stats([r.get('unreachable_slots') for r in rows if not r.get('assemblable')])
    res['blocked_slots'] = stats([r.get('blocked_slots') for r in rows if not r.get('assemblable')])
    for m in ('planning_cpu_s', 'search_cpu_s', 'planned_makespan_s', 'total_path_m', 'max_path_m', 'path_efficiency',
              'min_footprint_gap_m', 'min_obstacle_gap_m', 'planned_min_disc_distance_m', 'anchor_ahead_m', 'rss_mb'):
        res[m] = stats([r.get(m) for r in ok])
    res['search_cpu_s_all_trials'] = stats([r.get('search_cpu_s') for r in rows])
    res['footprint_violations'] = sum(1 for r in rows if r.get('footprint_violation'))
    # per formation and condition (scale 1.0, orientation 0): mean/sd/min/max over seeds
    per = {}
    groups = collections.defaultdict(list)
    for r in rows:
        if r['scale'] == 1.0 and r['orientation'] == 0.0:
            groups[(r['formation'], r['condition'], r['start'])].append(r)
    for (f, c, st), rs in sorted(groups.items()):
        okk = [r for r in rs if r.get('assemblable')]
        per[f'{f}|{c}|{st}'] = {'rate': round(len(okk) / len(rs), 2), 'n': len(rs),
                                'makespan': stats([r.get('planned_makespan_s') for r in okk]),
                                'total_path': stats([r.get('total_path_m') for r in okk]),
                                'min_gap': stats([r.get('min_footprint_gap_m') for r in okk]),
                                'cpu': stats([r.get('planning_cpu_s') for r in okk])}
    res['per_configuration'] = per
    audit = {'integrity': a, 'results': res}
    with open(os.path.join(out, 'audit.json'), 'w') as fh:
        json.dump(audit, fh, indent=1, default=str)
    print(json.dumps(a, indent=1, default=str))
    print(json.dumps({k: v for k, v in res.items() if k not in ('per_configuration', 'by_formation_condition')},
                     indent=1, default=str)[:6000])


if __name__ == '__main__':
    main()
