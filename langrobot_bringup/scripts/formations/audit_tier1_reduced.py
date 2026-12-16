#!/usr/bin/env python3
"""Audit of the reduced staged Tier 1 run (read-only; TIER1_REDUCED_EXPERIMENT_DESIGN.md §5).

    python3 audit_tier1_reduced.py <reduced output dir> <stopped 5280-trial output dir>

Writes audit.json (integrity + statistics) and audit.md into the reduced output directory.
"""
import collections
import json
import os
import sys

from langrobot_formation import formation_benchmark as fb

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from audit_tier1 import category, reproducibility, stats  # noqa: E402


def load(path):
    return [json.loads(line) for line in open(path) if line.strip()]


def main():
    out, old = sys.argv[1], sys.argv[2]
    cfg = json.load(open(os.path.join(out, 'config.json')))
    partial = load(os.path.join(out, 'trials_partial.jsonl'))
    final = load(os.path.join(out, 'trials.jsonl'))
    decision = json.load(open(os.path.join(out, 'stageA_decision.json')))
    selection = json.load(open(os.path.join(out, 'selection.json')))
    names = cfg['formations']
    passed = [n for n in names if decision[n]['continues']]
    exp = {'A': {fb._trial_key(t) for t in fb.stage_a_matrix(names)}}
    exp['B'] = {fb._trial_key(t) for t in fb.stage_b_matrix(passed)} - exp['A']
    exp['C'] = {fb._trial_key(t) for t in fb.stage_c_matrix(selection['candidates'])}
    expected = exp['A'] | exp['B'] | exp['C']
    keys = collections.Counter(fb._trial_key(r) for r in partial)
    integ = {
        'expected_by_stage': {k: len(v) for k, v in exp.items()}, 'expected_total': len(expected),
        'formula_check': len(expected) == 224 + 12 * len(passed),
        'records': len(partial), 'duplicates': sum(1 for c in keys.values() if c > 1),
        'missing': len(expected - set(keys)), 'unexpected': len(set(keys) - expected),
        'all_planned': all(r.get('result_kind') == 'PLANNED' for r in partial),
        'stage_field_matches_first_stage': all(
            r['stage'] == next(s for s in 'ABC' if fb._trial_key(r) in exp[s]) for r in partial),
        'final_matches_partial': sorted(json.dumps(r, sort_keys=True) for r in final) ==
        sorted(json.dumps(r, sort_keys=True) for r in partial),
        'summary_matches': json.load(open(os.path.join(out, 'summary.json'))) == json.loads(json.dumps(fb.summarize(
            sorted(partial, key=lambda r: (r['condition'], r['formation'], r['scale'], r['orientation'], r['start'],
                                           r['seed'])))))}
    sample = sorted({(r['start'], r['condition'], r['seed']) for r in partial})
    integ['start_reproducibility'] = {'identical_in_two_processes': reproducibility([list(s) for s in sample])[0],
                                      'start_configurations': len(sample)}
    ref = {fb._trial_key(r): r for r in load(os.path.join(old, 'trials_partial.jsonl'))}
    common = [r for r in partial if fb._trial_key(r) in ref]
    integ['determinism_vs_stopped_run'] = {
        'common_keys': len(common),
        'same_level_and_outcome': sum(1 for r in common if (r['level'], r['assemblable']) ==
                                      (ref[fb._trial_key(r)]['level'], ref[fb._trial_key(r)]['assemblable'])),
        'differences': [[list(fb._trial_key(r)), r['level'], ref[fb._trial_key(r)]['level']] for r in common
                        if (r['level'], r['assemblable']) != (ref[fb._trial_key(r)]['level'],
                                                              ref[fb._trial_key(r)]['assemblable'])][:10]}
    integ['stage_runtime'] = cfg.get('stages')

    def rate(rs):
        n = len(rs)
        k = sum(1 for r in rs if r.get('assemblable'))
        return {'trials': n, 'assemblable': k, 'rate': round(k / n, 3) if n else None}
    rows = partial
    base = [r for r in rows if r['scale'] == 1.0 and r['orientation'] == 0.0 and r['seed'] == 1]
    res = {'overall': rate(rows), 'stageA_open_seed1': rate([r for r in rows if r['stage'] == 'A']),
           'stageB_base_by_condition': {c: rate([r for r in base if r['condition'] == c]) for c in fb.CONDITIONS},
           'stageB_base_by_condition_start': {f'{c}/{s}': rate([r for r in base if r['condition'] == c and r['start'] == s])
                                              for c in fb.CONDITIONS for s in fb.STARTS},
           'stageB_base_by_formation': {f: rate([r for r in base if r['formation'] == f]) for f in passed},
           'formation_x_condition_seed1': {f: {c: [int(any(r['assemblable'] for r in base if r['formation'] == f
                                                               and r['condition'] == c and r['start'] == s))
                                                   for s in fb.STARTS] for c in fb.CONDITIONS} for f in passed},
           'spacing_1_25': {c: rate([r for r in rows if r['scale'] == 1.25 and r['condition'] == c])
                            for c in fb.B_SPACING_CONDITIONS},
           'spacing_1_0_column_same_conditions': {c: rate([r for r in base if r['condition'] == c and r['start'] == 'column'])
                                                  for c in fb.B_SPACING_CONDITIONS},
           'orientation_90_open_column': rate([r for r in rows if r['orientation'] == 90.0]),
           'orientation_0_open_column': rate([r for r in base if r['condition'] == 'open' and r['start'] == 'column']),
           'limiting_constraints': collections.Counter(category(r.get('first_problem')) for r in rows
                                                       if not r.get('assemblable')).most_common(),
           'unreachable_slots_in_failures': stats([r.get('unreachable_slots') for r in rows if not r.get('assemblable')]),
           'footprint_violations': sum(1 for r in rows if r.get('footprint_violation'))}
    ok = [r for r in rows if r.get('assemblable')]
    for m in ('planning_cpu_s', 'search_cpu_s', 'planned_makespan_s', 'total_path_m', 'max_path_m', 'path_efficiency',
              'min_footprint_gap_m', 'min_obstacle_gap_m', 'anchor_ahead_m', 'rss_mb'):
        res[m] = stats([r.get(m) for r in ok])
    res['search_cpu_s_all'] = stats([r.get('search_cpu_s') for r in rows])
    cons = {}
    for f in selection['candidates']:
        for c in fb.CONDITIONS:
            for s in fb.STARTS:
                rs = [r for r in rows if r['formation'] == f and r['condition'] == c and r['start'] == s and
                      r['scale'] == 1.0 and r['orientation'] == 0.0 and r['seed'] in (1, 2, 3, 4)]
                okk = [r for r in rs if r['assemblable']]
                cons[f'{f}|{c}|{s}'] = {'seeds': len(rs), 'feasible': len(okk),
                                        'makespan': stats([r.get('planned_makespan_s') for r in okk]),
                                        'total_path': stats([r.get('total_path_m') for r in okk]),
                                        'footprint_gap': stats([r.get('min_footprint_gap_m') for r in okk]),
                                        'obstacle_gap': stats([r.get('min_obstacle_gap_m') for r in okk]),
                                        'planning_cpu': stats([r.get('planning_cpu_s') for r in okk])}
    res['stageC_consistency'] = cons
    audit = {'integrity': integ, 'results': res, 'stageA_decision': decision, 'selection': selection}
    json.dump(audit, open(os.path.join(out, 'audit.json'), 'w'), indent=1, default=str)
    print(json.dumps(integ, indent=1, default=str))


if __name__ == '__main__':
    main()
