"""Tier 1 benchmark logic (matrix, reproducible starts, area rule, statistics, ranking with hard rejection)."""
import subprocess
import sys

import pytest

fb = pytest.importorskip('langrobot_formation.formation_benchmark')
from langrobot_formation import formation_catalog as fc  # noqa: E402


def test_matrix_covers_the_complete_catalogue():
    names = fb.formations()
    assert set(names) >= set(fc.CATALOG) - {'custom'} and 'custom_example' in names
    m = fb.trial_matrix(('open', 'narrow_aisle'), names, 2)
    per_formation = 2 * (2 * 2 * 2) + 2 * (2 * 1 * 2)        # seeds x (scales x orientations x starts)
    assert len(m) == len(names) * per_formation


def test_scattered_starts_are_reproducible_and_keep_off_every_slot():
    a = fb.starts_for('scattered', 'open', 3)
    assert a == fb.starts_for('scattered', 'open', 3) and a != fb.starts_for('scattered', 'open', 4)
    keep = [p for p, _, _ in fb.catalogue_keepout('open')]
    for x, y, _ in a.values():
        assert min((x - px) ** 2 + (y - py) ** 2 for px, py in keep) >= 0.7 ** 2 - 1e-9
    code = ('from langrobot_formation import formation_benchmark as fb; '
            'print(sorted((k, tuple(round(v, 6) for v in p)) for k, p in fb.starts_for("scattered", "open", 3).items()))')
    other = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, check=True).stdout.strip()
    assert other == str(sorted((k, tuple(round(v, 6) for v in p)) for k, p in a.items()))   # other process


def test_column_starts_stand_behind_the_site():
    s = fb.starts_for('column', 'narrow_aisle', 1)
    x, y, yaw = fb.site_pose('narrow_aisle')
    assert s[1] == (x, y, yaw) and abs(s[7][0] - (x - 4.8)) < 0.05


def test_formations_leaving_the_condition_area_are_not_counted():
    out = fb.run_trial({'condition': 'narrow_aisle', 'environment': 'factory', 'formation': 'row', 'scale': 1.0,
                        'orientation': 0.0, 'start': 'column', 'seed': 1})
    assert not out['assemblable'] and 'narrow_aisle area' in out['first_problem']


def _summary(name, rate, makespan, violations=0, cond='open', start='column'):
    st = {'mean': makespan, 'sd': 0.0, 'min': makespan, 'max': makespan, 'n': 3}
    s = {'condition': cond, 'formation': name, 'scale': 1.0, 'orientation': 0.0, 'start': start, 'trials': 3,
         'assemblable': int(rate * 3), 'success_rate': rate, 'footprint_violations': violations,
         'typical_problem': 'x'}
    for m in fb.NUMERIC + ('search_cpu_s', 'rss_mb'):
        s[m] = dict(st) if m == 'planned_makespan_s' else {'mean': 1.0, 'sd': 0, 'min': 1, 'max': 1, 'n': 3}
    return s


def test_ranking_rejects_violations_and_infeasible_formations():
    summ = [_summary('a', 1.0, 10.0), _summary('b', 1.0, 30.0), _summary('c', 2 / 3, 5.0),
            _summary('d', 1.0, 1.0, violations=1)]
    r = fb.rank(summ)['open/column']
    assert [o['formation'] for o in r['overall']] == ['a', 'b']        # faster first; c and d never ranked
    assert {x['formation'] for x in r['rejected']} == {'c', 'd'}
    assert r['best_fast_assembly'] == 'a'


def test_weights_change_the_order():
    summ = [_summary('a', 1.0, 10.0), _summary('b', 1.0, 30.0)]
    summ[1]['total_path_m'] = {'mean': 0.1, 'sd': 0, 'min': 0.1, 'max': 0.1, 'n': 3}
    r = fb.rank(summ, {'planned_makespan_s': (0.1, 'min'), 'total_path_m': (5.0, 'min')})['open/column']
    assert r['overall'][0]['formation'] == 'b'


def test_statistics():
    s = fb._stats([1.0, 2.0, 3.0, None, float('nan')])
    assert s == {'mean': 2.0, 'sd': 1.0, 'min': 1.0, 'max': 3.0, 'n': 3}
    assert fb._stats([]) is None


def test_interrupted_run_resumes_without_repeating_trials(tmp_path):
    out = str(tmp_path)
    rows, _, _ = fb.run_benchmark(('narrow_aisle',), ['row'], 1, out, workers=1, scales=(1.0,), log=lambda *a: None)
    assert len(rows) == 2
    logs = []
    rows2, _, _ = fb.run_benchmark(('narrow_aisle',), ['row'], 1, out, workers=1, scales=(1.0,), log=logs.append)
    assert len(rows2) == 2 and any('2 trials already done, 0 to run' in x for x in logs)


# ---- reduced staged design (TIER1_REDUCED_EXPERIMENT_DESIGN.md)
def test_reduced_design_counts_match_the_approved_document():
    names = fb.formations()
    assert len(names) == 22 and len(fb.stage_a_geometry(names)) == 88
    a = fb.stage_a_matrix(names)
    assert len(a) == 44
    b = fb.stage_b_matrix(names)
    new_b = {fb._trial_key(t) for t in b} - {fb._trial_key(t) for t in a}
    assert len(new_b) == 12 * 22                      # 12 new per formation, 2 reused from A
    c = fb.stage_c_matrix(['column', 'two_teams', 'v', 'grid', 'circle', 'row'])
    assert len(c) == 180 and not ({fb._trial_key(t) for t in c} & {fb._trial_key(t) for t in a + b})
    assert 44 + 12 * 22 + 180 == 488 and 44 + 12 * 2 + 180 == 248


def _row(f, cond, ok, start='column', seed=1, makespan=20.0, path=10.0, gap=0.3, stage='B', violation=False):
    return {'formation': f, 'condition': cond, 'start': start, 'seed': seed, 'scale': 1.0, 'orientation': 0.0,
            'stage': stage, 'assemblable': ok, 'footprint_violation': violation, 'planned_makespan_s': makespan,
            'total_path_m': path, 'min_footprint_gap_m': gap, 'min_obstacle_gap_m': 1.0, 'planning_cpu_s': 1.0,
            'first_problem': '' if ok else 'no path for robot 3 to slot 2'}


def test_stage_a_controls_continue_and_exclusions_have_reasons():
    rows = [_row('column', 'open', False, stage='A'), _row('column', 'open', False, 'scattered', stage='A'),
            _row('v', 'open', True, stage='A'), _row('circle', 'open', False, stage='A'),
            _row('circle', 'open', False, 'scattered', stage='A')]
    geo = fb.stage_a_geometry(['column', 'v', 'circle'])
    d = fb.stage_a_decision(['column', 'v', 'circle'], geo, rows)
    assert d['column'][0] and 'CONTROL' in d['column'][1]
    assert d['v'][0] and not d['circle'][0] and 'EXCLUDED' in d['circle'][1] and 'no path' in d['circle'][1]


def test_stage_c_selection_rule():
    conds = list(fb.CONDITIONS)
    rows = []
    for f, n_ok, ms in (('v', 5, 20), ('arrow', 5, 10), ('grid', 4, 30), ('square', 4, 15), ('circle', 2, 5),
                        ('row', 3, 40), ('double_column', 5, 25), ('cross', 5, 50)):
        rows += [_row(f, c, i < n_ok, makespan=ms) for i, c in enumerate(conds)]
    rows += [_row('wedge', c, True, violation=(c == 'open')) for c in conds]
    sel = fb.stage_c_selection(['column', 'two_teams', 'v', 'arrow', 'grid', 'square', 'circle', 'row',
                                'double_column', 'cross', 'wedge'], rows)
    assert sel['candidates'][:2] == ['column', 'two_teams']
    assert 'circle' not in sel['eligible'] and 'wedge' not in sel['eligible']      # < 3 conditions / violation
    chosen = sel['static_selected']
    assert len(chosen) == 4 and len({fb.FAMILY_OF[f] for f in chosen}) == 4         # one per family
    assert 'arrow' in chosen and 'v' not in chosen                                  # arrow dominates v (V family)
