"""spread_report: comparison and ranking from synthetic rows (ROS-free)."""
from langrobot_formation.experiment import spread_report as sr


def row(f, lay, lo, med, hi, status='ASSEMBLABLE', bad=0):
    ok = status == 'ASSEMBLABLE'
    return {'formation': f, 'layout': lay, 'status': status, 'reason': '' if ok else 'slot 6 clearance',
            'n_draws': 20, 'n_infeasible_draws': bad, 'exact_s': med if ok else None,
            'min_s': lo if ok else None, 'p25_s': med if ok else None, 'median_s': med if ok else None,
            'p75_s': med if ok else None, 'max_s': hi if ok else None, 'std_s': 1.0 if ok else None,
            'spread_s': hi - lo if ok else None}


def test_summary_counts_smaller_larger_and_newly_infeasible():
    ref = [row('a', 2, 60, 70, 90), row('b', 2, 60, 65, 70), row('c', 2, 50, 55, 60),
           row('r', 2, 0, 0, 0, 'INFEASIBLE')]
    new = [row('a', 2, 65, 70, 75), row('b', 2, 55, 65, 80), row('c', 2, 0, 0, 0, 'INFEASIBLE'),
           row('r', 2, 0, 0, 0, 'INFEASIBLE')]
    s = sr.summary(ref, new)
    assert (s['pairs'], s['smaller'], s['larger']) == (2, 1, 1)
    assert s['newly_infeasible'] == ['c@L2']


def test_ranking_by_median_and_overlap_is_reported():
    rows = [row('slow', 2, 80, 90, 100), row('fast', 2, 60, 65, 85), row('mid', 2, 70, 75, 82),
            row('row', 2, 0, 0, 0, 'INFEASIBLE')]
    assert [r['formation'] for r in sr.ranking(rows, 2)] == ['fast', 'mid', 'slow']
    txt = '\n'.join(sr.ranking_lines(rows, [2]))
    assert 'No clear winner: fast and mid' in txt and 'INFEASIBLE: row' in txt


def test_no_overlap_is_not_called_a_tie():
    assert not sr.overlaps(row('a', 1, 50, 52, 55), row('b', 1, 60, 62, 65))


def test_limit_draws_uses_the_first_draws_and_the_best_candidate():
    def plan(d, c, t, ok=True):
        return {'formation': 'v', 'layout': 2, 'draw': d, 'candidate': c, 'assemblable': ok,
                'planned_makespan_s': t, 'reason': '' if ok else 'no path'}
    plans = [plan(-1, 0, 70.0)] + [plan(d, c, 60.0 + 10 * d + c) for d in range(3) for c in range(2)]
    doc = {'draws': 3, 'candidates': 2, 'plans': plans, 'rows': [], 'rows_first': []}
    cut = sr.limit_draws(doc, 2)
    assert cut['draws'] == 2
    assert (cut['rows'][0]['min_s'], cut['rows'][0]['max_s']) == (60.0, 70.0)          # best of the 2 candidates
    assert (cut['rows_first'][0]['min_s'], cut['rows_first'][0]['max_s']) == (60.0, 70.0)
    assert cut['rows'][0]['n_draws'] == 2
