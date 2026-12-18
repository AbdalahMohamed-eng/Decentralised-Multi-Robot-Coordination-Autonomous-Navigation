import json
import math

import pytest

import metrics as m
import report as r


def rows_driving(start, speed=0.3, error=(0.03, 0.04), skew=0.07, n=50):
    """Leader driving along the map frame's +x; the estimate is off by a fixed error and is taken
    skew seconds before the row, so it only scores right if truth is interpolated."""
    x0, y0, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    rows = []
    for i in range(n):
        t = round(0.2 * i, 3)
        d = speed * t
        te = round(max(t - skew, 0.0), 3)
        rows.append({'t': t, 'phase': '', 'p': {'leader': [x0 + c * d, y0 + s * d, yaw]}, 'pt': {'leader': t},
                     'e': {'leader': [speed * te + error[0], error[1], 0.0, te]}})
    return rows


def test_to_map_frame_rotates_and_translates():
    assert m.to_map_frame(1.0, 3.0, (1.0, 1.0, math.pi / 2)) == pytest.approx((2.0, 0.0))


def test_rmse_of_a_fixed_error_while_moving_and_rotated_map_frame():
    start = (2.0, -1.0, 2.0)
    pairs = m.position_pairs(rows_driving(start), start)
    assert len(pairs['leader']) == 50
    assert m.position_rmse(pairs['leader']) == pytest.approx(0.05, abs=1e-6)


def test_estimate_without_truth_around_it_is_left_out():
    rows = [{'t': 0.0, 'p': {'a': [0, 0, 0]}, 'e': {'a': [0, 0, 0, -1.0], 'b': [0, 0, 0, 0.0]}},
            {'t': 5.0, 'p': {'a': [1, 0, 0]}, 'e': {'a': [0, 0, 0, 2.5]}},      # truth gap of 5 s
            {'t': 5.2, 'p': {'a': [1, 0, 0]}, 'e': {'a': [1, 0, 0, 9.0]}}]      # newer than any truth
    assert m.position_pairs(rows, (0.0, 0.0, 0.0)) == {}


def test_repeated_estimate_counts_once():
    rows = [{'t': t, 'p': {'a': [0, 0, 0]}, 'e': {'a': [0.1, 0, 0, 0.0]}} for t in (0.0, 0.2, 0.4)]
    assert len(m.position_pairs(rows, (0.0, 0.0, 0.0))['a']) == 1


def test_report_gives_rmse_per_robot(tmp_path):
    rows = rows_driving((0.0, 0.0, 0.0), skew=0.0)
    for row in rows:
        row['p']['follower_1'] = [row['p']['leader'][0] - 0.8, 0.0, 0.0]
        row['pt']['follower_1'] = row['t']
        row['e']['follower_1'] = [row['p']['follower_1'][0], 0.02, 0.0, row['t']]
    (tmp_path / 'poses.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in rows))
    out = r.report(str(tmp_path))
    assert out['position_rmse_m'] == {'follower_1': 0.02, 'leader': 0.05}
    assert out['position_samples'] == {'follower_1': 50, 'leader': 50}
    text = r.rmse_table([out, {'run': 'old'}])
    assert '| Run | leader | follower_1 |' in text
    assert '| old | - | - |' in text


def test_run_recorded_without_estimates_has_no_rmse(tmp_path):
    (tmp_path / 'poses.jsonl').write_text(json.dumps({'t': 0, 'p': {'leader': [0, 0, 0]}}) + '\n')
    out = r.report(str(tmp_path))
    assert 'position_rmse_m' not in out
    assert r.rmse_table([out]) == ''
