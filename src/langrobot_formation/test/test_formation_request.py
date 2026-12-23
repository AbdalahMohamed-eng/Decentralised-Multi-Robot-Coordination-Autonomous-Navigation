"""ConfigureFormation request conversion and CLI validation (no ROS graph needed)."""
import json
import math

import pytest

from langrobot_formation import formation_catalog as fc

srv = pytest.importorskip('langrobot_msgs.srv')
from langrobot_formation.formation_request import fill_request, shape_to_response, to_spec  # noqa: E402
from langrobot_formation import formation_cli_v2 as cli  # noqa: E402

Req = srv.ConfigureFormation.Request


@pytest.mark.parametrize('name,params', [
    ('column', {'spacing': 0.9}),
    ('v', {'spacing': 0.9, 'angle_deg': 40.0, 'orientation_deg': -30.0}),
    ('grid', {'rows': 2, 'columns': 4, 'longitudinal_spacing': 0.9, 'lateral_spacing': 0.8, 'empty_cells': [3]}),
    ('two_teams', {'team_sizes': [3, 4], 'spacing': 0.85}),
    ('circle', {'radius': 1.3, 'center_robot': 1}),
    ('custom', {'positions': [[0.0, 0.0, 0.0], [-0.8, 0.8, 0.1], [-0.8, -0.8, 0.0], [-1.6, 1.6, 0.0],
                              [-1.6, 0.0, 0.0], [-1.6, -1.6, 0.0], [-2.4, 0.0, 0.0]], 'teams': list('AABBBCC')}),
])
def test_request_round_trip(name, params):
    req = fill_request(Req(), name, params, Req.EXECUTE, 2.0)
    n, p, ahead = to_spec(req)
    assert n == name and ahead == 2.0 and req.action == Req.EXECUTE
    assert fc.build(n, p) == fc.build(name, params)


def test_custom_coordinates_keep_double_precision():
    pos = [[0.0, 0.0], [-0.8123456789, 0.8], [-0.8, -0.8], [-1.6, 1.6], [-1.6, 0], [-1.6, -1.6], [-2.4, 0]]
    _, p, _ = to_spec(fill_request(Req(), 'custom', {'positions': pos}))
    assert p['positions'][1][0] == -0.8123456789


@pytest.mark.parametrize('mutate,msg', [
    (lambda r: setattr(r, 'formation', ''), 'no formation'),
    (lambda r: setattr(r, 'formation', 'hexagon'), 'unknown formation'),
    (lambda r: setattr(r, 'spacing', float('nan')), 'not a finite'),
    (lambda r: setattr(r, 'rows', -5), 'use -1'),
    (lambda r: setattr(r, 'anchor_ahead_m', 25.0), 'anchor_ahead_m'),
    (lambda r: setattr(r, 'custom_x', [0.0, 1.0]), 'only for the custom'),
])
def test_invalid_requests(mutate, msg):
    req = fill_request(Req(), 'column', {})
    mutate(req)
    with pytest.raises(fc.FormationError, match=msg):
        to_spec(req)


@pytest.mark.parametrize('field,value,msg', [
    ('custom_y', [0.0] * 6, 'custom_x has 7'),
    ('custom_yaw', [0.0] * 3, 'custom_yaw has 3'),
    ('custom_teams', ['A'], 'custom_teams has 1'),
    ('custom_x', [0.0] * 6 + [float('inf')], 'not a finite'),
])
def test_custom_arrays_are_validated(field, value, msg):
    req = fill_request(Req(), 'custom', {'positions': [[0.0, -0.8 * k] for k in range(7)]})
    setattr(req, field, value)
    with pytest.raises(fc.FormationError, match=msg):
        to_spec(req)


def test_custom_without_positions_is_rejected():
    with pytest.raises(fc.FormationError, match='needs custom_x'):
        to_spec(fill_request(Req(), 'custom', {}))


def test_response_carries_slots_and_drivability():
    res = shape_to_response(fc.build('v'), srv.ConfigureFormation.Response())
    assert len(res.slot_x) == 7 and not res.drivable and 'side lanes' in res.drive_reason
    assert res.level == fc.GEOMETRY_VALID


def test_cli_parameters_and_teams():
    a = cli.build_parser().parse_args(['set', '--formation', 'two_teams', '--team-a', '3', '--team-b', '4',
                                       '--spacing', '0.85'])
    assert cli.params_from_args(a) == {'spacing': 0.85, 'team_sizes': [3, 4]}
    a = cli.build_parser().parse_args(['set', '--formation', 'grid', '--rows', '2', '--columns', '4',
                                       '--longitudinal-spacing', '0.9', '--lateral-spacing', '0.8', '--execute'])
    assert a.execute and cli.params_from_args(a)['columns'] == 4
    a = cli.build_parser().parse_args(['preview', '--formation', 'v', '--angle', '45', '--spacing', '0.9'])
    assert cli.params_from_args(a) == {'spacing': 0.9, 'angle_deg': 45.0}
    with pytest.raises(fc.FormationError, match='team-a'):
        cli.params_from_args(cli.build_parser().parse_args(['set', '--formation', 'two_teams', '--team-b', '4']))


@pytest.mark.parametrize('argv', [['set'], ['set', '--formation', 'v', '--spacing', 'abc'],
                                  ['set', '--formation', 'v', '--spacing', 'nan'], ['fly']])
def test_cli_usage_errors(argv):
    with pytest.raises(SystemExit):
        cli.build_parser().parse_args(argv)


def test_invalid_commands_are_rejected_before_anything_is_sent(capsys):
    assert cli.run(['preview', '--formation', 'row', '--spacing', '0.1']) == 1
    assert 'nothing sent' in capsys.readouterr().out
    assert cli.run(['set', '--formation', 'column', '--radius', '1.0', '--execute']) == 1
    assert cli.run(['set', '--formation', 'grid', '--rows', '2', '--columns', '3']) == 1


def test_custom_file_errors_are_rejected_before_sending(tmp_path, capsys):
    f = tmp_path / 'bad.json'
    f.write_text(json.dumps({'positions': [[0, 0]] * 7}))
    assert cli.run(['custom', '--file', str(f), '--preview']) == 1
    assert 'invalid' in capsys.readouterr().out
    assert cli.run(['custom', '--file', str(tmp_path / 'missing.json')]) == 1


def test_list_and_plot(capsys):
    assert cli.run(['list']) == 0
    out = capsys.readouterr().out
    assert 'diamond' in out and '--angle ' in out and '--angle-deg' not in out and '--team-a' in out
    plot = cli.ascii_plot(fc.build('v'))
    rows = plot.splitlines()[:-1]                     # last line is the legend
    assert sum(r.count(' L ') for r in rows) == 1 and math.isfinite(len(plot))
