"""ROS-free tests of the assembly parameters and the assemble command line."""
import math

import pytest

from langrobot_formation import assembly_params as ap
from langrobot_formation import formation_catalog as fc
from langrobot_formation.cli import assemble as cli


@pytest.mark.parametrize('argv, text', [
    (['--formation', 'blob'], 'valid: column'),
    (['--formation', 'v', '--spacing', '-1'], 'outside [0.70, 3.0]'),
    (['--formation', 'v', '--spacing', '0'], 'outside [0.70, 3.0]'),
    (['--formation', 'v', '--spacing', '0.69'], 'outside [0.70, 3.0]'),
    (['--formation', 'v', '--spacing', '3.01'], 'outside [0.70, 3.0]'),
    (['--formation', 'v', '--spacing', '10'], 'outside [0.70, 3.0]'),
    (['--formation', 'v', '--spacing', 'abc'], "invalid float value: 'abc'"),
    (['--formation', 'v', '--spacing', 'nan'], 'must be a number'),
    (['--formation', 'v', '--robots', '1'], 'outside 2..7'),
    (['--formation', 'v', '--robots', '8'], 'outside 2..7'),
    (['--formation', 'cross', '--robots', '4'], 'supported: 5..7'),
    (['--formation', 'v', '--layout', '6'], 'layout = 6'),
    (['--formation', 'v', '--seed', '-3'], 'seed = -3'),
    (['--robots', '7'], '--formation'),
    (['--formation', 'v', '--gui', '--headless'], 'not allowed with'),
])
def test_invalid_arguments_exit_2_with_one_line(argv, text, capsys):
    with pytest.raises(SystemExit) as ex:
        cli.main(argv)
    err = capsys.readouterr().err
    assert ex.value.code == 2 and text in err and err.count('\n') == 1


@pytest.mark.parametrize('name', ap.FORMATIONS)
def test_dry_run_defaults(name, capsys):
    assert cli.main(['--formation', name, '--dry-run']) == 0
    assert f'"formation": "{name}", "robots": 7, "spacing": 0.8, "layout": 2' in capsys.readouterr().out


@pytest.mark.parametrize('name', ap.FORMATIONS)
def test_every_supported_count_builds_with_the_requested_spacing(name):
    for n in ap.SUPPORTED_ROBOTS[name][0]:
        req = ap.AssemblyRequest(name, n, 0.9)
        shape = fc.build(name, req.catalogue_params(), robot_count=n)
        assert len(shape.slots) == n and not shape.problems
        assert shape.min_centre_distance == pytest.approx(0.9, abs=1e-3)


def test_spacing_limits_are_inclusive():
    assert ap.AssemblyRequest('v', 7, 0.70).spacing == 0.70
    assert ap.AssemblyRequest('v', 7, 3.0).spacing == 3.0


def test_spacing_limits_are_the_catalogue_limits():
    assert ap.MIN_SPACING_M == fc.DEFAULT_MIN_CLEARANCE and ap.MAX_SPACING_M == fc.SP.hi


def test_limits_match_the_warehouse_configuration():
    import os

    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', '..', 'langrobot_bringup', 'config', 'swarm_warehouse.yaml')
    with open(path) as fh:
        a = yaml.safe_load(fh)['assembly']
    assert (a['position_tolerance'], a['yaw_tolerance']) == (ap.POSITION_TOLERANCE_M, ap.YAW_TOLERANCE_RAD)
    assert math.isclose(a['simultaneous']['robot_gap'], ap.MIN_ROBOT_GAP_M)


def test_end_states():
    ok = {'ready': True, 'assembly': {'status': 'ASSEMBLED', 'collisions': [], 'contacts': []}}
    assert ap.end_state(None) == ap.end_state({'ready': False}) == 'START_FAILED'
    assert ap.end_state(ok) == 'ASSEMBLED'
    assert ap.end_state(dict(ok, violation=True)) == 'SAFETY_FAILURE'
    frozen = {'status': 'FAILED', 'reason': 'plan state FROZEN: separation 0.31 m between a and b (< 0.38 m)'}
    assert ap.end_state({'ready': True, 'assembly': frozen}) == 'SAFETY_FAILURE'
    assert ap.end_state({'ready': True, 'assembly': {'status': 'FAILED', 'reason': 'TIMEOUT'}}) == 'ASSEMBLY_FAILED'


def test_offline_spread_uses_the_mission_planner_input():
    import os
    path = os.path.join(os.path.dirname(__file__), '..', '..', 'langrobot_bringup', 'config', 'swarm_warehouse.yaml')
    assert cli.mission_input(path) == (10, 2)       # assembly.planning: pose_samples, candidates


def test_code_provenance_is_taken_from_this_checkout():
    from langrobot_formation.experiment.provenance import code_provenance
    p = code_provenance()
    assert len(p['commit']) == 40 and isinstance(p['dirty_files'], list)
    assert len(p['code_sha256']['multi_robot_assembly.py']) == 64
