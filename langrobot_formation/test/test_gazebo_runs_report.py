"""gazebo_runs_report: rows from synthetic run folders (ROS-free)."""
import json
import os

from langrobot_formation.experiment import gazebo_runs_report as gr


def _write(path, doc):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as fh:
        json.dump(doc, fh)


def test_infeasible_request_has_no_session(tmp_path):
    d = str(tmp_path / 'row')
    plan = {'assemblable': False, 'reason': 'slot 6 clearance 0.21 m'}
    _write(os.path.join(d, 'request.json'), {'formation': 'row', 'layout': 2, 'robots': 7, 'spacing': 0.8,
                                             'plan': plan})
    r = gr.run_row(d, {})
    assert r['end_state'] == 'INFEASIBLE' and 'slot 6' in r['reason']
    assert r['online_plan_in_offline_range'] == 'n/a'


def test_assembled_run_is_compared_with_the_offline_range(tmp_path):
    d = str(tmp_path / 'v')
    _write(os.path.join(d, 'request.json'), {'formation': 'v', 'layout': 2, 'robots': 7, 'spacing': 0.8,
                                             'plan': {'assemblable': True, 'planned_makespan_s': 69.1}})
    metrics = {'planned_makespan_s': 90.0, 'priority': 'slot',
               'candidates': {'chosen': 1, 'makespan_s': [95, 90]},
               'planner_input': {'poses_world': [{'1': [0, 0, 0]}, {'1': [0.01, 0, 0]}]}}
    _write(os.path.join(d, 'session', 'result.json'), {
        'ready': True, 'wall_total_s': 600, 'realtime_factor': {'rtf_overall': 0.2},
        'assembly': {'status': 'ASSEMBLED', 'collisions': [], 'contacts': [], 'planning_latency_s': 9.5,
                     'executing_to_assembled_s': 80.0, 'assembled_at_s': 89.5, 'plan': {'metrics': metrics}}})
    open(os.path.join(d, 'session', 'launch.log'), 'w').close()
    r = gr.run_row(d, {('v', 2): {'min_s': 64.6, 'max_s': 82.2}})
    assert r['end_state'] == 'ASSEMBLED' and r['online_plan_in_offline_range'] == 'above'
    assert json.loads(r['poses_used']) == {'1': [0.01, 0, 0]} and r['session_wall_min'] == 10.0
    assert '| v | ASSEMBLED | 69.1 | 90.0 | 64.6-82.2 | above |' in gr.markdown([r], None)


def test_lock_refused_request_is_not_started(tmp_path):
    d = str(tmp_path / 'cross')
    _write(os.path.join(d, 'request.json'),
           {'formation': 'cross', 'layout': 2, 'plan': {'assemblable': True}})
    assert gr.run_row(d, {})['end_state'] == 'NOT_STARTED'
    # sim_run.sh creates the folder before it takes the lock
    os.makedirs(os.path.join(d, 'session'))
    assert gr.run_row(d, {})['end_state'] == 'NOT_STARTED'


def test_seed_falls_back_to_the_launch_log(tmp_path):
    d = str(tmp_path / 'tt')
    os.makedirs(os.path.join(d, 'session'))
    with open(os.path.join(d, 'session', 'launch.log'), 'w') as fh:
        fh.write("[sim_positioning-9] [INFO] [1.0] [sim_positioning]: Simulated positioning for ['f1']: "
                 "noise 0.020 m / 0.010 rad, 10 Hz, filter alpha 0.2, noise seed 2\n")
    assert gr.noise_seed(d, {'noise_seed': None}) == (2, 'launch.log')
    assert gr.noise_seed(d, {'noise_seed': 7}) == (7, 'manifest')


def test_seed_parsers():
    from langrobot_formation import assembly_experiment as ae
    assert ae.seed_from_param_output('Integer value is: 494236465') == 494236465
    assert ae.seed_from_param_output('ERR timed out after 15 s') is None
    assert ae.seed_from_launch_log(['nothing here']) is None
