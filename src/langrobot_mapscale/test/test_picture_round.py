"""Whole small missions with picture cameras in eval/fastsim.py (the real nodes, no Gazebo): the picture round comes after the exploration, completes
the objects and ends; without its planner the mission still ends."""
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'eval'), os.path.join(HERE, '..', 'langrobot_mapscale')]
HALL = ['--world', 'hall:12x8:clutter=2:seed=4', '--formation', 'column:0.8', '--at', '3.0', '4.0', '0.0', '-n', '2', '--sensor', 'rgbd_mast', '--limit', '900',
        '--pictures']


def mission(tmp_path, silent=False, extra=()):
    fastsim = pytest.importorskip('fastsim')
    a = fastsim.parser().parse_args([*HALL, *extra, '--out', str(tmp_path)])
    sim = fastsim.Sim(a)
    if silent:                                          # view_planner.py has died
        sim.bus.subs['/team/views'] = []
        sim.bus.timers = [t for t in sim.bus.timers if getattr(t['cb'], '__self__', None) is not sim.planner]
    out = sim.run()
    return out, [json.loads(line) for line in open(tmp_path / 'allocation.jsonl')]


def test_every_object_is_photographed_and_the_mission_ends(tmp_path):
    out, log = mission(tmp_path)
    assert out['result'] == 'COMPLETED' and out['contacts'] == 0 and out['coverage_pct'] > 98
    assert out['views']['ready'] >= 0.95 * out['views']['possible'] > 0
    assert any(e['event'] == 'view_grant' for e in log)


def test_without_the_planner_the_mission_ends_as_before(tmp_path):
    out, log = mission(tmp_path, silent=True)
    assert out['result'] == 'COMPLETED' and not any(e['event'] == 'view_grant' for e in log)


def test_the_round_has_an_end(tmp_path):
    out, log = mission(tmp_path, extra=['--param', 'view_time_s=5'])
    assert out['result'] == 'COMPLETED'
    assert out['time_s'] < 400 and (out['views']['over'] in ('time', 'no progress') or out['views']['left'] == 0)


def test_fewer_pictures_show_the_same(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    every, _ = mission(tmp_path / 'a', extra=['--picture-rule', 'all'])
    needed, _ = mission(tmp_path / 'b')
    assert needed['result'] == every['result'] == 'COMPLETED'
    assert needed['views']['pictures'] < 0.6 * every['views']['pictures']
    assert needed['views']['ready'] / needed['views']['possible'] > every['views']['ready'] / every['views']['possible'] - 0.03


def test_near_places_come_before_the_exploration_goes_on(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    on, off = mission(tmp_path / 'a', extra=['--param', 'view_near_m=4'])[1], mission(tmp_path / 'b')
    grants = [e for e in on if e['event'] in ('grant', 'view_grant')]
    kinds = [e['event'] for e in grants]
    assert 'view_grant' in kinds[:len(kinds) - kinds[::-1].index('grant')]                # one of them before the last frontier
    assert off[0]['result'] == 'COMPLETED' and off[0]['view_goals_near'] == 0


def test_the_round_ends_when_nobody_can_reach_the_rest(tmp_path):
    """Offline mission in the factory, 2026-12-24: the last picture at 578 s, four places were left that no robot could reach, and at 893 s the
    robots still stood. They would have waited for view_time_s, 900 s after the last frontier."""
    fastsim = pytest.importorskip('fastsim')
    sim = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--out', str(tmp_path)]))
    real = sim.allocator.on_views

    def behind_the_wall(msg):
        d = json.loads(msg.data)
        d['offers'].append({'x': -3.0, 'y': -3.0, 'yaw': 0.0, 'gain': 9.0, 'at': [-3.5, -3.0]})
        msg.data = json.dumps(d)
        real(msg)
    sim.bus.subs['/team/views'] = [(behind_the_wall, None)]
    out = sim.run()
    assert out['result'] == 'COMPLETED' and out['views']['over'] == 'nobody can reach the rest' and out['time_s'] < 500
