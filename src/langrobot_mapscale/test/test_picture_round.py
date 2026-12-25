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


def test_the_round_ends_when_it_becomes_too_slow(tmp_path):
    """n7_pictures_real1, real2 and ware1 (Gazebo, 2026-12-24): the last 117 to 267 s of the picture round finished 0.1 to 2.4 % of the surfaces."""
    slow, _ = mission(tmp_path, extra=['--param', 'view_slow_s=4'])
    assert slow['result'] == 'COMPLETED' and slow['views']['over'] == 'too slow' and slow['coverage_pct'] > 98, slow['views']


def test_the_floor_is_photographed_too(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    one, _ = mission(tmp_path / 'a')
    three, _ = mission(tmp_path / 'b', extra=['--picture-sides', 'three_sides'])
    assert one['result'] == three['result'] == 'COMPLETED'
    assert one['views']['facets'] > three['views']['facets'] + 50 and one['views']['ready'] >= 0.9 * one['views']['possible']
    # one: 249 s before and after 2026-12-25. three: 255, then 226 s, because the wait at the end of its round became shorter; the margin was 20 s until then
    assert one['views']['pictures'] < three['views']['pictures'] and one['time_s'] <= three['time_s'] + 30


def test_one_robot_drives_through_the_aisle_that_nobody_can_see_into(tmp_path):
    """n7_fast2 (Gazebo 2026-12-24): behind the last rack of the factory 0.6 m of floor in the middle stayed unknown. Nobody was sent in, 4 m of the wall had
    no photo, and the robots looked into the aisle from outside until 214 s after the end of the picture round."""
    fastsim = pytest.importorskip('fastsim')
    a = fastsim.parser().parse_args(['--world', 'hall:18x8:aisle=0.95', '--formation', 'column:0.8', '--at', '4.0', '5.0', '0.0', '-n', '2', '--sensor',
                                     'd455_mast', '--limit', '900', '--pictures', '--sees', '4', '--out', str(tmp_path)])
    sim = fastsim.Sim(a)
    inside, unknown = set(), []
    real, (row, _), (_, c) = sim.allocator.on_views, sim.world.cells([9.0], [0.5]), sim.world.cells([3.5, 14.5], [0.5, 0.5])

    def look(msg):
        now = {name for name, r in sim.robots.items() if 6.0 < r.pose[0] < 12.0 and r.pose[1] < 0.9}
        if now and not inside:
            unknown.append(int((sim.map[row[0], c[0]:c[1]] < 0).sum()))
        inside.update(now)
        real(msg)
    sim.bus.subs['/team/views'] = [(look, None)]
    out = sim.run()
    shots = sim.planner.shots
    log = [json.loads(line) for line in open(tmp_path / 'allocation.jsonl')]
    ends = [e['how'] for e in log if e['event'] == 'aisle_end']
    assert unknown and unknown[0] > 0, 'the test must be like Gazebo: a part of the aisle is unknown when the robot goes in'
    assert ends.count('out') == 1 and len(inside) == 1, (ends, inside)
    assert out['result'] == 'COMPLETED' and out['contacts'] == 0 and out['coverage_pct'] > 98
    x = sorted([4.0, *[s[0] for s in shots if s[1] < 0.9 and 4.0 < s[0] < 14.0], 14.0])
    assert max(b - a for a, b in zip(x, x[1:])) < 2.5, f'the wall behind the rack is photographed all along, not only its ends: {x}'         # noqa: B905
    over = [e['t'] for e in log if e['event'] == 'view_round_over']
    assert not over or not [e for e in log if e['event'] == 'grant' and e['t'] > over[0]], 'after the round nobody drives to a small rest again'


AISLE = ['--world', 'hall:18x8:aisle=0.95', '--formation', 'column:0.8', '--at', '4.0', '5.0', '0.0', '-n', '2', '--sensor', 'd455_mast', '--limit', '900',
         '--pictures', '--sees', '4']


@pytest.mark.parametrize('aisles', ['refused', 'stuck'])
def test_the_mission_ends_soon_when_nobody_gets_through_the_aisle(tmp_path, aisles):
    """The rests in the aisle stay unknown then. Before 2026-12-25 they stayed work for ever when they were longer than 1.2 m."""
    fastsim = pytest.importorskip('fastsim')
    out = fastsim.simulate([*AISLE, '--aisles', aisles, '--out', str(tmp_path)])
    log = [json.loads(line) for line in open(tmp_path / 'allocation.jsonl')]
    ends = [e['t'] for e in log if e['event'] == 'aisle_end']
    assert ends and out['result'] == 'COMPLETED' and out['contacts'] == 0
    assert not [e for e in log if e['event'] == 'grant' and e['centroid'][1] < 1.2 and 5.0 < e['centroid'][0] < 13.0 and e['t'] > ends[-1]], \
        'nobody looks into an aisle again that was given up'
    last = max(e['t'] for e in log if e['event'] in ('release', 'view_result', 'run_up_result', 'make_way_result', 'called_off', 'aisle_end'))
    assert log[-1]['t'] - last < 32.0, 'the team stands without a goal: 15 s to be sure, then 10 reports. Before 2026-12-25 it was 60 s'


def in_the_aisle(tmp_path):
    """A mission of two robots, stopped as soon as one of them is on its way through the aisle: (simulation, that robot)."""
    fastsim = pytest.importorskip('fastsim')
    sim = fastsim.Sim(fastsim.parser().parse_args([*AISLE, '--out', str(tmp_path)]))
    real, there = sim.move, []

    def move():
        real()
        there.extend(r for r, go in sim.allocator.passing.items() if go.far > 2.0)
        sim.a.limit = -61.0 if there else sim.a.limit                                 # Sim.run ends
    sim.move = move
    sim.run()
    return sim, there[0]


def test_an_aisle_is_free_again_when_the_robot_in_it_fails(tmp_path):
    sim, robot = in_the_aisle(tmp_path)
    a, now = sim.allocator, sim.bus.t
    other = next(n for n in sim.names if n != robot)
    for t in range(1, 11):                                                            # only the other one is heard
        a.health.on_heard(other, now + t)
        a.check_team(now + t)
    assert a.health.unavailable == {robot: 'lost'} and not a.passing
    assert a.aisle_free(a.passed[-1][0], now + 11) and a.aisle_open(a.passed[-1][0]), 'the other one may try it'


def test_a_robot_in_an_aisle_does_not_wait_for_ever(tmp_path):
    """Its next goal is refused as long as a teammate has the floor in front of it. After PASS_HOLD_S it is a robot like any other."""
    sim, robot = in_the_aisle(tmp_path)
    a, now = sim.allocator, sim.bus.t
    a.registry.release(robot)
    a.registry.grant = lambda *_, **__: None
    a.passing[robot].since = now
    a.views = dict(a.views, t=now + 1.0)
    assert a.dispatch_pass([robot], now + 20.0) == [] and robot in a.passing
    a.report = {'candidates': 0, 'all_done': True}
    a.view_report(False, now + 20.0)
    assert a.report['candidates'] > 0 and not a.report['all_done'] and a.view_stuck is None, 'the mission is not over while it is in there'
    assert a.dispatch_pass([robot], now + 60.0) == [robot] and robot not in a.passing


def test_a_robot_steps_aside_where_it_stands_when_everybody_works_everywhere(tmp_path):
    """Gazebo 2026-12-24, three runs: in the last phase a parked robot drove 15 to 23 m back to its old region to let a teammate pass, up to 106 s, and the
    teammate waited for it."""
    fastsim = pytest.importorskip('fastsim')
    import alloc
    asked, real = [], alloc.make_way_goal

    def goal(fm, pose, mates, xp, route, prefer=None, blacklist=()):
        asked.append((sim.allocator.cooperative, prefer is None))
        return real(fm, pose, mates, xp, route, prefer, blacklist)
    sim = fastsim.Sim(fastsim.parser().parse_args([*AISLE, '--out', str(tmp_path)]))
    sim.a.limit = 0.0                                                                 # only the first minute: the team, a map and a division
    sim.run()
    a, (one, other) = sim.allocator, sim.names
    alloc.make_way_goal = goal
    try:
        for everywhere in (False, True):
            a.cooperative = everywhere
            a.make_way_req = {one: (other, a.poses[one], a.now(), None)}
            a.dispatch_make_way([one], a.now())
            a.registry.release(one)
    finally:
        alloc.make_way_goal = real
    assert asked == [(False, False), (True, True)]
