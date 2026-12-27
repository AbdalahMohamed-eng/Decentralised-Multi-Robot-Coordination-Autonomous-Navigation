"""Whole small missions with picture cameras in eval/fastsim.py (the real nodes, no Gazebo): the picture round comes after the exploration, completes
the objects and ends; without its planner the mission still ends."""
import importlib.util
import json
import math
import os
import sys
import types

import numpy as np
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


@pytest.mark.parametrize('rule, share', [('needed', 0.95), ('all', 0.90)])        # all: small rests are left on purpose (views.MIN_GAIN)
def test_every_object_is_photographed_and_the_mission_ends(tmp_path, rule, share):
    out, log = mission(tmp_path, extra=['--picture-rule', rule])
    assert out['result'] == 'COMPLETED' and out['contacts'] == 0 and out['coverage_pct'] > 98
    assert out['views']['ready'] >= share * out['views']['possible'] > 0 and out['views']['left'] == 0
    assert any(e['event'] == 'view_grant' for e in log)


def test_without_the_planner_the_mission_ends_as_before(tmp_path):
    out, log = mission(tmp_path, silent=True)
    assert out['result'] == 'COMPLETED' and not any(e['event'] == 'view_grant' for e in log)


def test_the_round_has_an_end(tmp_path):
    out, log = mission(tmp_path, extra=['--param', 'view_time_s=5'])
    assert out['result'] == 'COMPLETED'
    assert out['time_s'] < 400 and (out['views']['over'] in ('time', 'no progress') or out['views']['left'] == 0)


def test_a_trip_ends_when_a_teammate_has_taken_the_photo(tmp_path):
    """The robot drove on to the place, and nothing was left to photograph there."""
    fastsim = pytest.importorskip('fastsim')
    hall = ['--world', 'hall:16x9:seed=1', '--formation', 'column:1', '-n', '3', '--sensor', 'd455_mast', '--pictures', '--limit', '300']
    sim = fastsim.Sim(fastsim.parser().parse_args([*hall, '--strategy', 'sector_division', '--out', str(tmp_path)]))
    publish, trip = sim.bus.publish, {}

    def teammate(topic, msg, *args, **kw):
        publish(topic, msg, *args, **kw)
        d = json.loads(msg.data) if topic == '/team/assign' else {}
        if d.get('kind') == 'view' and d.get('cost', 0) > 5 and not trip:       # far enough: it is on its way for 10 s and more
            trip.update(d, t=sim.bus.t)
            sim.planner.shots += [(*d['goal'][:2], d['goal'][2] + c.yaw, c.fov) for c in sim.planner.cameras] * 3
    sim.bus.publish = teammate
    out = sim.run()
    log = [json.loads(line) for line in open(tmp_path / 'allocation.jsonl')]
    ends = [e for e in log if e['event'] in ('called_off', 'view_result') and e['id'] == trip['id']]
    assert [e['event'] for e in ends] == ['called_off'] and ends[0]['why'] == 'PHOTOGRAPHED' and ends[0]['t'] - trip['t'] <= 8
    assert out['result'] == 'COMPLETED' and out['contacts'] == 0


def test_fewer_pictures_show_the_same(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    every, _ = mission(tmp_path / 'a', extra=['--picture-rule', 'all'])
    needed, _ = mission(tmp_path / 'b', extra=['--picture-rule', 'needed'])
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
    assert out['result'] == 'COMPLETED' and out['views']['over'] in ('nobody can reach the rest', 'not worth the way') and out['time_s'] < 500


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
    last = max(e['t'] for e in log if e['event'] in ('release', 'view_result', 'run_up_result', 'make_way_result', 'called_off', 'aisle_end',
                                                     'gap_result', 'nudge_result'))         # a look into a gap is work as well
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
        a.health.on_placed(other, True, now + t, now + t)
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


def test_the_round_ends_when_every_robot_was_asked_and_none_can(tmp_path):
    """n7_ware_v1 (Gazebo 2026-12-25): the last goal ended at 401 s, places were left that nobody could reach, the round ended at 418 s."""
    fastsim = pytest.importorskip('fastsim')
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--out', str(tmp_path)])).allocator
    a.open_views, a.registry.claims = lambda: [('key', {})], {}
    a.views = dict(a.views or {'ready': 0, 'possible': 9, 'facets': 0, 'pictures': 0, 'offers': []}, t=1.0, heard=1.0)
    for t, asked, over in ((1.0, 0, False), (4.0, 0, False), (8.0, 1, False), (9.0, 2, True)):
        for r in a.names[:asked]:
            a.view_none[r] = t
        a.report = {'candidates': 0, 'all_done': True}
        a.view_report(False, t)
        assert bool(a.view_over) == over, t
    assert a.view_over == 'nobody can reach the rest'


def test_the_round_ends_soon_when_nobody_has_anything_to_do(tmp_path):
    """n7_fact_dc3, n7_fast3, n7_ware2, n7_ware_v1 (Gazebo 2026-12-25 and 26): after the last frontier nobody moved for 7, 20, 17 and 30 s."""
    fastsim = pytest.importorskip('fastsim')
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--out', str(tmp_path)])).allocator
    a.open_views, a.registry.claims, a.no_tour, a.gaps_left = lambda: [('key', {})], {}, None, 0

    def over(t, seen):
        a.views = dict(ready=0, possible=9, facets=0, pictures=0, offers=[], t=seen, heard=seen)
        a.report = {'candidates': 0, 'all_done': True}
        a.view_report(False, t)
        return a.view_over
    assert not over(1.0, 1.0) and not over(6.0, 6.0), 'somebody may still take a place'
    assert not over(8.0, 4.0), 'the list does not know yet what was seen last'
    a.gaps_left, a.gap_asked = 1, {r: 0.5 for r in a.names}
    assert not over(9.0, 8.0), 'nobody was asked for the gap since then'
    a.gap_asked = {r: 9.0 for r in a.names}
    assert over(10.0, 8.0) == 'nobody has anything to do'


def test_a_gap_that_was_given_up_gets_one_look_into_it(tmp_path):
    """n7_ware2 and n7_ware_v1 (Gazebo 2026-12-25): 1.3 m2 between the pallets was given up after looks past it."""
    fastsim = pytest.importorskip('fastsim')
    import test_reliability
    fm, i = test_reliability.pallet_rows()
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator
    a.much_behind = lambda f: True                                             # a gap that is worth the way at the end
    a.assign_pub.publish = lambda m: None                                      # no robot is there to answer
    a.poses = {a.names[0]: (2.0, 1.2, 0.0), a.names[1]: (2.0, 9.0, 0.0)}
    f, key = fm.frontiers[i], fm.keys[i]
    a.free_ticks = dict.fromkeys(a.names, 9)
    assert a.open_gaps(fm) == set(), 'not given up: the exploration takes care of it'
    a.sup.observed[key] = a.sup.max_observations
    assert a.open_gaps(fm) == {i}
    assert a.dispatch_gaps(list(a.names), {a.names[0]: {i: 1}, a.names[1]: {i: 1}}, fm, 50.0) == list(a.names), 'they explore first'
    now, left = 50.0, list(a.names)
    while len(left) == 2 and now < 70.0:                                      # the first one leaves it to a nearer teammate for some seconds
        left, now = a.dispatch_gaps(list(a.names), {}, fm, now), now + 1.0
    robot = next(r for r in a.names if r not in left)
    claim = a.registry.claims[robot]
    assert a.gap_ids == {claim.ident: ('gap', *key)} and alloc_share(fm, i, claim.goal) >= 0.7
    a.on_result(Msg(json.dumps({'robot': robot, 'id': claim.ident, 'result': 'SUCCEEDED'})))
    assert not a.registry.claims and a.open_gaps(fm) == set(), 'one look'
    assert robot not in a.dispatch_gaps([robot], {}, fm, now) and a.nudge_ids, 'it creeps on: the map takes a picture in after 0.5 m only'
    a.registry.release(robot)
    a.looked_into.tries = []
    a.aisles = lambda: [{'x': f.centroid[0] + 2.0, 'y': 5.0, 'yaw': 0.0, 'via': [f.centroid[0], 5.0], 'from': [f.centroid[0] - 2.0, 5.0], 'open': False}]
    assert a.open_gaps(fm) == set(), 'one robot drives through a narrow aisle'


class Msg:
    def __init__(self, data):
        self.data = data


def alloc_share(fm, i, goal):
    import alloc
    return alloc.seen_share(fm, i, goal, alloc.explore_params().goal_clearance)


def test_simulated_drives_arrive_with_the_goal_heading(tmp_path):
    """Gazebo (n7_fast3, n7_ware2, n7_ware_v1, n7_ware_v2): 7 to 9 deg off in the median, 3 of 351 goals more than 40. Here the median was 69 until 2026-12-25:
    explorer.py stopped the drive before the simulator had turned the robot, and what it was sent to see was not in view. One goal may be off, as in
    Gazebo: explorer.py tries a second time and then takes it as it is (LOOKS_PAST_DEG)."""
    fastsim = pytest.importorskip('fastsim')
    sim = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--out', str(tmp_path)]))
    goals, off, real = {}, [], sim.allocator.note

    def note(event, **k):
        if event in ('grant', 'view_grant'):
            goals[k['id']] = k['goal'][2]
        if event in ('release', 'view_result') and k['result'] == 'SUCCEEDED' and k['id'] in goals:
            off.append(abs(math.degrees(math.remainder(sim.robots[k['robot']].pose[2] - goals[k['id']], 2 * math.pi))))
        return real(event=event, **k)
    sim.allocator.note = note
    assert sim.run()['result'] == 'COMPLETED' and len(off) > 8
    assert sorted(off)[len(off) // 2] < 15.0 and sum(o > 40.0 for o in off) <= 1


@pytest.mark.parametrize('explores', [True, False], ids=['while somebody explores', 'after the exploration'])
def test_every_free_robot_is_asked_for_a_look_into_a_gap(tmp_path, explores):
    """n7_ware_v2 (Gazebo 2026-12-25): one robot is asked per tick. It was always the one that had waited longest: 3 of 7 robots in the whole mission."""
    fastsim = pytest.importorskip('fastsim')
    import test_reliability
    fm, i = test_reliability.pallet_rows()
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator
    a.much_behind = lambda f: True                                             # a gap that is worth the way at the end
    a.assign_pub.publish = lambda m: None
    a.poses = {a.names[0]: (2.0, 1.2, 0.0), a.names[1]: (2.0, 9.0, 0.0)}
    a.sup.observed[fm.keys[i]] = a.sup.max_observations
    a.view_wait = a.free_ticks = {a.names[0]: 99, a.names[1]: 9}
    a.exploring, asked, real = lambda: explores, [], a.view_limits
    a.view_limits = lambda robot, offers, now: asked.append(robot) or [0.0] * len(offers)        # too far for everybody: nobody goes
    for t in range(4):
        a.dispatch_gaps(list(a.names), {}, fm, 50.0 + t)
    a.view_limits = real
    assert asked == [a.names[0], a.names[1]] * (2 if explores else 4), 'in turn; after the exploration two in every tick'


def test_the_nearest_free_robot_gets_the_look_although_it_was_asked_last(tmp_path):
    """Offline mission P_fd2 (TEST_RESULTS 5co): robot5 stood free 4.5 m from the gap and was refused at 238 s, because a teammate was at work beside it. At
    239 s the gap was free, but it was the turn of robot6, 9.6 m away: the look took 19 s instead of 9 s."""
    fastsim = pytest.importorskip('fastsim')
    import test_reliability
    fm, i = test_reliability.pallet_rows()
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator
    a.much_behind = lambda f: True                                             # a gap that is worth the way at the end
    a.assign_pub.publish = lambda m: None
    near, far = a.names
    a.poses = {near: (2.0, 4.0, 0.0), far: (2.0, 9.0, 0.0)}                       # 3.7 and 5.5 m to a place that sees the gap
    a.sup.observed[fm.keys[i]] = a.sup.max_observations
    a.free_ticks, a.gap_asked = {near: 9, far: 9}, {near: 49.0, far: 45.0}
    a.dispatch_gaps(list(a.names), {}, fm, 50.0)
    assert list(a.registry.claims) == [near]


@pytest.mark.parametrize('explores', [False, True], ids=['after the exploration', 'while robot2 explores'])
def test_a_free_robot_without_a_photo_place_is_asked_for_a_gap_too(tmp_path, explores):
    """The recorded map of n7_fact_dc4 (Gazebo 2026-12-26) at 240 s. The gap at (26.6, 17.1) was given up at 215 s. robot1 stood free 7.7 m from it from 237 to
    246 s and was never asked: the photo places that were left belonged to teammates, every vain question for one set its waiting time back to 0, and
    only who has waited is asked for a gap. robot3 went at 258 s, from farther away, and the mission waited 19 s for it. While somebody explores it stays as
    it was: offline more looks during the exploration changed the whole mission without making it shorter."""
    fastsim = pytest.importorskip('fastsim')
    import alloc
    with np.load(os.path.join(HERE, 'data', 'gap_n7_fact_dc4.npz')) as z:
        cells, (res, x, y), poses = z['map'], (float(v) for v in z['info']), z['free'].tolist()
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator
    a.much_behind = lambda f: True                                             # a gap that is worth the way at the end
    a.assign_pub.publish = lambda m: None
    grid = alloc.OccGrid.from_msg_data(cells.ravel().tolist(), cells.shape[1], cells.shape[0], res, x, y, a.xp.free_threshold, a.xp.occupied_threshold)
    fm = alloc.extract(grid, a.xp)
    i = next(i for i, f in enumerate(fm.frontiers) if math.dist(f.centroid, (26.6, 17.1)) < 0.5)
    a.poses = {n: tuple(p) for n, p in zip(a.names, poses, strict=True)}
    a.sup.observed[fm.keys[i]] = a.sup.max_observations
    taken = (24.3, 12.8, 0.0)
    a.open_views = lambda: [('taken', {'x': taken[0], 'y': taken[1], 'yaw': 0.0, 'gain': 13.0, 'at': [23.0, 12.8]})]
    trip = a.registry.grant(a.names[1], taken[:2], taken, 238.0, radius=alloc.TRANSIT_RADIUS)
    if not explores:
        a.view_ids[trip.ident] = 'taken'
    a.views = dict(ready=0, possible=9, facets=0, pictures=0, offers=[], t=0.0, heard=0.0)
    for t in range(9):                                            # the nine seconds, in the order of Allocator.step
        a.dispatch_views(a.dispatch_gaps([n for n in a.names if n not in a.registry.claims], {}, fm, 238.0 + t), {}, fm, 238.0 + t)
    claim = a.registry.claims.get(a.names[0])
    if explores:
        assert claim is None
    else:
        assert claim is not None and claim.ident in a.gap_ids and alloc_share(fm, i, claim.goal) >= 0.7


def recorded_end(tmp_path):
    """The map and the places of the robots of n7_ware_v5 (Gazebo 2026-12-27) at 254 s: (allocator, frontiers, {name: index})."""
    fastsim = pytest.importorskip('fastsim')
    import alloc
    with np.load(os.path.join(HERE, 'data', 'gaps_n7_ware_v5.npz')) as z:
        cells, (res, x, y), places = z['map'], (float(v) for v in z['info']), z['places'].tolist()
    args = ['--world', 'hall:16x9:seed=1', '-n', '7', '--formation', 'wedge:1', '--sensor', 'd455_mast', '--pictures', '--strategy', 'sector_division']
    a = fastsim.Sim(fastsim.parser().parse_args([*args, '--out', str(tmp_path)])).allocator
    a.assign_pub.publish = lambda m: None
    grid = alloc.OccGrid.from_msg_data(cells.ravel().tolist(), cells.shape[1], cells.shape[0], res, x, y, a.xp.free_threshold, a.xp.occupied_threshold)
    fm = alloc.extract(grid, a.xp)
    a.grid, a.map_msg, a.cooperative = lambda: grid, object(), True
    a.poses = {n: tuple(p) for n, p in zip(a.names, places, strict=True)}
    a.view_wait, a.free_ticks = dict.fromkeys(a.names, 9), dict.fromkeys(a.names, 9)
    near = {n: next(i for i, f in enumerate(fm.frontiers) if math.dist(f.centroid, at) < 0.5) for n, at in
            {'small': (11.74, -1.1), 'rack': (18.93, -2.95), 'second': (16.38, -1.35)}.items()}
    return a, fm, near


@pytest.mark.parametrize('teammate_until_s', [0, 200], ids=['nothing else to do', 'a teammate is busy for long'])
def test_at_the_end_a_look_that_finds_nothing_must_not_make_the_mission_longer(tmp_path, teammate_until_s):
    """n7_ware_v5 (Gazebo 2026-12-27): looks from 231 to 266 s and from 254 to 280 s. 22 and 11 m2 were expected, 1.5 and 0.2 m2 of unknown floor lay behind
    the gaps, nothing was found. Beside other work a look costs no time."""
    a, fm, near = recorded_end(tmp_path)
    for k in ('small', 'rack'):
        a.sup.observed[fm.keys[near[k]]] = a.sup.max_observations
    assert a.open_gaps(fm) == {near['small'], near['rack']} and all(fm.gain_m2[i] > 10.0 for i in a.open_gaps(fm))
    a.trips_until = 254.0 + teammate_until_s
    for t in range(6):
        a.dispatch_gaps([n for n in a.names if n not in a.registry.claims], {}, fm, 254.0 + t)
    assert bool(a.gap_ids) == bool(teammate_until_s)
    assert a.gaps_left == 0, 'the round can end'


def test_at_the_end_a_small_rest_gets_no_second_goal(tmp_path):
    """n7_ware_v5 (Gazebo 2026-12-27): the last 47 s were a second goal to the rest at (16.4, -1.35), 1.5 m2 behind it, nothing was found. While a teammate
    explores, or when somebody has not been there yet, it stays as it was."""
    a, fm, near = recorded_end(tmp_path)
    f, i = fm.frontiers[near['second']], near['second']
    a.spent.add(f.centroid, 'SUCCEEDED')
    a.note_late(fm, {a.names[0]: {near['rack']: 1}})
    assert not a.late and not a.is_spent(f, fm.grid), 'there is something that nobody has looked at'
    trip = a.registry.grant(a.names[1], fm.frontiers[near['rack']].centroid, (19.0, 0.0, 0.0), 254.0)
    a.note_late(fm, {a.names[0]: {i: 1}})
    assert not a.late and not a.is_spent(f, fm.grid), 'a teammate explores'
    assert a.registry.release(a.names[1]) is trip
    a.note_late(fm, {a.names[0]: {i: 1}})
    assert a.late and a.is_spent(f, fm.grid)
    a.much_behind = lambda f: True
    assert not a.is_spent(f, fm.grid), 'with much floor behind it a second goal is worth it'


def test_a_look_into_a_gap_does_not_count_as_exploring(tmp_path):
    """n7_ware_v3 (Gazebo 2026-12-26): nobody explored after 224.5 s, but looks into gaps went on until 270.4 s without a word what they were for. While
    a team explores, the top of a wall counts half: the last photo place (gain 8) was offered at 273 s only. robot2, free since 252.3 s, drove there
    until 294 s."""
    fastsim = pytest.importorskip('fastsim')
    import test_reliability
    spec = importlib.util.spec_from_file_location('view_planner_node', os.path.join(HERE, '..', 'scripts', 'view_planner.py'))
    vp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vp)
    fm, i = test_reliability.pallet_rows()
    a, sent = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator, []
    a.much_behind = lambda f: True                                             # a gap that is worth the way at the end
    a.assign_pub.publish = sent.append
    a.poses, a.free_ticks = {a.names[0]: (2.0, 1.2, 0.0)}, dict.fromkeys(a.names, 9)
    a.sup.observed[fm.keys[i]] = a.sup.max_observations
    now = 50.0
    while not sent and now < 70.0:
        a.dispatch_gaps([a.names[0]], {}, fm, now)
        now += 1.0
    planner = types.SimpleNamespace(explores={}, soon={}, now=lambda: now)
    vp.ViewPlanner.on_assign(planner, sent[0])
    assert planner.explores == {} and planner.soon == {}
    frontier = {k: v for k, v in json.loads(sent[0].data).items() if k != 'kind'}
    vp.ViewPlanner.on_assign(planner, Msg(json.dumps(frontier)))
    assert list(planner.explores) == [a.names[0]], 'a place to explore says nothing'


def test_a_look_that_is_much_farther_than_counted_goes_to_a_teammate(tmp_path):
    """n7_ware_v3 (Gazebo 2026-12-26, 217 s): counted 10.3 m through an aisle as wide as a robot needs, planned 22.1 m round the racks. robot6 drove it, 54 s,
    the last work of the mission but one photo; robot5 was free 18 s later, 5 m from the place."""
    fastsim = pytest.importorskip('fastsim')
    import alloc
    with np.load(os.path.join(HERE, 'data', 'gap_n7_ware_v3.npz')) as z:
        cells, (res, x, y), places = z['map'], (float(v) for v in z['info']), z['places'].tolist()
    args = ['--world', 'hall:16x9:seed=1', '-n', '7', '--formation', 'wedge:1', '--sensor', 'd455_mast', '--pictures', '--strategy', 'sector_division']
    a, sent = fastsim.Sim(fastsim.parser().parse_args([*args, '--out', str(tmp_path)])).allocator, []
    a.assign_pub.publish = lambda m: sent.append(json.loads(m.data))
    grid = alloc.OccGrid.from_msg_data(cells.ravel().tolist(), cells.shape[1], cells.shape[0], res, x, y, a.xp.free_threshold, a.xp.occupied_threshold)
    fm = alloc.extract(grid, a.xp)
    a.grid, a.map_msg = lambda: grid, object()                                 # 4 m2 behind the gap: worth the way
    i = next(i for i, f in enumerate(fm.frontiers) if math.dist(f.centroid, (14.75, -3.15)) < 0.5)
    a.poses = {n: tuple(p) for n, p in zip(a.names, places, strict=True)}
    a.sup.observed[fm.keys[i]] = a.sup.max_observations
    a.view_wait, a.free_ticks = dict.fromkeys(a.names, 9), dict.fromkeys(a.names, 9)
    a.now = lambda: 217.0
    a.passing = {'robot4': None}                                              # it is in the narrow aisle, nobody waits for it
    a.poses['robot5'] = (30.0, 0.0, 0.0)                                      # at work somewhere else
    assert a.dispatch_gaps(['robot6'], {}, fm, 206.0) == ['robot6'], 'a teammate is nearer: it gets 10 s'
    assert a.dispatch_gaps(['robot6'], {}, fm, 217.0) == []
    job = sent[-1]
    assert 8.0 < job['cost'] < 12.0 and job['way_max'] == pytest.approx(job['cost'] + 5.0, abs=0.1)
    a.on_result(Msg(json.dumps({'robot': 'robot6', 'id': job['id'], 'result': 'DECLINED', 'reason': 'way 22.1 m', 'way_m': 22.1})))
    assert i in a.open_gaps(fm) and not a.blacklist.active('robot6', 217.0), 'nobody has looked, and the place is not to blame'
    assert a.dispatch_gaps(['robot6'], {}, fm, 229.0) == ['robot6'], 'too far for it'
    a.poses['robot5'] = (19.3, -5.7, 3.1)
    assert a.dispatch_gaps(['robot5', 'robot6'], {}, fm, 235.0) == ['robot6'] and sent[-1]['robot'] == 'robot5'
    a.registry.release('robot5')
    a.detours['robot6', ('gap', *fm.keys[i])] = (14.0, 235.0)                 # long, but not too long: it is asked again and may drive that way
    a.poses['robot5'] = (30.0, 0.0, 0.0)
    assert a.dispatch_gaps(['robot6'], {}, fm, 236.0) == [] and sent[-1]['cost'] == 14.0 and sent[-1]['way_max'] == 19.0


def test_a_robot_in_an_aisle_is_not_sent_again_where_no_path_leads(tmp_path):
    """n7_ware_v3 (Gazebo 2026-12-26): robot4 stood in the aisle at (12.1, -2.8) and got the goal (12.13, -0.88) at 207, 222 and 237 s: 'no Nav2 path'
    every time. The aisle was closed for the team until 252 s; robot6 drove 20.6 m round the racks instead of 10 m through it. n7_fact_dc3: the same."""
    sim, robot = in_the_aisle(tmp_path)
    a, now, sent = sim.allocator, sim.bus.t, []
    a.assign_pub.publish = lambda m: sent.append(json.loads(m.data))
    for r in sim.names:
        a.registry.release(r)
    go = a.passing[robot]
    go.inside, go.since, go.offer = True, now, dict(go.offer, open=True)
    here = a.poses[robot]
    go.offer.update(x=here[0], y=here[1])                                      # nothing more is known of it than where the robot stands
    a.views, a.now = dict(a.views, t=now + 1.0, aisles=[]), lambda: now + 12.0
    assert a.dispatch_pass([robot], now + 12.0) == [] and len(sent) == 1, 'a step on'
    a.on_result(Msg(json.dumps({'robot': robot, 'id': sent[0]['id'], 'result': 'REJECTED', 'reason': 'no Nav2 path'})))
    assert robot in a.passing and a.dispatch_pass([robot], now + 13.0) == [] and robot in a.passing, 'the next list of places may show another way'
    a.views = dict(a.views, t=now + 15.0)
    a.dispatch_pass([robot], now + 15.0)
    assert robot not in a.passing and len(sent) == 1, 'the same place again: the aisle is free for the others'


@pytest.mark.parametrize('teammate, goes', [(None, False), ('looks', True), ('explores', True)])
def test_the_last_photo_place_is_not_worth_19_s_of_the_whole_team(tmp_path, teammate, goes):
    """n7_ware_v3 (Gazebo 2026-12-26), 275 to 294 s: the last trip of the mission, 5.7 m for 8 pieces. While a teammate is at work longer it costs nothing."""
    fastsim = pytest.importorskip('fastsim')
    import test_reliability
    fm, _ = test_reliability.pallet_rows()
    a, sent = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator, []
    a.assign_pub.publish = lambda m: sent.append(json.loads(m.data))
    one, two = a.names
    a.poses = {one: (2.0, 1.2, 0.0), two: (2.0, 9.0, 0.0)}
    offer = {'x': 7.7, 'y': 1.2, 'yaw': 0.0, 'gain': 8.0, 'at': [9.0, 1.2]}
    a.now = lambda: 51.0
    a.views = {'t': 50.0, 'heard': 50.0, 'offers': [offer], 'aisles': [], 'facets': 1754, 'possible': 1737, 'ready': 1604, 'left': 133, 'pictures': 971}
    a.view_wait, a.free_ticks = dict.fromkeys(a.names, 9), dict.fromkeys(a.names, 9)
    idle = list(a.names)
    if teammate:
        claim = a.registry.grant(two, (12.0, 9.0), (12.0, 9.0, 0.0), 50.0)
        if teammate == 'looks':
            a.gap_ids[claim.ident] = ('gap', 0, 0)
        idle = [one]
    a.dispatch_views(idle, {}, fm, 51.0)
    assert [m['robot'] for m in sent] == ([one] if goes else [])
    if not goes:                                                       # nor later, when a free robot may take what was meant for a teammate
        a.now = lambda: 81.0                                               # TOUR_LEAVE_S is 15 s
        a.views.update(t=80.0, heard=80.0)
        a.dispatch_views(idle, {}, fm, 81.0)
        assert not sent


def test_a_robot_in_an_aisle_goes_on_past_a_teammate_that_only_looks_at_it(tmp_path):
    """n7_ware_v2 (Gazebo 2026-12-25): robot3 looked from 2.4 m away at a frontier 1.0 m from robot5, which was refused its way on 46 times in 45 s."""
    sim, robot = in_the_aisle(tmp_path)
    a, now = sim.allocator, sim.bus.t
    other = next(n for n in sim.names if n != robot)
    a.assign_pub.publish = lambda m: None
    for r in sim.names:
        a.registry.release(r)
    a.passing[robot].since, a.views = now, dict(a.views, t=now + 1.0)
    a.passing[robot].update(a.views['aisles'])
    goal = a.passing[robot].goal(a.poses[robot]) or a.passing[robot].on(a.poses[robot])
    beside = (goal[0], goal[1] + 1.0)
    a.registry.grant(other, beside, (goal[0] + 1.0, goal[1], 0.0), now)               # it will stand 1 m from there: wait
    assert a.dispatch_pass([robot], now + 20.0) == [] and robot not in a.registry.claims
    a.registry.release(other)
    a.registry.grant(other, beside, (goal[0] + 2.4, goal[1], 0.0), now)
    assert a.dispatch_pass([robot], now + 21.0) == [] and robot in a.registry.claims


def test_the_round_does_not_end_while_somebody_drives_to_a_frontier(tmp_path):
    """n7_fast2 (Gazebo 2026-12-24): over at 524 s, robot6 was on its way to a frontier; six more followed, 231 s without a planned photo."""
    out, log = mission(tmp_path)
    busy, ended = set(), []
    for e in log:
        if e['event'] in ('grant', 'gap_look'):
            busy.add(e['id'])
        elif e['event'] in ('release', 'gap_result', 'expire', 'stale_release'):
            busy.discard(e['id'])
        elif e['event'] == 'view_round_over':
            ended.append(set(busy))
    assert out['result'] == 'COMPLETED' and not any(ended)


def test_refusals_of_a_robot_that_could_not_go_anywhere_do_not_count(tmp_path):
    """n7_ware_v2: robot4 had no map; its planner refused 22 goals. Two refusals of a photo place or four of a small frontier give it up for the team."""
    fastsim = pytest.importorskip('fastsim')
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator
    robot, now = a.names[0], a.now()
    a.assign_pub.publish = lambda m: None
    a.health.start(now)
    a.poses = {n: (2.0 + k, 2.0, 0.0) for k, n in enumerate(a.names)}
    for k in range(8):
        key = ('place', k % 2)
        claim = a.registry.grant(robot, (5.0, 5.0), (4.0, 5.0, 0.0), now)
        if k < 4:
            a.view_ids[claim.ident], a.view_tries[key] = key, a.view_tries.get(key, 0) + 1
        a.on_result(Msg(json.dumps({'robot': robot, 'id': claim.ident, 'result': 'REJECTED', 'reason': 'no Nav2 path'})))
    assert max(a.view_tries.values()) == 2 and a.spent.looks(lambda c: True) == 2.0
    for n in a.names:
        a.health.on_heard(n, now)
    a.check_team(now)
    assert a.health.unavailable == {robot: 'unfit'}
    assert max(a.view_tries.values()) == 0 and a.spent.looks(lambda c: True) == 0.0


def test_a_waiting_robot_leaves_a_place_to_the_teammate_that_is_on_its_way(tmp_path):
    """After 15 s without a goal a robot took any place, also one that a teammate had next in its plan and was driving to. n7_fact_dc3 (Gazebo 2026-12-26):
    6 such goals, 95 of 521 m; offline up to 162 of 388 m, most of it over floor that was driven already. The rule was meant for a teammate that is stuck."""
    fastsim = pytest.importorskip('fastsim')
    a = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--strategy', 'sector_division', '--out', str(tmp_path)])).allocator
    waits, drives = a.names
    fm = types.SimpleNamespace(frontiers=[types.SimpleNamespace(centroid=(10.0, 5.0))], gain_m2=[5.0])
    a.poses = {waits: (1.0, 5.0, 0.0), drives: (8.0, 5.0, 0.0)}
    a.ways = lambda fm: types.SimpleNamespace(between=lambda p: np.array([[math.dist(q, r) for r in p] for q in p]))
    place = {waits: {0: (9.0, (10.0, 5.0, 0.0))}}

    def goes(now, x):
        a.movement.add(drives, x, 5.0, now)
        return bool(a.first_of_tours([waits], place, fm, None, now)[waits])
    a.withheld = {}
    assert not goes(0.0, 6.0) and not goes(10.0, 7.0) and not goes(20.0, 8.0), 'the teammate drives: it will be there'
    assert not goes(30.0, 8.0) and goes(36.0, 8.0), 'it has stood for 15 s: perhaps it is stuck'
    a.withheld, a.movement.since = {}, {}
    assert [goes(t, 0.1 * t) for t in (0.0, 45.0, 89.0, 91.0)] == [False, False, False, True], 'nobody waits for ever'
    a.withheld, a.movement.since, a.finished = {}, {}, 60.0
    assert [goes(t, 0.1 * t) for t in (0.0, 91.0, 149.0, 151.0)] == [False, False, False, True], 'the team still finishes places: no reason to drive 22 m'


def test_tops_of_walls_count_half_while_somebody_still_explores(tmp_path, monkeypatch):
    """Offline 2026-12-26: half of what the early trips to high walls photographed was later seen by teammates in passing."""
    fastsim = pytest.importorskip('fastsim')
    planner = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--out', str(tmp_path)])).planner
    clock, worth = [100.0], []
    monkeypatch.setattr(planner, 'now', lambda: clock[0])
    monkeypatch.setattr(sys.modules['views'], 'plan', lambda *a: worth.append(a[-1]) or ([], dict(facets=0, possible=0, ready=0, left=0, full=0, aisles=[])))

    def after(topic=None, **msg):
        if topic:
            topic(types.SimpleNamespace(data=json.dumps(msg)))
        planner.tick()
        return worth[-1]
    g = types.SimpleNamespace
    planner.map_msg = g(data=[-1] * 400, info=g(height=20, width=20, resolution=0.05, origin=g(position=g(x=0.0, y=0.0))))
    planner.poses = {'robot1': (0.5, 0.5)}
    assert planner.tops is not None and after() == 1.0
    old = fastsim.Sim(fastsim.parser().parse_args([*HALL, '--picture-rule', 'needed', '--out', str(tmp_path)])).planner
    assert old.tops is None, 'the recorder would throw such a photo away, and robots would drive there again'
    assert after(planner.on_assign, robot='robot1', id=1, goal=[1, 1, 0]) == 0.5
    assert after(planner.on_assign, robot='robot2', id=2, goal=[1, 1, 0], kind='view') == 0.5, 'robot1 still explores'
    assert after(planner.on_result, robot='robot1', id=1, result='SUCCEEDED') == 1.0
    after(planner.on_assign, robot='robot1', id=3, goal=[1, 1, 0])
    assert after(planner.on_assign, robot='robot1', cancel=3) == 1.0
    after(planner.on_assign, robot='robot1', id=4, goal=[1, 1, 0])
    clock[0] += 61.0
    assert after() == 1.0, 'a robot that failed on its way must not keep the walls waiting'
