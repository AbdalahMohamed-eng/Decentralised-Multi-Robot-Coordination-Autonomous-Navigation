"""Failure handling: lost and unfit robots, a lost leader, creeps without room. No ROS. Whole missions with failures run in
eval/fastsim_batch.py failures; here only a leader that fails before it has divided the hall."""
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), HERE, os.path.join(HERE, '..', 'eval')]

import health  # noqa: E402
import measure  # noqa: E402
import sector_division as sd  # noqa: E402

NAMES = [f'robot{k}' for k in range(1, 8)]
COLUMN = [(-0.8 * k, 0.0, 0.0) for k in range(7)]


def division(**kw):
    plan = sd.DivisionPlan(COLUMN, 0, NAMES)
    plan.start(0.0)
    plan.div.divide(-8.0, 22.0, 0.0)
    return dict(plan.to_json(1.0), startup=False, measuring=[], **kw)


def state(d=None, help_mode='leader'):
    st = sd.DivisionState(NAMES, 1, help_mode=help_mode)
    st.set_division(d or division())
    return st


def everyone(st):
    out = {}
    for r, k in st.working.items():
        u0, u1, v0, v1 = st.box(k)
        out[r] = (*st.frame.xy((u0 + u1) / 2, (v0 + v1) / 2), 0.0)
    return out


def test_silent_robot_is_lost_and_comes_back():
    h = health.TeamHealth(['robot1', 'robot2'], lost_s=8.0)
    for r in h.names:
        h.on_heard(r, 0.0)
    assert h.update(100.0) == {}                              # not started: nobody is lost
    h.start(100.0)
    h.on_heard('robot1', 100.0)
    h.on_heard('robot2', 100.0)
    h.on_heard('robot1', 109.0)
    assert h.update(109.0) == {'robot2': 'lost'}
    h.on_heard('robot2', 110.0)
    assert h.update(110.0) == {} and [e['state'] for e in h.take_events()] == ['lost', 'available']


def test_robot_never_heard_is_lost_after_the_start():
    h = health.TeamHealth(['robot1'], lost_s=8.0)
    h.start(5.0)
    assert h.update(12.0) == {} and h.update(13.5) == {'robot1': 'lost'}


def test_repeated_failures_without_moving_make_a_robot_unfit_for_a_while():
    h = health.TeamHealth(['robot1'], unfit_s=60.0)
    h.start(0.0)
    for k in range(health.FAILS_UNFIT):
        assert h.unfit_until == {}
        h.on_result('robot1', 'ABORTED', float(k), (1.0, 1.0, 0.0))
    h.on_heard('robot1', 6.0)
    assert h.update(6.0) == {'robot1': 'unfit'}
    h.on_heard('robot1', 66.0)
    assert h.update(66.0) == {}


def test_a_robot_boxed_in_by_teammates_works_again_when_one_of_them_leaves():
    """Gazebo run n7_clean_auto1 2026-12-23: robot3 stood between robots 2 and 4 in the start column."""
    column = {'robot2': (5.4, 0.0, 0.0), 'robot3': (4.5, 0.0, 0.0), 'robot4': (3.8, 0.0, 0.0), 'robot9': (20.0, 0.0, 0.0)}
    left = dict(column, robot2=(7.4, 0.2, 0.1))

    def fail(h, n, poses, t=10.0):
        for k in range(n):
            h.on_result('robot3', 'REJECTED', t + k, poses['robot3'], poses)
    h = health.TeamHealth(['robot2', 'robot3', 'robot4'])
    fail(h, 4, column)
    fail(h, 1, left, 20.0)                                          # the teammate left before the fifth failure
    assert 'robot3' not in h.unfit_until
    fail(h, 4, left, 21.0)
    assert 'robot3' in h.unfit_until, 'then it was not the teammate'
    h = health.TeamHealth(['robot2', 'robot3', 'robot4'])
    fail(h, 5, column)
    h.start(0.0)
    for r in h.names:
        h.on_heard(r, 20.0)
    assert h.update(20.0, column) == {'robot3': 'unfit'}
    assert h.update(20.5, dict(column, robot9=(25.0, 0.0, 0.0))) == {'robot3': 'unfit'}, 'a robot far away says nothing'
    assert h.update(21.0, left) == {}, 'the teammate left during the rest'


def test_failures_while_moving_or_with_a_success_between_are_normal():
    h = health.TeamHealth(['robot1'])
    for k in range(20):
        h.on_result('robot1', 'ABORTED', float(k), (0.4 * k, 0.0, 0.0))
    for k in range(20):
        h.on_result('robot1', 'SUCCEEDED' if k % 4 == 3 else 'REJECTED', float(k), (9.0, 0.0, 0.0))
    assert h.unfit_until == {}


def test_region_of_a_lost_robot_is_taken_over_by_the_nearest_finished_one():
    st = state()
    poses, k4 = everyone(st), st.working['robot4']
    st.unavailable = {'robot4'}
    st.done = {st.working['robot2'], st.working['robot5']}
    sw = st.update({}, poses, {k: 10.0 for k in range(st.n)})
    took = [s for s in sw if s.get('takes_over')]
    assert len(took) == 1 and took[0]['to'] == k4 and st.working[took[0]['robot']] == k4
    near = min(('robot2', 'robot5'), key=lambda r: st.distance(poses[r], k4))
    assert took[0]['robot'] == near
    assert not [s for s in st.update({}, poses, {}) if s.get('takes_over')]      # once is enough


@pytest.mark.parametrize('lost', ['robot1', 'robot4'])
def test_region_of_a_lost_robot_gets_somebody_when_all_may_help(lost):
    """The standard since 2026-12-22 night (help_mode share)."""
    st = state(help_mode=sd.DEFAULT_HELP_MODE)
    assert st.help_mode == 'share'
    poses, k = everyone(st), st.working[lost]
    st.unavailable = {lost}
    st.done = {st.working['robot2'], st.working['robot5']}
    for _ in range(6):                                            # the regions with nobody at all may come first
        st.update({}, poses, {j: 30.0 for j in range(st.n)})
        for r in ('robot2', 'robot5'):
            if st.working[r] is not None and st.working[r] != k:
                st.done.add(st.working[r])
    assert k in [st.working[r] for r in NAMES if r != lost]


def test_no_take_over_while_everybody_is_well():
    st = state()
    st.done = {st.working['robot2']}
    assert not [s for s in st.update({}, everyone(st), {k: 10.0 for k in range(st.n)}) if s.get('takes_over')]


def test_lost_leader_and_lost_helper_are_replaced():
    st = state()
    poses = everyone(st)
    lead_region = st.working['robot1']
    st.done = {k for r, k in st.working.items() if r != 'robot1'}
    st.unavailable = {'robot1'}
    un = {k: 10.0 for k in range(st.n)}
    for _ in range(3):
        st.update({}, poses, un)
    assert lead_region in [st.working[r] for r in NAMES if r != 'robot1']
    st = state()
    st.done = {k for r, k in st.working.items() if r != 'robot1'}
    st.update({}, poses, un)
    first = st.leader_helper
    st.unavailable = {first}
    st.update({}, poses, un)
    assert st.leader_helper not in (None, first)


def test_frozen_division_ends_the_start_up_and_keeps_every_region():
    plan = sd.DivisionPlan(COLUMN, 0, NAMES)
    plan.start(0.0)
    d = plan.to_json(1.0)
    assert d['measuring'] and d['startup']
    f = sd.freeze_division(d, 'robot1')
    assert not f['measuring'] and not f['startup'] and f['regions'] == d['regions']
    st = state(f)
    assert st.sector_of(*st.frame.xy(500.0, 1.0)) is not None                     # open ends: nothing is left out
    assert st.sector_of(*st.frame.xy(-500.0, -1.0)) is not None


def test_fallback_division_without_any_word_from_the_leader():
    poses = {n: p for n, p in zip(NAMES, COLUMN, strict=True) if n != 'robot1'}
    d = sd.fallback_division(poses, NAMES, 'robot2', 30.0)
    assert d['leader'] == 'robot2' and not d['measuring'] and len(d['regions']) >= 7
    with pytest.raises(ValueError):
        sd.fallback_division(poses, NAMES, 'robot1', 30.0)


def test_creep_without_room_ends_early_but_waits_for_a_leaving_teammate():
    c = measure.TrainCreep(direction=-1, keep_clear_m=1.5)
    t = 0.0
    while c.step(t, 0.0, 0.6) is not None:
        t += 0.1
        assert t < 20.0
    assert c.why == 'no_room' and t == pytest.approx(measure.NO_ROOM_S[-1], abs=0.3)
    c = measure.TrainCreep(direction=-1, margin_m=0.4)
    for k in range(300):                                      # the robot behind moves away slowly: keep waiting
        assert c.step(0.1 * k, 0.0, 0.1 + min(0.29, 0.002 * k)) == 0.0 or k > 100
        if k > 100:
            break
    assert c.why is None and math.isfinite(c.margin_m)


def test_robot_blocked_by_teammates_is_not_unfit():
    h = health.TeamHealth(['robot1'])
    for k in range(20):
        h.on_result('robot1', 'BLOCKED', float(k), (1.0, 1.0, 0.0))
    assert h.unfit_until == {}


def test_a_robot_whose_slam_never_placed_it_gets_no_goals():
    """n7_ware_v2 (Gazebo 2026-12-25): the SLAM of robot4 never took in a scan. It went on sending poses from its odometry and got 22 goals."""
    h = health.TeamHealth(['robot3', 'robot4'], lost_s=8.0)
    h.start(12.0)
    for t in range(0, 40):
        for r, slam in (('robot3', True), ('robot4', False)):
            h.on_heard(r, float(t))
            h.on_placed(r, slam, float(t), float(t))
    assert h.update(19.0) == {} and h.update(39.0) == {'robot4': 'no_map'}
    h.on_placed('robot4', True, 39.5, 39.5)
    assert h.update(39.6) == {}, 'back as soon as its SLAM places it'


def test_a_robot_whose_slam_stops_gets_no_goals():
    h = health.TeamHealth(['robot1'], lost_s=8.0)
    h.start(0.0)
    for t in range(0, 60):
        h.on_heard('robot1', float(t))
        h.on_placed('robot1', True, min(float(t), 30.0), float(t))             # tf2 goes on giving the last transform: only its stamp stands
    assert h.update(37.0) == {} and h.update(59.0) == {'robot1': 'no_map'}


def test_a_robot_that_creeps_between_refused_goals_is_taken_out():
    """The results of robot4 in n7_ware_v2, in their order: (t, result, x). It crept twice; the count of failures without moving never came to 5 before it."""
    h = health.TeamHealth(['robot4'])
    h.start(12.0)
    out = None
    goals = [(42.0, 'a', 0.5), (48.2, 'b', 0.5), (64.0, 'c', 1.2), (93.0, 'd', 3.9), (107.0, 'e', 3.2), (113.0, 'f', 2.5), (119.0, 'g', 1.8), (132.0, 'h', 1.1)]
    for t, _, x in goals:
        h.on_heard('robot4', t)
        assert not h.update(t), 'at most 7 refusals in a row for a robot that went on driving (55 recorded runs)'
        h.on_result('robot4', 'REJECTED', t, (x, 1.4), no_way=True)
        out = h.update(t)
    assert out == {'robot4': 'unfit'}
    h.on_heard('robot4', 300.0)
    assert h.update(300.0) == {}, 'tried again after its rest'
    h.on_result('robot4', 'REJECTED', 300.0, (1.1, 1.4), no_way=True)
    assert h.update(300.0) == {}



def test_a_deaf_slam_is_started_again_and_a_slow_one_is_not():
    """n7_ware_v2: six SLAM programs registered within 14 s, that of robot4 never."""
    import slam_watch
    names = [f'robot{i}' for i in range(1, 8)]
    w, asked = slam_watch.SlamWatch(names), []
    for t in range(80, 260):
        for i, r in enumerate(names):
            w.on_pose(r, r != 'robot4' and t >= 88 + 3 * i, float(t))         # the slowest of 98 recorded came 22 s after the first
        asked += [(t, r) for r in w.due(float(t))]
    assert [r for _, r in asked] == ['robot4'] * slam_watch.TRIES and asked[0][0] == 119
    assert w.given_up == {'robot4'}
    w = slam_watch.SlamWatch(['robot1'])
    for t in range(0, 55):
        w.on_pose('robot1', False, float(t))
        assert not w.due(float(t))
    w.on_pose('robot1', True, 55.0)
    assert not w.due(500.0), 'placed once: a later failure is for health.py'


def test_a_robot_whose_explorer_hangs_is_lost_though_its_pose_goes_on():
    """Another program sends the pose. Before, its claim was held for 180 s, again and again."""
    h = health.TeamHealth(['robot1', 'robot2'])
    h.start(0.0)
    for t in range(60):
        for r in h.names:
            h.on_heard(r, float(t))
            if r == 'robot1' or t < 20:
                h.on_spoke(r, float(t))
        now = h.update(float(t))
        assert now == ({'robot2': 'lost'} if t > 19 + health.QUIET_S else {})



@pytest.mark.parametrize('script', sorted(f[:-3] for f in os.listdir(os.path.join(HERE, '..', 'scripts')) if f.endswith('.py')))
def test_no_parameter_is_declared_twice(script):
    """rclpy refuses it and the node does not start; the offline simulator took it (allocator.py, found on 2026-12-25 before the Gazebo run)."""
    import ast
    with open(os.path.join(HERE, '..', 'scripts', script + '.py')) as fh:
        tree = ast.parse(fh.read())
    for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
        names = [c.args[0].value for c in ast.walk(cls) if isinstance(c, ast.Call) and c.args and isinstance(c.args[0], ast.Constant)
                 and (getattr(c.func, 'id', '') == 'd' or getattr(c.func, 'attr', '') == 'declare_parameter')]
        assert len(names) == len(set(names)), sorted(n for n in names if names.count(n) > 1)


@pytest.mark.parametrize('fails', ['robot', 'program'])
@pytest.mark.parametrize('sensor', ['lidar', 'd455_mast'])
def test_a_leader_that_fails_before_the_start_does_not_end_the_mission(tmp_path, sensor, fails):
    """Its last division had no regions, and that one became final: COMPLETED after 23 s with 29 % of the floor (camera), after 31 s with 87 % (laser
    scanner). With only division_leader.py dead nobody got a goal until the time limit. Robots with a camera also kept the regions, which they cannot
    work in."""
    fastsim = pytest.importorskip('fastsim')
    a = ['--world', 'hall:16x9:seed=1', '-n', '3', '--formation', 'column:1', '--strategy', 'sector_division', '--limit', '300', '--sensor', sensor]
    sim = fastsim.Sim(fastsim.parser().parse_args([*a, '--out', str(tmp_path), *(['--pictures'] if sensor != 'lidar' else [])]))
    publish, failed = sim.bus.publish, []

    def cut(topic, *args, **kw):
        if topic == '/team/start':
            failed.append(sim.bus.t)
            if fails == 'robot':
                sim.bus.dead.add('robot1')
        if topic != '/team/division' or not failed:
            publish(topic, *args, **kw)
    sim.bus.publish = cut
    out = sim.run()
    assert failed and sim.allocator.division_frozen
    assert out['result'] == 'COMPLETED' and out['coverage_pct'] > 98
    assert sim.allocator.cooperative == (sensor != 'lidar')
