"""Two robots in a narrow aisle. Gazebo run n7_ware2 2026-12-25: robot1 got a route along the south aisle (2.15 m wide) past the place where robot2 was going to
stand. Its reservation ended with the run-out, 0.6 m past the goal; robot2 stopped at the goal, robot1 drove up to it and stood there for the last 120 s."""
import importlib.util
import json
import math
import os
import sys
from types import SimpleNamespace

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import arrival  # noqa: E402
import interrobot as ir  # noqa: E402
import logic  # noqa: E402

GOAL2 = (14.72, -5.62, -0.88)
ROBOT2 = [(5.77, -1.98), (5.94, -3.01), (5.87, -4.08), (6.16, -5.04), (7.21, -5.18), (8.83, -5.25), (10.46, -5.3), (12.08, -5.34), (13.71, -5.38),
          (14.25, -5.43), GOAL2[:2]]                                                    # as driven (estimate.csv), 231.5 s until it stood at its goal
ROBOT1 = [(20.18, -2.88), (20.36, -3.39), (20.72, -3.79), (20.38, -4.25), (20.02, -4.65), (19.6, -4.98), (19.08, -5.12), (17.46, -5.17), (15.33, -5.16)]


def dense(way, step=0.05):
    """As close together as the planner's points; the reservation leaves points out, it never adds any."""
    out = [way[0]]
    for a, b in zip(way, way[1:]):                                                      # noqa: B905 (neighbours)
        n = max(1, round(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return out


@pytest.fixture(scope='module')
def ex():
    pytest.importorskip('rclpy')
    spec = importlib.util.spec_from_file_location('explorer_meeting', os.path.join(HERE, '..', 'scripts', 'explorer.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def asked_for(ex, monkeypatch, path, goal):
    """What the explorer asks the reservation for, and the path it follows then."""
    monkeypatch.setattr(ex, 'path_is_safe', lambda *a, **k: (True, None))
    turn = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(path, path[1:])] + [goal[2]]     # noqa: B905 (neighbours)

    def stamped(x, y, yaw):
        return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y), orientation=SimpleNamespace(z=math.sin(yaw / 2), w=math.cos(yaw / 2))))
    answer = SimpleNamespace(status=ex.GoalStatus.STATUS_SUCCEEDED,
                             result=SimpleNamespace(path=SimpleNamespace(poses=[stamped(*p, t) for p, t in zip(path, turn, strict=True)])))
    sent = []
    me = SimpleNamespace(future=SimpleNamespace(done=lambda: True, result=lambda: answer), goal_handle=object(), grid=None, clearance=None, path_clearance=0.28,
                         free_like=None, run_out=True, goal=goal, usable=lambda x, y: True, mates={}, use_reservation=True, ns='robot2', relaxed=None,
                         assignment={'id': 70}, stamped=stamped, set=lambda s: None,
                         route_req_pub=SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data))))
    ex.Explorer.step_plan(me, 0.0)
    return sent[0]['path'], me


def test_the_reservation_ends_where_the_robot_stops(ex, monkeypatch):
    path, me = asked_for(ex, monkeypatch, ROBOT2, GOAL2)
    assert math.dist(path[-1], GOAL2[:2]) < 0.02
    assert len(me.beyond) * arrival.STEP_M == pytest.approx(arrival.RUN_OUT_M), 'the follower still gets the run-out'


def test_the_two_robots_of_the_run_do_not_meet_in_the_aisle(ex, monkeypatch):
    book = ir.ReservationBook(ir.V_RES_SHARE * 0.45)
    book.grant('robot2', 70, ir.sample_path(asked_for(ex, monkeypatch, dense(ROBOT2), GOAL2)[0]), 231.5)
    for x, y in dense([*ROBOT2[:7], (12.17, -5.34)]):                                   # robot2's way until robot1 asked, 259.5 s
        book.res['robot2'].advance((x, y, 0.0))
    c = book.conflict('robot1', ir.sample_path(dense(ROBOT1)), 259.5, {})                # the part it really drove is enough
    assert c is not None and c['with'] == 'robot2'


@pytest.mark.parametrize('way_max, drives', [(None, True), (30.0, True), (12.0, False)])
def test_a_robot_gives_a_job_back_when_its_real_way_is_too_long(ex, monkeypatch, way_max, drives):
    """n7_ware_v3 (Gazebo 2026-12-26): robot6 knew before it drove that its way was 22.1 m, the allocator had counted 10.3 m."""
    monkeypatch.setattr(ex, 'path_is_safe', lambda *a, **k: (True, None))
    path = [SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y), orientation=SimpleNamespace(z=0.0, w=1.0))) for x, y in dense(ROBOT1)]
    answer = SimpleNamespace(status=ex.GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(path=SimpleNamespace(poses=path)))
    routes, results, states = [], [], []
    me = SimpleNamespace(future=SimpleNamespace(done=lambda: True, result=lambda: answer), goal_handle=object(), grid=None, clearance=None, path_clearance=0.28,
                         free_like=None, run_out=False, goal=(*ROBOT1[-1], 0.0), usable=lambda x, y: True, mates={}, use_reservation=True, ns='robot1',
                         relaxed=None, assignment={'id': 88, **({} if way_max is None else {'way_max': way_max})}, stamped=None, set=states.append,
                         finish=states.append, record=lambda *a: None, refusals=2, route_req_pub=SimpleNamespace(publish=lambda m: routes.append(m.data)),
                         send_result=lambda result, why, **more: results.append((result, more)))
    way = sum(math.dist(p, q) for p, q in zip(ROBOT1, ROBOT1[1:]))                       # noqa: B905 (neighbours)
    way_is = pytest.approx(way, abs=0.2)
    if way_max == 12.0:
        me.assignment['way_max'] = way - 1.0
    ex.Explorer.step_plan(me, 0.0)
    assert bool(routes) == drives and states == (['RESERVE'] if drives else ['IDLE'])
    assert results == ([] if drives else [('DECLINED', {'way_m': way_is})]) and (drives or me.refusals == 0)


@pytest.mark.parametrize('far, room, want', [(False, 3.0, None), (True, 3.0, 3.0), (True, 0.4, None)])
def test_asked_a_second_time_a_robot_backs_out_as_far_as_its_map_is_free(ex, monkeypatch, far, room, want):
    monkeypatch.setattr(ex, 'free_in_map', lambda *a: room)
    asked = []
    me = SimpleNamespace(pose=lambda: (0.0, 0.0, 0.0), boot_from=None, scan=None, state='NUDGE', since=0.0, nudge_dir=1, far_nudge=None, clearance=object(),
                         grid=SimpleNamespace(res=0.05, ox=0.0, oy=0.0), path_clearance=0.28, assignment={'kind': 'nudge', 'direction': -1, 'far': far},
                         creep_limit=lambda length, way, now: asked.append((length, way)))
    ex.Explorer.step_creep(me, 0.0)
    assert me.far_nudge == want and asked == [(want or ex.NUDGE_M, -1)]
    assert logic.BACK_OUT_M == 3.0
