"""strategy:=sector (langrobot_mapscale.sectors): sector of a point, robot -> sector mapping for 2 and 7 robots in the
catalogue 'circle' formation (radius 1.2 m), and no frontier outside a robot's own sector unless it was switched to
help another sector."""
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import sectors  # noqa: E402

NAMES7 = [f'robot{i}' for i in range(1, 8)]
R = 1.2


def circle_slots(n_ring=7, r=R):
    """langrobot_formation formation_catalog._circle: leader (slot 0) at the front of the ring, x forward, y left."""
    return [(-r * (1 - math.cos(2 * math.pi * k / n_ring)), r * math.sin(2 * math.pi * k / n_ring)) for k in range(n_ring)]


def placed(slots, cx, cy, heading):
    sx = sum(s[0] for s in slots) / len(slots)
    sy = sum(s[1] for s in slots) / len(slots)
    c, s = math.cos(heading), math.sin(heading)
    return [(cx + c * (x - sx) - s * (y - sy), cy + s * (x - sx) + c * (y - sy), heading) for x, y in slots]


@pytest.mark.parametrize('heading', [0.0, 1.0, -2.5])
def test_sector_of_points_around_the_formation(heading):
    frame = (3.0, -2.0, heading)
    n = 7
    for k, c in enumerate(sectors.sector_centres(n)):
        for off in (-0.4, 0.0, 0.4):           # well inside the 51.4 deg wide sector
            for dist in (0.5, 5.0, 40.0):      # unbounded: any distance
                a = heading + c + off * math.radians(25)
                assert sectors.sector_index(3.0 + dist * math.cos(a), -2.0 + dist * math.sin(a), frame, n) == k
    assert sectors.sector_index(3.0, -2.0, frame, n) == 0


def test_seven_robot_circle_maps_slots_to_their_named_sectors():
    poses = placed(circle_slots(), 5.0, 4.0, math.pi / 2)
    p = sectors.plan(poses, 0, NAMES7)
    by_robot = {s['robot']: s['name'] for s in p['sectors']}
    # ring order of the catalogue: 0 front, 1 front-left, 2 left, 3 back-left, 4 back-right, 5 right, 6 front-right
    assert by_robot == {'robot1': 'FRONT', 'robot2': 'FRONT-LEFT', 'robot3': 'LEFT', 'robot4': 'BACK-LEFT',
                        'robot5': 'BACK-RIGHT', 'robot6': 'RIGHT', 'robot7': 'FRONT-RIGHT'}
    assert sorted(p['robot_sector'].values()) == list(range(7))
    assert p['leader'] == 'robot1'


def test_two_robots_leader_front_half_follower_back_half():
    poses = placed(circle_slots()[:2], 0.0, 0.0, 0.3)
    p = sectors.plan(poses, 0, NAMES7[:2])
    assert {s['robot']: s['name'] for s in p['sectors']} == {'robot1': 'FRONT', 'robot2': 'BACK'}
    assert [abs(s['to_deg'] - s['from_deg']) % 360 for s in p['sectors']] == [180.0, 180.0]


def test_the_leader_slot_is_a_parameter_not_a_name():
    poses = placed(circle_slots(), 0.0, 0.0, 0.0)
    rotated = poses[3:] + poses[:3]            # the leader's slot is now robot5
    p = sectors.plan(rotated, 4, NAMES7)
    assert p['leader'] == 'robot5' and p['robot_sector']['robot5'] == 0


def test_no_frontier_outside_own_sector_unless_helping():
    poses = placed(circle_slots(), 0.0, 0.0, 0.0)
    st = sectors.SectorState(sectors.plan(poses, 0, NAMES7), done_ticks=2, mode='help')
    pts = [(10 * math.cos(c), 10 * math.sin(c)) for c in sectors.sector_centres(7)]
    for robot, s in st.working.items():
        assert st.allowed(robot, pts) == [s]
    # robot1's front sector has nothing reachable for 2 ticks: it is switched to the nearest unfinished sector
    st.update({0: False}, {'robot1': poses[0]})
    assert st.update({0: False}, {'robot1': poses[0]}) == [{'robot': 'robot1', 'from': 0, 'to': 1, 'why': 'sector 0 done'}]
    assert st.allowed('robot1', pts) == [1]                     # helping: frontiers of sector 1 only
    stop = sectors.SectorState(sectors.plan(poses, 0, NAMES7), done_ticks=2, mode='stop')
    stop.update({0: False}, {})
    assert stop.update({0: False}, {}) == [] and stop.allowed('robot1', pts) == [0]


def test_a_reachable_frontier_resets_the_count():
    poses = placed(circle_slots(), 0.0, 0.0, 0.0)
    st = sectors.SectorState(sectors.plan(poses, 0, NAMES7), done_ticks=3)
    for ok in (False, False, True, False, False):
        assert st.update({2: ok}, {}) == []
    assert 2 not in st.done


def test_vectorised_sector_indices_match_the_scalar_rule():
    import numpy as np
    frame = (1.5, -0.5, 2.2)
    rng = np.random.default_rng(0)
    pts = rng.uniform(-20, 20, size=(500, 2))
    for n in (2, 7):
        vec = sectors.sector_indices(pts[:, 0], pts[:, 1], frame, n)
        assert list(vec) == [sectors.sector_index(x, y, frame, n) for x, y in pts]


def _column_state(mode='help', ticks=2):
    poses = [[18.6, 9.0, 0.0], [15.9, 9.0, 0.0]]          # config/start_layouts.yaml warehouse formation, n=2
    return sectors.SectorState(sectors.plan(poses, 0, ['robot1', 'robot2']), ticks, mode)


def test_allocator_filter_keeps_only_own_sector_and_marks_reach():
    st = _column_state()
    cx = st.frame[0]
    centroids = [(cx + 5, 9.0), (cx - 5, 9.0), (cx + 3, 10.0)]   # front, back, front
    gains, ranked = [1.0, 1.0, 0.01], {0: 'r', 1: 'r', 2: 'r'}
    reach = {}
    assert st.filter('robot1', centroids, gains, ranked, [0, 1, 2], 0.5, reach) == [0, 2]
    assert st.filter('robot2', centroids, gains, ranked, [0, 1, 2], 0.5, reach) == [1]
    assert reach == {0: True, 1: True}
    reach = {}
    st.filter('robot1', centroids, gains, {2: 'r'}, [2], 0.5, reach)   # only a too-small frontier is reachable
    assert reach == {0: False}


def test_help_switch_after_done_ticks_and_stop_mode_stays():
    for mode, expect in (('help', 1), ('stop', 0)):
        st = _column_state(mode, ticks=2)
        poses = {'robot1': (st.frame[0] + 1, 9.0), 'robot2': (st.frame[0] - 1, 9.0)}
        assert st.update({0: False, 1: True}, poses) == []
        sw = st.update({0: False, 1: True}, poses)
        assert len(sw) == expect
        if mode == 'help':
            assert sw[0]['robot'] == 'robot1' and sw[0]['from'] == 0 and sw[0]['to'] == 1
            assert st.working['robot1'] == 1
        else:
            assert st.working['robot1'] == 0
