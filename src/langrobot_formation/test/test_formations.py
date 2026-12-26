"""Offline tests: formation geometry, validation, assignment and the transition state machine."""
import math

import numpy as np
import pytest

from langrobot_formation.formation_geometry import (LATERAL, MIN_CENTRE_DISTANCE, REGISTRY, FormationError, assign,
                                                    build, formation, reorder_conflicts, segment_clearance)
from langrobot_formation.formation_logic import (ACTIVE, ALIGNING, FAILED, SAFE_STOP, TRANSITIONING, VERIFICATION,
                                                 FormationTransition, Observation)

COLUMN = {r: (0.8 * (r - 1), 0.0) for r in range(1, 8)}


@pytest.mark.parametrize('number, name', [(0, 'column'), (1, 'grid'), (2, 'circle'), (3, 'two_teams'),
                                          (4, 'three_abreast')])
def test_every_numeric_command_builds_seven_safe_slots(number, name):
    s = build(number)
    assert s.name == name and len(s.slots) == 7
    assert (s.slots[0].s, s.slots[0].d) == (0.0, 0.0)
    assert s.min_distance >= MIN_CENTRE_DISTANCE and all(q.s >= -1e-9 for q in s.slots)


@pytest.mark.parametrize('number', [5, 9, 255, -1])
def test_unknown_numbers_are_rejected(number):
    with pytest.raises(FormationError, match='unknown formation'):
        build(number)


@pytest.mark.parametrize('number, params, why', [
    (0, {'spacing': 0.4}, 'spacing'), (0, {'spacing': math.nan}, 'spacing'), (0, {'spacing': math.inf}, 'spacing'),
    (0, {'radius': 0.9}, 'does not use'), (1, {'rows': 3, 'cols': 2}, 'holds only'),
    (1, {'rows': 2, 'cols': 4}, 'wide'), (1, {'lateral_spacing': 0.5}, 'lateral_spacing'),
    (2, {'radius': 0.6}, 'radius'), (2, {'radius': 2.0}, 'radius'), (3, {'team_distance': 9.0}, 'team_distance'),
    (3, {'team_axis': 7}, 'team_axis'), (3, {'team_axis': LATERAL, 'team_distance': 1.5}, 'team_distance'),
    (4, {'lateral_spacing': -0.75}, 'lateral_spacing'), (3, {'team_distance': 3.0, 'spacing': 1.2}, 'behind'),
])
def test_invalid_parameters_are_rejected(number, params, why):
    with pytest.raises(FormationError, match=why):
        build(number, params)


def test_grid_geometry():
    g = build(1)
    assert np.allclose([(q.s, q.d) for q in g.slots],
                       [(0, 0), (0, -0.75), (0.8, 0), (0.8, -0.75), (1.6, 0), (1.6, -0.75), (2.4, 0)])
    three = build(1, {'rows': 3, 'cols': 3})
    assert three.width == pytest.approx(1.5) and {q.d for q in three.slots} == {0.75, 0.0, -0.75}


def test_circle_geometry():
    c = build(2)
    centre = (0.9, 0.0)
    assert all(math.dist((q.s, q.d), centre) == pytest.approx(0.9) for q in c.slots)
    assert c.min_distance == pytest.approx(2 * 0.9 * math.sin(math.pi / 7))
    mid = build(2, {'center_robot': True, 'radius': 0.8})
    assert (mid.slots[-1].s, mid.slots[-1].d) == pytest.approx((0.8, 0.0))


def test_two_teams_partition_is_fixed_by_id():
    s = build(3)
    a = assign(s, COLUMN)
    assert {r for r, k in a.items() if s.slots[k].team == 'A'} == {1, 2, 3}
    assert {r for r, k in a.items() if s.slots[k].team == 'B'} == {4, 5, 6, 7}
    assert s.slots[a[4]].s - s.slots[a[3]].s == pytest.approx(1.6)


def test_three_abreast_geometry_and_limits():
    s = build(4)
    rows = sorted({q.s for q in s.slots})
    assert [sum(q.s == r for q in s.slots) for r in rows] == [3, 3, 1]
    assert s.min_leader_radius == pytest.approx(1.5) and s.leader_speed_cap < 0.35


def test_assignment_is_deterministic_and_independent_of_input_order():
    for n in range(5):
        a = assign(build(n), COLUMN)
        b = assign(build(n), dict(reversed(list(COLUMN.items()))))
        assert a == b and sorted(a.values()) == list(range(7)) and a[1] == 0


def test_assignment_keeps_longitudinal_order():
    for n in range(5):
        s = build(n)
        a = assign(s, COLUMN)
        target = {r: (s.slots[k].s, s.slots[k].d) for r, k in a.items()}
        assert not reorder_conflicts(COLUMN, target), s.name


def test_longitudinal_transitions_never_close_up_too_far():
    s = build(3)
    a = assign(s, COLUMN)
    assert segment_clearance(COLUMN, {r: (s.slots[k].s, s.slots[k].d) for r, k in a.items()}) >= 0.8 - 1e-9


def test_new_formations_register_without_touching_the_rest():
    from langrobot_formation.formation_geometry import Slot
    formation(42, 'test_line')(lambda p: ([Slot(0.9 * k, 0.0) for k in range(7)], {}))
    try:
        assert build(42).name == 'test_line'
        with pytest.raises(FormationError, match='twice'):
            formation(42, 'again')(lambda p: None)
    finally:
        del REGISTRY[42]


# ------------------------------------------------------------ transition state machine
class World:
    """Ideal followers: they follow their offsets at once unless blocked; the leader drives on command."""

    def __init__(self, f):
        self.f, self.travel, self.todo, self.t = f, 0.0, 0.0, 0.0
        self.run, self.ready, self.history, self.blocked = True, '', 6.0, set()
        self.actual = {r: o[0] for r, o in f.offsets.items()}
        self.trace = []

    def obs(self):
        speeds = {r: (0.3 if r == 1 and self.todo > 0 else 0.0) for r in self.f.ids}
        errors = {r: (self.f.offsets[r][0] - self.actual[r], 0.0) for r in self.f.ids[1:]}
        return Observation(self.run, self.ready, self.travel, speeds, errors, self.history)

    def command(self, n, params=None):
        ok, why = self.f.command(n, params, self.obs())
        if ok:
            self.todo = self.f.leader_goal()
        return ok, why

    def step(self, dur, dt=0.1):
        for _ in range(int(dur / dt)):
            self.t += dt
            if self.run and self.todo > 0:
                step = min(0.3 * dt, self.todo)
                self.travel += step
                self.todo -= step
                for r in self.f.ids[1:]:
                    self.actual[r] += step      # a standing follower falls behind as the leader drives
            if self.run:
                for r in self.f.ids[1:]:
                    gap = self.actual[r] - self.f.offsets[r][0]
                    if r not in self.blocked and gap > 0:
                        self.actual[r] -= min(gap, 0.45 * dt)   # forward only
            self.f.update(self.obs(), self.t)
            if not self.trace or self.trace[-1] != self.f.state:
                self.trace.append(self.f.state)


def new():
    f = FormationTransition()
    return f, World(f)


def test_full_transition_to_two_teams_and_back():
    f, w = new()
    ok, why = w.command(3)
    assert ok, why
    assert f.leader_goal() == pytest.approx(0.8 + 0.6)       # team B moves 0.8 m further back
    w.step(60)
    assert f.state == ACTIVE and f.current == 3 and f.offsets[4][0] == pytest.approx(3.2)
    assert w.trace == ['VALIDATING', 'PLANNING', TRANSITIONING, ALIGNING, VERIFICATION, ACTIVE]
    ok, why = w.command(0)
    assert ok and f.leader_goal() == 0.0, why                # closing up needs no leader motion
    w.step(60)
    assert f.state == ACTIVE and f.current == 0 and f.offsets[7][0] == pytest.approx(4.8)


def test_larger_distances_apply_at_once_smaller_ones_are_ramped():
    f, w = new()
    w.command(0, {'spacing': 1.0})
    w.step(0.4)
    assert f.state in (TRANSITIONING, ALIGNING) and f.offsets[7][0] == pytest.approx(6.0)   # nothing to ramp
    w.step(80)
    assert f.state == ACTIVE
    w.command(0)
    w.step(1.0)
    assert 5.8 < f.offsets[7][0] < 6.0                       # ramping down at 0.12 m/s
    w.step(80)
    assert f.state == ACTIVE and f.offsets[7][0] == pytest.approx(4.8)


def test_transition_fails_if_the_leader_does_not_open_the_room():
    f, w = new()
    w.command(3)
    w.todo = 0.0
    w.step(200)
    assert f.state == FAILED and f.hold_request


@pytest.mark.parametrize('number', [1, 2, 4])
def test_side_lane_formations_are_refused_for_motion(number):
    f, w = new()
    ok, why = w.command(number)
    assert not ok and 'side lanes' in why and f.state == ACTIVE and f.current == 0
    assert f.offsets == {r: (pytest.approx(0.8 * (r - 1)), 0.0) for r in f.ids}


def test_commands_are_refused_when_not_ready_or_stopped_or_without_history():
    f, w = new()
    w.ready = 'not healthy: follower_2'
    assert w.command(3) == (False, 'not healthy: follower_2')
    w.ready, w.run = '', False
    assert not w.command(3)[0]
    w.run, w.history = True, 3.0
    assert 'leader path' in w.command(3)[1]
    w.history = 6.0
    assert w.command(3)[0] and 'already running' in w.command(0)[1]


def test_blocked_robot_fails_the_transition_and_requests_a_hold():
    f, w = new()
    w.command(3)
    w.blocked = {5}
    w.step(200)
    assert f.state == FAILED and '5' in f.reason and f.hold_request and f.current == 0


@pytest.mark.parametrize('reason', ['E-stop', 'communication loss', 'localisation loss'])
def test_swarm_stop_during_transition_freezes_and_needs_a_new_command(reason):
    f, w = new()
    w.command(3)
    w.step(4)
    w.run = False                                            # fleet monitor stops the swarm (any cause)
    w.step(1)
    assert f.state == SAFE_STOP
    frozen = dict(f.offsets)
    w.step(20)
    assert f.offsets == frozen
    w.run, w.todo = True, 0.0                                # operator resume; the goal was cancelled
    w.step(20)
    assert f.state == FAILED and f.offsets == frozen
    ok, why = w.command(3)
    assert ok, why
    w.step(80)
    assert f.state == ACTIVE and f.current == 3


def test_corridor_check_treats_unknown_as_not_free():
    pytest.importorskip('rclpy')
    from langrobot_formation.formation_manager import straight_corridor_clear
    grid = np.zeros((100, 200), dtype=np.int16)
    args = (0.05, (-1.0, -2.5), 0.0, 0.0, 0.0, 3.0, 0.25)
    assert straight_corridor_clear(grid, *args)
    g = grid.copy()
    g[50, 60] = 100                               # occupied cell blocks
    assert not straight_corridor_clear(g, *args)
    g = grid.copy()
    g[50:52, 60:62] = -1                          # an unknown area blocks (a single hole: B-29 tests)
    assert not straight_corridor_clear(g, *args)
    assert not straight_corridor_clear(grid, 0.05, (-1.0, -2.5), 0.0, 0.0, 0.0, 20.0, 0.25)


def test_cli_rejects_non_numbers():
    pytest.importorskip('rclpy')
    from langrobot_formation.formation_cli import parse
    assert parse(['4']).formation == '4' and parse(['status']).formation == 'status'
    for bad in (['column'], ['-1'], ['300']):
        with pytest.raises(SystemExit):
            parse(bad)


def test_the_tests_never_meet_a_running_simulation():
    """conftest.py: a run uses domain 0. On 2026-12-26 these tests held the swarm of a simulation that was running."""
    import os
    assert os.environ.get('ROS_DOMAIN_ID', '0') != '0' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'


def test_manager_rejects_when_stopped_unhealthy_or_without_controllers():
    """Node-level: the service refuses motion unless every precondition holds (no Gazebo)."""
    rclpy = pytest.importorskip('rclpy')
    import json
    import os
    from std_msgs.msg import String
    from langrobot_msgs.srv import SetFormation
    from langrobot_formation.formation_manager import FormationManager
    reg = os.path.join(os.path.dirname(__file__), '..', '..', 'langrobot_bringup', 'config', 'robots.yaml')
    rclpy.init(args=['--ros-args', '-p', f'registry_file:={reg}'])
    n = FormationManager()
    try:
        def ask(**kw):
            r = n._on_command(SetFormation.Request(formation_id=3, **kw), SetFormation.Response())
            return r.accepted, r.reason
        ok, why = ask()
        assert not ok and 'swarm is stopped' in why
        n._on_safety(String(data='RUN|a|1|'))
        assert ask()[1] == 'no fleet status'
        robots = {f'follower_{i}': {'state': 'HEALTHY'} for i in range(1, 7)}
        robots['leader'] = {'state': 'HEALTHY'}
        robots['follower_3'] = {'state': 'LOCALISATION_INVALID'}
        n._on_fleet(String(data=json.dumps({'robots': robots, 'formation': {'state': 'INTACT'}})))
        assert 'follower_3 LOCALISATION_INVALID' in ask()[1]
        robots['follower_3'] = {'state': 'HEALTHY'}
        n._on_fleet(String(data=json.dumps({'robots': robots, 'formation': {'state': 'INTACT'}})))
        assert 'navigation' in ask()[1]                      # no bt_navigator subscribed to goal_pose
        ok, why = ask(dry_run=True)
        assert ok and 'valid' in why                         # dry run never needs the robots
        assert n.fsm.state == 'FORMATION_ACTIVE' and n.fsm.current == 0
        assert not n.get_publishers_info_by_topic('/leader/cmd_vel_stamped')
        assert not any(t.endswith('cmd_vel_stamped') or t.endswith('cmd_vel_nominal')
                       for t, _ in n.get_topic_names_and_types() if n.count_publishers(t) and
                       any(i.node_name == 'formation_manager' for i in n.get_publishers_info_by_topic(t)))
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_manager_starts_from_the_launched_slots_not_a_default_column():
    """B-12: with spacing 2.0 (or a double column) the manager used to publish 0.8 m column offsets."""
    rclpy = pytest.importorskip('rclpy')
    import os
    from langrobot_formation.formation_manager import FormationManager
    reg = os.path.join(os.path.dirname(__file__), '..', '..', 'langrobot_bringup', 'config', 'robots.yaml')
    rclpy.init(args=['--ros-args', '-p', f'registry_file:={reg}',
                     '-p', 'initial_path_offsets:=[0.8, 0.8, 1.6, 1.6, 2.4, 2.4]',
                     '-p', 'initial_lateral_offsets:=[0.3, -0.3, 0.3, -0.3, 0.3, -0.3]'])
    n = FormationManager()
    try:
        assert n.fsm.offsets[2] == (0.8, 0.3) and n.fsm.offsets[7] == (2.4, -0.3)
        assert n.fsm.slots[1] == 0 and sorted(n.fsm.slots.values()) == list(range(7))
        ok, why = n.fsm.command(3, {}, Observation(True))
        assert not ok and 'side lanes' in why                   # a double column cannot transition yet
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_corridor_ignores_the_unobserved_cells_under_the_leader():
    """B-24: the leader's own cells are never mapped by its LiDAR; they must not block the check."""
    pytest.importorskip('rclpy')
    from langrobot_formation.formation_manager import first_blocked_cell, straight_corridor_clear
    grid = np.zeros((100, 200), dtype=np.int16)
    grid[45:55, 18:26] = -1                       # unknown blob around the leader at (0, 0)
    args = (0.05, (-1.0, -2.5), 0.0, 0.0, 0.0, 3.0, 0.25)
    assert straight_corridor_clear(grid, *args)
    grid[50:52, 40:42] = -1                       # an unknown area 1 m ahead still blocks
    assert not straight_corridor_clear(grid, *args)
    x, y, v = first_blocked_cell(grid, *args)
    assert v == -1 and x == pytest.approx(1.0, abs=0.06)


# ---- B-29: single map holes (SLAM speckle) inside observed free space --------------------------------
RES, ORIGIN = 0.05, (-1.0, -2.5)
LX, LY = 0.025, 0.025                             # leader on a cell centre: samples hit cell centres


def _cell(x, y):
    return int((y - ORIGIN[1]) / RES), int((x - ORIGIN[0]) / RES)


def _corridor(grid, length):
    from langrobot_formation.formation_manager import first_blocked_cell
    return first_blocked_cell(grid, RES, ORIGIN, LX, LY, 0.0, length, 0.25)


def test_corridor_accepts_isolated_holes_inside_observed_free_space():
    """B-29 (Gazebo G13_form_basic / form_blocked, diagnostic G13_diag_corridor): SLAM leaves single unknown
    cells between sparse rays; one such cell refused every formation change."""
    pytest.importorskip('rclpy')
    grid = np.zeros((100, 200), dtype=np.int16)
    for s, w in ((1.05, 0.15), (1.25, -0.10), (1.45, 0.05), (1.75, -0.20), (1.85, 0.25)):
        grid[_cell(LX + s, LY + w)] = -1
    assert _corridor(grid, 2.0) is None


def test_corridor_still_refuses_unknown_areas_obstacles_and_the_map_edge():
    pytest.importorskip('rclpy')
    from langrobot_formation.formation_manager import isolated_unknown
    base = np.zeros((100, 200), dtype=np.int16)
    hole = _cell(LX + 1.0, LY + 0.1)
    # two adjacent unknown cells (side by side, one behind the other, diagonal)
    for d in ((0, 1), (1, 0), (1, 1)):
        g = base.copy()
        g[hole] = -1
        g[hole[0] + d[0], hole[1] + d[1]] = -1
        bad = _corridor(g, 2.0)
        assert bad is not None and bad[2] == -1
    # a hole with an occupied cell within the robot half-width (0.25 m), even outside the corridor
    g = base.copy()
    g[hole] = -1
    g[_cell(LX + 1.0, LY + 0.30)] = 100           # 0.2 m from the hole, outside the 0.25 m corridor
    assert _corridor(g, 2.0) is not None
    g[_cell(LX + 1.0, LY + 0.30)] = 0
    g[_cell(LX + 1.0, LY + 0.45)] = 100           # 0.35 m from the hole: does not refuse it
    assert _corridor(g, 2.0) is None
    # an occupied cell in the corridor always refuses
    g = base.copy()
    g[_cell(LX + 1.2, LY)] = 100
    assert _corridor(g, 2.0)[2] == 100
    # holes at the map edge are never accepted (neighbourhood not observable)
    assert not isolated_unknown(base, 0, 50, 5) and not isolated_unknown(base, 50, 197, 5)
    g = base.copy()
    g[50, 50] = -1
    assert isolated_unknown(g, 50, 50, 5)


def test_corridor_with_the_speckle_measured_in_gazebo():
    """Pattern from G13_diag_corridor (rows every 0.1 m, lateral -0.35..+0.35 every 0.05 m): isolated holes
    up to 1.85 m are accepted; at 1.95 m two adjacent unknown cells (-0.30 / -0.25 m) still refuse."""
    pytest.importorskip('rclpy')
    rows = {0.35: '..............?', 0.45: '.............?.', 0.55: '..............?', 0.65: '..............?',
            0.75: '..............?', 1.05: '..........?....', 1.25: '.....?.........', 1.35: '?....?.........',
            1.45: '?..?....?....?.', 1.55: '?.......?....?.', 1.65: '.....?......?..', 1.75: '.?...?.....?...',
            1.85: '..?..?........?', 1.95: '.??..?.....?..?'}
    grid = np.zeros((100, 200), dtype=np.int16)
    for s, line in rows.items():
        for i, ch in enumerate(line):
            if ch == '?':
                grid[_cell(LX + s, LY - 0.35 + 0.05 * i)] = -1
    assert _corridor(grid, 1.9) is None           # e.g. formation 3 (1.4 m + 0.2 m) is accepted
    bad = _corridor(grid, 2.0)
    assert bad is not None and bad[2] == -1 and bad[0] == pytest.approx(LX + 1.95, abs=0.03)
