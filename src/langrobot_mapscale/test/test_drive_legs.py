"""scripts/explorer.py between the legs of a path: go on, plan again when the robot is not where the leg should end, look twice at most. No ROS running."""
import importlib.util
import math
import os
import sys
from types import SimpleNamespace

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
pytest.importorskip('rclpy')
from arrival import Arrival  # noqa: E402

SPEC = importlib.util.spec_from_file_location('explorer_node', os.path.join(HERE, '..', 'scripts', 'explorer.py'))
ex = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ex)
OK, ABORTED = ex.GoalStatus.STATUS_SUCCEEDED, ex.GoalStatus.STATUS_ABORTED


class Robot:
    """The parts of Explorer that step_drive uses; what it decides is written to `did`."""
    step_drive, fits, there_already, note_leg_end = ex.Explorer.step_drive, ex.Explorer.fits, ex.Explorer.there_already, ex.Explorer.note_leg_end

    def __init__(self, pose, goal, legs=0, status=OK, replans=0, gear=True, reached=False, arrived='line'):
        self.my, self.did, self.replans, self.reverse_gear, self.reached = pose, [], replans, gear, reached
        self.arrival, self.legs = Arrival(goal, [(0.0, 0.0), goal[:2]], True), [(1, [])] * legs
        self.entry = {'arrived': arrived} if arrived else {}
        self.future = SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(status=status))
        self.goal_handle, self.mates, self.drive_from, self.stuck_aborts, self.refusals, self.state = object(), {}, (0.0, 0.0, 0.0), 0, 0, 'DRIVE'
        self.arrived_s = 1.0

    def pose(self):
        return self.my

    def drive_leg(self):
        self.did.append('leg')

    def again(self):
        self.did.append('again')

    def record(self, result, why=''):
        self.did.append(result)

    def send_result(self, result, why=''):
        self.did.append('sent ' + result)

    def finish(self, state):
        self.did.append(state)


def at(off=0.0, deg=0.0):
    return (2.0 + off, 0.0, math.radians(deg))


GOAL = (2.0, 0.0, 0.0)


@pytest.mark.parametrize('pose, replans, want', [(at(0.1, 10), 0, 'leg'), (at(0.4, 0), 0, 'again'), (at(0.0, -71), 0, 'again'), (at(0.4, 0), 2, 'leg')])
def test_between_two_legs(pose, replans, want):
    """hall_test 2026-12-23: 71 degrees off at the end of a half turn, and it went on with the next leg."""
    r = Robot(pose, GOAL, legs=1, replans=replans)
    r.step_drive(0.0)
    assert r.did == [want] and 'arrived' not in r.entry


def test_nav2_may_end_a_leg_too():
    r = Robot(at(0.02), GOAL, legs=1, arrived=None)
    r.step_drive(0.0)
    assert r.did == ['leg']


DONE = ['SUCCEEDED', 'sent SUCCEEDED', 'SETTLE']


@pytest.mark.parametrize('pose, legs, want', [(at(-0.2), 1, ['leg']), (at(-0.8), 1, ['again']), (at(-0.4), 0, DONE), (at(-0.8), 0, ['again'])])
def test_a_drive_backward_that_was_ended_early(pose, legs, want):
    r = Robot(pose, GOAL, legs=legs, arrived='close_behind')
    r.entry['legs'] = [[1, 1.0], [-1, 1.0]]
    r.step_drive(0.0)
    assert r.did == want


def test_where_a_leg_ended_is_written_down():
    r = Robot((2.0, 0.3, math.radians(100)), (2.0, 0.0, math.radians(90)))
    r.step_drive(0.0)
    assert r.entry['leg_ends'] == [[0.3, 0.0, 10.0, 'line']]


@pytest.mark.parametrize('kw, want', [({}, ['again']), (dict(replans=1), DONE), (dict(gear=False), DONE)])
def test_a_robot_that_looks_past_its_goal_turns_once(kw, want):
    r = Robot(at(0.1, 47), GOAL, **kw)
    r.step_drive(0.0)
    assert r.did == want


def test_the_second_try_may_fail_the_robot_was_there():
    r = Robot(at(0.1, 47), GOAL, status=ABORTED, replans=1, reached=True, arrived=None)
    r.step_drive(0.0)
    assert r.did == ['SUCCEEDED', 'sent SUCCEEDED', 'SETTLE']
    r = Robot(at(0.1, 47), GOAL, reached=True)
    assert r.there_already('no Nav2 path') and r.did == ['SUCCEEDED', 'sent SUCCEEDED', 'IDLE']
    assert not Robot(at(), GOAL).there_already('no Nav2 path')


def test_an_aborted_leg_is_not_continued():
    r = Robot(at(-1.0), GOAL, legs=2, status=ABORTED, arrived=None)
    r.step_drive(0.0)
    assert r.did[0] == 'ABORTED'


def test_stuck_in_a_path_with_a_change_of_direction_plans_again():
    """n7_pictures_front4 2026-12-23, robot7 goal 11: to and fro at the change of direction until Nav2 gave up."""
    r = Robot(at(-1.0), GOAL, status=ABORTED, arrived=None)
    r.entry['legs'] = [[1, 1.58], [-1, 0.58]]
    r.step_drive(0.0)
    assert r.did == ['again']
    r = Robot(at(-1.0), GOAL, status=ABORTED, arrived=None, replans=2)
    r.entry['legs'] = [[1, 1.58], [-1, 0.58]]
    r.step_drive(0.0)
    assert r.did[0] == 'ABORTED'


def test_standing_beside_the_goal_ends_it():
    a = Arrival(GOAL, [(0.0, 0.0), (2.0, 0.0)], True)
    how = [a.step((k * 0.1, 0.45, 0.0)) for k in range(17)]
    assert set(how) == {''}
    how = [a.step((1.7, 0.45, 0.0)) for _ in range(20)]
    assert 'passed' in how and how.index('passed') >= 13                       # 3 s, not at once
    far = Arrival(GOAL, [(0.0, 0.0), (2.0, 0.0)], True)
    assert not any(far.step((0.5, 0.0, 0.0)) for _ in range(60))               # waiting for a teammate on the way
