"""Who is ready to start (scripts/explorer.py): the robot is placed by its own SLAM, not only by its odometry."""
import json
import os
import sys

import pytest

pytest.importorskip('rclpy')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', d) for d in ('scripts', 'langrobot_mapscale', 'eval')]
import explorer  # noqa: E402


class Msg:
    def __init__(self, **k):
        self.data = json.dumps(k)


class Server:
    def server_is_ready(self):
        return True


def test_a_robot_without_its_own_place_in_the_map_is_not_ready():
    """n7_ware_v2 (Gazebo 2026-12-25): robot4 started the mission without SLAM. It had the map of the team and a pose from its odometry."""
    e = explorer.Explorer.__new__(explorer.Explorer)
    e.ns, e.map_msg, e.nav, e.planner, e.scan, e.boot_mode = 'robot4', object(), Server(), Server(), object(), 'scan_limited'
    e.my_pose, e.located, e.track, e.mates = None, False, explorer.PoseTrack(), {}
    e.watch_arrival, e.now = lambda: None, lambda: 0.0
    e.on_pose(Msg(robot='robot4', t=1.0, x=-1.4, y=1.4, yaw=0.0, slam=False))
    assert e.pose() is not None and not e.ready()
    e.on_pose(Msg(robot='robot4', t=2.0, x=-1.4, y=1.4, yaw=0.0, slam=True))
    assert e.ready()
    e.scan = None
    assert not e.ready()                             # it would stand in its start-up drive


class Goal:
    def __init__(self, accepted=True):
        self.accepted, self.cancelled = accepted, False

    def cancel_goal_async(self):
        self.cancelled = True


class Answer:
    """What Nav2 will say to a goal, later."""

    def __init__(self):
        self.value, self.calls = None, []

    def done(self):
        return self.value is not None

    def result(self):
        return self.value

    def add_done_callback(self, call):
        self.calls.append(call)

    def set(self, value):
        self.value = value
        for call in self.calls:
            call(self)


def waiting(sent=0.0, now=1.0):
    """An explorer that has sent a path to Nav2, which has not answered yet."""
    e = explorer.Explorer.__new__(explorer.Explorer)
    e.ns, e.state, e.assignment, e.goal_handle, e.future, e.stopped, e.sent, e.entry = 'robot1', 'DRIVE', {'id': 7}, None, Answer(), '', sent, {}
    e.route_tries, e.route_answer, e.did = 0, None, []
    e.now = lambda: now
    e.release_route = e.record = e.send_result = e.reject = lambda *a: e.did.append(a)
    e.write_report = lambda: None
    return e


@pytest.mark.parametrize('end', [lambda e: e.on_assign(Msg(robot='robot1', cancel=7)), lambda e: e.on_stop(type('M', (), {'data': 'COMPLETED'})),
                                 lambda e: e.step_drive(20.0)])
def test_a_goal_given_up_before_nav2_took_it_is_not_driven(end):
    """Nav2 took it afterwards and drove the whole path: nobody watched, and the corridor belonged to somebody else already."""
    e = waiting()
    answer, goal = e.future, Goal()
    end(e)
    answer.set(goal)
    assert goal.cancelled


def test_a_refused_goal_needs_no_cancel():
    e = waiting()
    answer, goal = e.future, Goal(accepted=False)
    e.on_assign(Msg(robot='robot1', cancel=7))
    answer.set(goal)
    assert not goal.cancelled


def test_the_start_up_drive_ends_without_a_scan():
    """Offline mission 2026-12-25: robot4 without a scan "drove" for 1201 s, until the time limit of the mission."""
    e = waiting()
    e.state, e.since, e.my_pose, e.boot_from, e.scan, e.assignment = 'BOOT', 0.0, (0.0, 0.0, 0.0), None, None, None
    e.nudge_dir, e.far_nudge, e.boot_mode, e.clearance = 1, None, 'scan_limited', None
    e.cmd_pub, e.get_logger = type('P', (), {'publish': lambda s, m: None})(), lambda: type('L', (), {'info': lambda s, m: None})()
    e.step_creep(30.0)
    assert e.state == 'BOOT'
    e.step_creep(41.0)
    assert (e.state, e.boot_result) == ('SETTLE', 'NO_SCAN')
