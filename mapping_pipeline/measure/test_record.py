"""Recorder callbacks on synthetic messages. Needs a sourced ROS workspace, skipped otherwise."""
import io
import json
import math
import os
import sys
from types import SimpleNamespace as NS

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('langrobot_msgs.msg')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'recorder'))

import record  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from langrobot_msgs.msg import FollowerState, LeaderState  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402


class Fake:
    """Recorder state without a ROS node, with a settable clock."""
    _leader, _follower = record.Recorder._leader, record.Recorder._follower
    _estimate, _gt = record.Recorder._estimate, record.Recorder._gt
    _find_teams = record.Recorder._find_teams

    def __init__(self):
        self.pose, self.pose_t, self.est, self.phase, self.last = {}, {}, {}, '', -1.0
        self.fh, self.now = io.StringIO(), 0.0
        self.team_topics, self.topics, self.subscribed = set(), [], []

    def get_topic_names_and_types(self):
        return [(name, []) for name in self.topics]

    def create_subscription(self, kind, topic, callback, qos):
        self.subscribed.append((topic, kind))

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=int(self.now * 1e9)))

    def sample(self, t):
        self.now = t
        tr = TransformStamped(child_frame_id='leader')
        tr.header.stamp.sec = int(t)
        tr.header.stamp.nanosec = int(round((t % 1) * 1e9))
        tr.transform.translation.x = 1.0
        self._gt(TFMessage(transforms=[tr]))
        return json.loads(self.fh.getvalue().splitlines()[-1])


def state(cls, x, stamp, yaw=0.0, **kw):
    m = cls(**kw)
    m.header.stamp.sec = stamp
    m.pose.position.x = x
    m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def test_row_holds_truth_and_both_kinds_of_estimate():
    rec = Fake()
    rec._leader(state(LeaderState, 0.5, 10, yaw=math.pi / 2))
    rec._follower(state(FollowerState, -0.3, 10, robot_name='follower_1'))
    row = rec.sample(10.1)
    assert row['p'] == {'leader': [1.0, 0.0, 0.0]} and row['pt'] == {'leader': 10.1}
    assert row['e'] == {'leader': [0.5, 0.0, 1.571, 10.0], 'follower_1': [-0.3, 0.0, 0.0, 10.0]}


def test_stale_and_unlocalised_estimates_are_not_written():
    rec = Fake()
    rec._leader(state(LeaderState, 0.5, 10))
    rec._follower(state(FollowerState, -0.3, 11, robot_name='follower_1'))
    assert list(rec.sample(11.1)['e']) == ['follower_1']          # leader estimate 1.1 s old
    rec._follower(state(FollowerState, -0.3, 11, robot_name='follower_1',
                        status=FollowerState.STATUS_NOT_LOCALIZED))
    assert rec.sample(11.4)['e'] == {}


def test_team_topics_are_subscribed_once_when_they_appear():
    rec = Fake()
    rec.topics = ['/langrobot/leader_state', '/langrobot/team_2/leader_state',
                  '/langrobot/team_2/follower_states', '/langrobot/team_2/fleet_status']
    rec._find_teams()
    rec._find_teams()
    assert rec.subscribed == [('/langrobot/team_2/leader_state', LeaderState),
                              ('/langrobot/team_2/follower_states', FollowerState)]


def test_a_team_leader_is_named_by_its_registry_id(monkeypatch):
    monkeypatch.setattr(record, 'NAMES', {1: 'leader', 3: 'follower_2'})
    rec = Fake()
    rec._leader(state(LeaderState, 0.5, 10, robot_id=3))
    rec._leader(state(LeaderState, 0.1, 10, robot_id=1))
    assert rec.est['follower_2'][0] == 0.5 and rec.est['leader'][0] == 0.1
