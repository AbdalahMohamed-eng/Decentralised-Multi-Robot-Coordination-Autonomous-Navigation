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
    e.ns, e.map_msg, e.nav, e.planner = 'robot4', object(), Server(), Server()
    e.my_pose, e.located, e.track, e.mates = None, False, explorer.PoseTrack(), {}
    e.watch_arrival, e.now = lambda: None, lambda: 0.0
    e.on_pose(Msg(robot='robot4', t=1.0, x=-1.4, y=1.4, yaw=0.0, slam=False))
    assert e.pose() is not None and not e.ready()
    e.on_pose(Msg(robot='robot4', t=2.0, x=-1.4, y=1.4, yaw=0.0, slam=True))
    assert e.ready()
