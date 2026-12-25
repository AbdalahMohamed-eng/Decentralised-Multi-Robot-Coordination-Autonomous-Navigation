"""What a robot tells its teammates about its position when a source of it stops (scripts/team_awareness.py), with the real tf2 buffer."""
import os
import sys

import pytest

pytest.importorskip('rclpy')
tf2_ros = pytest.importorskip('tf2_ros')
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.time import Time  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', d) for d in ('scripts', 'langrobot_mapscale')]
import team_awareness  # noqa: E402

DRIFT = 1.5            # [m] what the SLAM has corrected until it stops


def told(stops, slam_from=0.0):
    """A robot drives at 0.4 m/s along x from 100 s on; at 105 s one source stops. {t: (true x, x told or None, by_slam)}."""
    me = team_awareness.TeamAwareness.__new__(team_awareness.TeamAwareness)
    me.ns, me.spawn, me.tf, me.by_slam, me.found_at = 'robot1', (0.0, 0.0, 0.0), tf2_ros.Buffer(), False, 0.0

    def put(parent, child, t, x):
        m = TransformStamped()
        m.header.frame_id, m.child_frame_id, m.header.stamp = parent, child, Time(seconds=t).to_msg()
        m.transform.translation.x, m.transform.rotation.w = x, 1.0
        me.tf.set_transform(m, 'test')
    out = {}
    for k in range(80):
        t, way = 100 + 0.5 * k, 0.2 * k
        if stops != 'odometry' or t <= 105:
            put('robot1/odom', 'base', t, way)
        if slam_from <= t and (stops != 'slam' or t <= 105):
            put('map', 'robot1/odom', t, DRIFT)
        me.now = lambda t=t: t
        pose = me.lookup('base')
        out[t] = (way + DRIFT, None if pose is None else pose[0], me.by_slam)
    return out


def test_when_the_slam_stops_the_odometry_goes_on_from_its_last_correction():
    """Before: the old place for 10 s, then without a word the start pose and the whole odometry, off by all the SLAM had corrected."""
    seen = told('slam')
    assert all(abs(x - true) <= 0.4 * team_awareness.POSE_OLD_S + 1e-6 for true, x, _ in seen.values())
    assert all(x == pytest.approx(true) for t, (true, x, _) in seen.items() if t > 105 + team_awareness.POSE_OLD_S)
    assert seen[104.0][2] and not seen[112.0][2]


def test_when_the_odometry_stops_the_robot_falls_silent():
    seen = told('odometry')
    assert seen[105.5][1] is not None and all(seen[t][1] is None for t in (107.0, 112.0, 116.0, 130.0))


def test_before_the_slam_is_up_the_start_pose_and_the_odometry_count():
    seen = told('', slam_from=110.0)
    assert seen[104.0][1:] == (pytest.approx(4 * 0.4), False) and seen[112.0][1:] == (pytest.approx(12 * 0.4 + DRIFT), True)
