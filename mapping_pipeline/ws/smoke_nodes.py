"""Smoke test of map_merge and localisation_bridge with fake publishers (no simulation)."""
import math
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

procs = [subprocess.Popen(['ros2', 'run', 'langrobot_mapping', 'map_merge', '--ros-args', '-p',
                           'leaders:=[leader, follower_4]', '-p', 'starts:=[0.0, 0.0, 0.0, -1.6, 0.0, 0.0]'], start_new_session=True),
         subprocess.Popen(['ros2', 'run', 'langrobot_mapping', 'localisation_bridge', '--ros-args', '-p',
                           'robot:=follower_1', '-p', 'team_start:=[-1.6, 0.0, 0.0]'], start_new_session=True)]
rclpy.init()
n = rclpy.create_node('fake')
got = {'merged': None, 'tf': []}
n.create_subscription(OccupancyGrid, '/langrobot/merged_map', lambda m: got.__setitem__('merged', m), LATCHED)
n.create_subscription(TransformStamped, '/langrobot/follower_1/map_to_odom', got['tf'].append, 10)
maps = [n.create_publisher(OccupancyGrid, f'/{ns}/map', LATCHED) for ns in ('leader', 'follower_4')]
odom = n.create_publisher(Odometry, '/follower_1/odom', 20)
scan = n.create_publisher(LaserScan, '/follower_1/scan', qos_profile_sensor_data)
amcl = n.create_publisher(PoseWithCovarianceStamped, '/follower_1/amcl_pose', LATCHED)


def spin(seconds, send_scan=True):
    end = time.time() + seconds
    while time.time() < end:
        stamp = n.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = stamp
        o.pose.pose.position.x, o.pose.pose.orientation.w = 0.5, 1.0
        odom.publish(o)
        if send_scan:
            s = LaserScan()
            s.header.stamp = stamp
            scan.publish(s)
        rclpy.spin_once(n, timeout_sec=0.05)


try:
    spin(5)
    for pub in maps:
        g = OccupancyGrid()
        g.info.resolution, g.info.width, g.info.height = 0.1, 20, 20
        g.info.origin.orientation.w = 1.0
        g.data = [0] * 400
        pub.publish(g)
    a = PoseWithCovarianceStamped()
    a.header.stamp = n.get_clock().now().to_msg()
    a.pose.pose.position.x, a.pose.pose.position.y, a.pose.pose.orientation.w = 2.0, 1.0, 1.0
    a.pose.covariance[0] = a.pose.covariance[7] = a.pose.covariance[35] = 0.01
    amcl.publish(a)
    spin(3)
    assert got['merged'] is not None, 'no merged map'
    assert (got['merged'].info.width, got['merged'].info.height) == (36, 20), got['merged'].info
    assert got['tf'], 'no correction published'
    t = got['tf'][-1]
    x, y = t.transform.translation.x, t.transform.translation.y
    assert t.header.frame_id == 'map' and t.child_frame_id == 'follower_1/odom'
    assert math.isclose(x, -1.6 + 2.0 - 0.5, abs_tol=1e-6) and math.isclose(y, 1.0, abs_tol=1e-6), (x, y)
    spin(1.5, send_scan=False)              # the scan goes stale: the bridge must fall silent
    count = len(got['tf'])
    spin(1.0, send_scan=False)
    assert len(got['tf']) == count, 'still publishing with a stale scan'
    print('SMOKE OK: merged 36x20, correction (%.2f, %.2f), silent on stale scan' % (x, y))
finally:
    for p in procs:
        os.killpg(p.pid, signal.SIGINT)         # `ros2 run` alone does not pass signals on to the node
    for p in procs:
        p.wait(10)
