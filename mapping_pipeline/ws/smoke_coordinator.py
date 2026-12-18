"""Coordinator and team_obstacles against fake Nav2 servers and a fake map (no simulation).

The fake map is a half-explored hall. The fake leader "drives" to the goal it is given; after the
second goal the hall becomes fully known, so the run must end with COMPLETED.
"""
import json
import math
import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, DriveOnHeading, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String

from langrobot_msgs.msg import FollowerState, LeaderState

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
OUT = '/tmp/claude-1000/s/180262215392/scratchpad/smoke_coord'
ENV = dict(os.environ)


def start(exe, *params, ns=None):
    cmd = ['ros2', 'run', 'langrobot_mapping', exe, '--ros-args']
    if ns:
        cmd += ['-r', f'__ns:=/{ns}']
    for p in params:
        cmd += ['-p', p]
    return subprocess.Popen(cmd, start_new_session=True, env=ENV)


procs = [start('mapping_coordinator', 'leaders:=[leader]', 'members:=["follower_1"]', 'settle_time:=0.5',
               'completion_checks:=2', f'out_dir:={OUT}', 'loop_margin:=0.3', 'view_distance:=8.0'),
         start('team_obstacles', 'expected_followers:=2', 'known_names:=[follower_1, follower_2]',
               'known_starts:=[-0.8, 0.0, 0.0, -1.6, 0.0, 0.0]', 'input_topic:=/leader/scan',
               'output_topic:=/leader/scan_filtered'),
         subprocess.Popen(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'leader/odom',
                           '--child-frame-id', 'leader/lidar_link'], start_new_session=True, env=ENV)]
rclpy.init()
n = rclpy.create_node('fake')
pose = [0.0, 0.0, 0.0]
state = {'goals': [], 'phase': [], 'cloud': None, 'scan': None, 'beats': 0, 'boot': None, 'ticks': 0}
n.create_subscription(String, '/langrobot/mission_phase', lambda m: state['phase'].append(m.data), LATCHED)
n.create_subscription(String, '/langrobot/coordinator_heartbeat', lambda m: state.__setitem__('beats', state['beats'] + 1), 10)
n.create_subscription(PointCloud2, '/leader/teammates_cloud', lambda m: state.__setitem__('cloud', m), 10)
n.create_subscription(LaserScan, '/leader/scan_filtered', lambda m: state.__setitem__('scan', m), qos_profile_sensor_data)
map_pub = n.create_publisher(OccupancyGrid, '/langrobot/merged_map', LATCHED)
lead_pub = n.create_publisher(LeaderState, '/langrobot/leader_state', 10)
safety_pub = n.create_publisher(String, '/langrobot/safety_state', 10)
leadership_pub = n.create_publisher(String, '/langrobot/leadership', 10)
scan_pub = n.create_publisher(LaserScan, '/leader/scan', qos_profile_sensor_data)


def publish_map(known_to):
    res, w, h = 0.1, 200, 80                       # 20 x 8 m hall, x -5..15, y -4..4
    g = np.full((h, w), -1, np.int8)
    cols = int((known_to + 5.0) / res)
    g[:, :cols] = 0
    g[0, :cols] = g[-1, :cols] = g[:, 0] = 100
    if cols >= w:
        g[:, -1] = 100
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    m.info.resolution, m.info.width, m.info.height = res, w, h
    m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w = -5.0, -4.0, 1.0
    m.data = g.ravel().tolist()
    map_pub.publish(m)


def plan(handle):
    g = handle.request.goal.pose.position
    res = ComputePathToPose.Result()
    for f in np.linspace(0, 1, 30):
        p = PoseStamped()
        p.pose.position.x = pose[0] + f * (g.x - pose[0])
        p.pose.position.y = pose[1] + f * (g.y - pose[1])
        res.path.poses.append(p)
    handle.succeed()
    return res


def drive(handle):
    g = handle.request.pose.pose.position
    state['goals'].append((round(g.x, 2), round(g.y, 2)))
    time.sleep(1.0)
    pose[0], pose[1] = g.x, g.y
    publish_map(8.0 if len(state['goals']) < 2 else 15.0)
    handle.succeed()
    return NavigateToPose.Result()


def boot(handle):
    state['boot'] = (handle.request.target.x, state['ticks'])
    pose[0] += handle.request.target.x
    handle.succeed()
    return DriveOnHeading.Result()


follower_pub = n.create_publisher(FollowerState, '/langrobot/follower_states', 10)
ActionServer(n, DriveOnHeading, '/leader/drive_on_heading', boot)
ActionServer(n, ComputePathToPose, '/leader/compute_path_to_pose', plan)
ActionServer(n, NavigateToPose, '/leader/navigate_to_pose', drive)


def tick():
    m = LeaderState()
    m.header.stamp, m.header.frame_id = n.get_clock().now().to_msg(), 'map'
    m.robot_id = 1
    m.pose.position.x, m.pose.position.y, m.pose.orientation.w = pose[0], pose[1], 1.0
    lead_pub.publish(m)
    state['ticks'] += 1
    f = FollowerState()
    f.robot_name = 'follower_1'
    f.status = FollowerState.STATUS_NOT_LOCALIZED if state['ticks'] < 60 else FollowerState.STATUS_HOLDING
    f.pose.position.x, f.pose.orientation.w = -0.8, 1.0
    follower_pub.publish(f)
    safety_pub.publish(String(data='RUN|1|0|'))
    leadership_pub.publish(String(data='1|1|1|ACTIVE'))
    s = LaserScan()
    s.header.stamp, s.header.frame_id = m.header.stamp, 'leader/lidar_link'
    s.angle_increment, s.range_max, s.ranges = math.pi / 2, 10.0, [1.0, 1.0, 0.8, 1.0]
    scan_pub.publish(s)


n.create_timer(0.1, tick)
publish_map(5.0)
ex = MultiThreadedExecutor()
ex.add_node(n)
try:
    end = time.time() + 60
    while time.time() < end and 'COMPLETED' not in state['phase']:
        ex.spin_once(timeout_sec=0.05)
    print('phases', state['phase'])
    print('goals', state['goals'])
    assert 'COMPLETED' in state['phase'], 'did not complete'
    assert state['boot'] and state['boot'][0] == 2.0 and state['boot'][1] >= 60, state['boot']   # waits for the follower
    assert len(state['goals']) >= 2 and state['beats'] > 5
    assert state['cloud'] is not None and state['cloud'].width > 50, 'known robots not in the cloud'
    with open(os.path.join(OUT, 'exploration.json')) as fh:
        report = json.load(fh)
    assert report['result'] == 'COMPLETED' and os.path.exists(os.path.join(OUT, 'merged_map.pgm'))
    masked = [r for r in state['scan'].ranges]
    assert math.isinf(masked[2]) and masked[0] == 1.0, masked
    print('SMOKE OK: %d goals, report and map written; cloud %d points; follower beam masked: %s'
          % (len(state['goals']), state['cloud'].width, math.isinf(masked[2])))
finally:
    for p in procs:
        os.killpg(p.pid, signal.SIGINT)
    for p in procs:
        p.wait(15)
