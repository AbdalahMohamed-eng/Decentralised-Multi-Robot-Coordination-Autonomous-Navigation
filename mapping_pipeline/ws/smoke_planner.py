"""The real nav2 planner_server (SmacPlannerHybrid) on a merged map that keeps changing size.

    smoke_planner.py <cache_obstacle_heuristic: true|false> [plans]

Exit 0: the planner survived. Exit 1: it died or stopped answering.
"""
import importlib.util
import os
import random
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster

from langrobot_mapping.mapping_logic import nav2_params

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
cache, plans = sys.argv[1] == 'true', int(sys.argv[2]) if len(sys.argv) > 2 else 40
with open(os.path.expanduser('~/ackermann_ws/src/ackermann_robot/langrobot_bringup/config/leader_nav2_params.yaml')) as fh:
    cfg = nav2_params(yaml.safe_load(fh), 'leader')
planner = cfg['planner_server']['ros__parameters']
planner['use_sim_time'] = False
planner['GridBased']['cache_obstacle_heuristic'] = cache
costmap = cfg['global_costmap']['global_costmap']['ros__parameters']
costmap.update(use_sim_time=False, plugins=['static_layer', 'inflation_layer'])
path = tempfile.mktemp(suffix='.yaml')
with open(path, 'w') as fh:
    yaml.safe_dump({'leader': {'planner_server': cfg['planner_server'], 'global_costmap': cfg['global_costmap']}}, fh)


def start(*cmd):
    return subprocess.Popen(['ros2', 'run', *cmd], start_new_session=True, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)


procs = [start('nav2_planner', 'planner_server', '--ros-args', '-r', '__ns:=/leader', '--params-file', path),
         start('nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args', '-r', '__ns:=/leader', '-p',
               'autostart:=true', '-p', 'bond_timeout:=0.0', '-p', 'node_names:=[planner_server]')]
rclpy.init()
n = rclpy.create_node('fake')
t = TransformStamped()
t.header.frame_id, t.child_frame_id, t.transform.rotation.w = 'map', 'leader/base_footprint', 1.0
StaticTransformBroadcaster(n).sendTransform(t)
map_pub = n.create_publisher(OccupancyGrid, '/langrobot/merged_map', LATCHED)
client = ActionClient(n, ComputePathToPose, '/leader/compute_path_to_pose')
rng = random.Random(1)


def publish_map():
    res = 0.05
    x0, y0 = -rng.uniform(4, 12), -rng.uniform(3, 8)
    w, h = int(rng.uniform(16, 30) / res), int(rng.uniform(9, 20) / res)
    g = [0] * (w * h)
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    m.info.resolution, m.info.width, m.info.height = res, w, h
    m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w = x0, y0, 1.0
    m.data = g
    map_pub.publish(m)


def wait(future, seconds):
    rclpy.spin_until_future_complete(n, future, timeout_sec=seconds)
    return future.done()


code, done = 1, 0
try:
    publish_map()
    if not client.wait_for_server(timeout_sec=60):
        print('planner never became available')
    else:
        time.sleep(3)
        for done in range(1, plans + 1):
            publish_map()
            end = time.time() + 1.5
            while time.time() < end:
                rclpy.spin_once(n, timeout_sec=0.1)
            goal = ComputePathToPose.Goal()
            goal.goal.header.frame_id = 'map'
            goal.goal.pose.position.x, goal.goal.pose.position.y = rng.uniform(-2.5, 3), rng.uniform(-2, 0.5)
            goal.goal.pose.orientation.w, goal.planner_id = 1.0, 'GridBased'
            sent = client.send_goal_async(goal)
            if not wait(sent, 10) or not wait(sent.result().get_result_async(), 15):
                print(f'planner stopped answering at plan {done}')
                break
        else:
            code = 0
    print(f'cache_obstacle_heuristic={cache}: {"survived" if code == 0 else "FAILED"} after {done} plans')
finally:
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    for p in procs:
        p.wait(20)
    os.remove(path)
sys.exit(code)
