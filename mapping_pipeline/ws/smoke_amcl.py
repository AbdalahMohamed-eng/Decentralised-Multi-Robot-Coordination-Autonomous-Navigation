"""Real nav2_amcl + localisation_bridge with a fake room, standing still (no simulation).

This is the start of a mapping run: the follower has not moved, AMCL was given its exact start pose.
"""
import importlib.util
import math
import os
import signal
import subprocess
import tempfile
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('launch_file', os.path.join(
    here, 'src/langrobot_mapping/launch/mapping_sim.launch.py'))
launch_file = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_file)

params = launch_file.amcl_params('follower_1', 'leader', (-0.826, -0.081, -0.023))
params['use_sim_time'] = False
path = tempfile.mktemp(suffix='.yaml')
with open(path, 'w') as fh:
    yaml.safe_dump({'/**': {'ros__parameters': params}}, fh)


def start(*cmd):
    return subprocess.Popen(['ros2', 'run', *cmd], start_new_session=True)


procs = [start('nav2_amcl', 'amcl', '--ros-args', '-r', '__ns:=/follower_1', '--params-file', path),
         start('nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args', '-p', 'autostart:=true', '-p',
               'bond_timeout:=0.0', '-p', 'node_names:=["/follower_1/amcl"]'),
         start('langrobot_mapping', 'localisation_bridge', '--ros-args', '-p', 'robot:=follower_1')]
rclpy.init()
n = rclpy.create_node('fake')
got = {'amcl': None, 'tf': 0}
n.create_subscription(PoseWithCovarianceStamped, '/follower_1/amcl_pose',
                      lambda m: got.__setitem__('amcl', m), LATCHED)
n.create_subscription(TransformStamped, '/langrobot/follower_1/map_to_odom',
                      lambda m: got.__setitem__('tf', got['tf'] + 1), 10)
map_pub = n.create_publisher(OccupancyGrid, '/leader/map', LATCHED)
odom_pub = n.create_publisher(Odometry, '/follower_1/odom', 20)
scan_pub = n.create_publisher(LaserScan, '/follower_1/scan', qos_profile_sensor_data)
tf, static = TransformBroadcaster(n), StaticTransformBroadcaster(n)


def transform(parent, child):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = n.get_clock().now().to_msg(), parent, child
    t.transform.rotation.w = 1.0
    return t


static.sendTransform(transform('follower_1/base_footprint', 'follower_1/lidar_link'))
m = OccupancyGrid()
m.header.frame_id = 'leader/map'
m.info.resolution, m.info.width, m.info.height = 0.05, 200, 200
m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w = -5.0, -5.0, 1.0
data = [-1] * 40000
for r in range(200):
    for c in range(200):
        if math.hypot(c * 0.05 - 5.0, r * 0.05 - 5.0) < 1.5:
            data[r * 200 + c] = 0                          # the small disk a standing leader has mapped
m.data = data
map_pub.publish(m)


def tick():
    tf.sendTransform(transform('follower_1/odom', 'follower_1/base_footprint'))
    o = Odometry()
    o.header.stamp, o.pose.pose.orientation.w = n.get_clock().now().to_msg(), 1.0
    odom_pub.publish(o)
    s = LaserScan()
    s.header.stamp = rclpy.time.Time(nanoseconds=n.get_clock().now().nanoseconds - 50_000_000).to_msg()
    s.header.frame_id = 'follower_1/lidar_link'
    s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi, math.radians(1)
    s.range_min, s.range_max, s.ranges = 0.2, 10.0, [3.0] * 361
    scan_pub.publish(s)


n.create_timer(0.1, tick)
try:
    end = time.time() + 25
    while time.time() < end and got['tf'] < 10:
        rclpy.spin_once(n, timeout_sec=0.05)
    assert got['amcl'] is not None, 'AMCL published no pose'
    c = got['amcl'].pose.covariance
    print('amcl covariance x, y, yaw: %r %r %r' % (c[0], c[7], c[35]))
    assert got['tf'] >= 10, 'bridge published no correction'
    print('SMOKE OK: bridge publishes for a standing follower')
finally:
    for p in procs:
        os.killpg(p.pid, signal.SIGINT)
    for p in procs:
        p.wait(15)
    os.remove(path)
