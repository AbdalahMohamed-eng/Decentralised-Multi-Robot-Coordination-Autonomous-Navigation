#!/usr/bin/env python3
"""One per robot: shares this robot's SLAM pose with the team and keeps teammates out of its map.

  /team/pose                  out/in   JSON {robot, t, x, y, yaw}, 5 Hz; t = when the robot was there [s]
  /<robot>/scan            -> /<robot>/scan_filtered   (returns on teammates removed; for SLAM)
                               stage 1: 0.30 m disc around each published pose; stage 2: robot-sized scan clusters near one
  /<robot>/teammates_cloud    out      teammate footprints for this robot's Nav2 costmaps
  /<robot>/team_grid          out      (parameter team_grid, default false) the same outlines as a grid drawn anew every time, 5 Hz (logic.team_grid),
                               for robots whose sensor does not see all round
  <map_topic> -> /<robot>/map_nav      (parameter nav_map, default false) the merged map with the teammates' present
                               positions stamped in (logic.stamp_teammates), for the planner's static layer
  /team/nav_relax             in       JSON {robot, until}: no route around a parked teammate was found; small discs
Poses come from TF built by SLAM on the robot's own map plus the known spawn pose. No ground truth."""
import array
import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from logic import (TEAM_GRID_RES, filter_clusters, filter_ranges, free_rays, outline_points, planner_grid,
                   stamp_teammates, team_grid)

LEN, WID = 0.34, 0.20
PARKED_AFTER_S, PARKED_MOVE_M = 2.0, 0.10    # a teammate that moved less than this for so long is parked
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MASK_RADIUS = 0.30          # [m] half diagonal of the outline is 0.197


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


POSE_OLD_S = 1.0     # [s] an older transform is no position any more; the oldest in the four Gazebo runs of 2026-12-25 was 0.3 s old


class TeamAwareness(Node):

    def __init__(self):
        super().__init__('team_awareness')
        self.ns = self.declare_parameter('robot_name', 'robot1').value
        self.n = self.declare_parameter('n_robots', 1).value
        # this robot's spawn pose in 'map' (from the launch file: the same pose as the spawner and the spawn TF)
        raw = self.declare_parameter('spawn_pose', Parameter.Type.DOUBLE_ARRAY).value
        self.spawn = tuple(float(v) for v in (raw or []))
        if len(self.spawn) != 3:
            raise ValueError(f'spawn_pose must be [x, y, yaw], got {self.spawn}')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.others, self.first_scan, self.removed, self.removed_cluster = {}, None, 0, 0
        self.cluster_on = self.declare_parameter('cluster_filter', True).value
        self.pose_pub = self.create_publisher(String, '/team/pose', 50)
        self.scan_pub = self.create_publisher(LaserScan, f'/{self.ns}/scan_filtered', qos_profile_sensor_data)
        self.cloud_pub = self.create_publisher(PointCloud2, f'/{self.ns}/teammates_cloud', 10)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(LaserScan, f'/{self.ns}/scan', self.on_scan, qos_profile_sensor_data)
        self.found_at, self.by_slam = 0.0, False
        self.still_since, self.me, self.relax_until = {}, None, -1.0      # robot -> (x, y, t) of its last real move
        self.nav_pub = None
        self.grid_pub = self.create_publisher(OccupancyGrid, f'/{self.ns}/team_grid', LATCHED) \
            if self.declare_parameter('team_grid', False).value else None
        if self.declare_parameter('nav_map', False).value:
            self.nav_pub = self.create_publisher(OccupancyGrid, f'/{self.ns}/map_nav', LATCHED)
            self.create_subscription(OccupancyGrid, str(self.declare_parameter('map_topic', '/map').value),
                                     self.on_map, LATCHED)
            self.create_subscription(String, '/team/nav_relax', self.on_relax, 10)
        # free_rays (sensor profiles with a short range): the SLAM input is /<robot>/scan_slam (logic.free_rays)
        self.slam_pub = self.create_publisher(LaserScan, f'/{self.ns}/scan_slam', qos_profile_sensor_data) \
            if self.declare_parameter('free_rays', False).value else None
        self.create_timer(0.2, self.tick)

    def transform(self, parent, child):
        """The newest transform there is: ((x, y, yaw), its time), or None."""
        try:
            found = self.tf.lookup_transform(parent, child, rclpy.time.Time())
        except TransformException:
            return None
        t = found.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation)), found.header.stamp.sec + found.header.stamp.nanosec * 1e-9

    def lookup(self, child):
        """Pose of `child` in 'map'. While its SLAM is not up, or has stopped: the last correction of the SLAM (at first the spawn pose) and the odometry
        since then (self.by_slam False). None when the odometry has stopped too: an old place that looks new would mislead every teammate, silence does not
        (separation guard, reservation and health.py know since when a robot is silent)."""
        now, odom = self.now(), f'{self.ns}/odom'
        found = self.transform('map', child)
        if found is not None and now - found[1] <= POSE_OLD_S:
            self.by_slam, self.found_at = True, found[1]
            return found[0]
        found = self.transform(odom, child)
        if found is None or now - found[1] > POSE_OLD_S:
            return None
        (x, y, yaw), last = found[0], self.transform('map', odom)
        self.by_slam, self.found_at = False, found[1]
        sx, sy, syaw = self.spawn if last is None else last[0]
        c, s = math.cos(syaw), math.sin(syaw)
        return sx + c * x - s * y, sy + s * x + c * y, syaw + yaw

    def on_pose(self, msg):
        d = json.loads(msg.data)
        if d['robot'] != self.ns:
            self.others[d['robot']] = (d['x'], d['y'], d['yaw'])
            s = self.still_since.get(d['robot'])
            if s is None or math.hypot(d['x'] - s[0], d['y'] - s[1]) > PARKED_MOVE_M:
                self.still_since[d['robot']] = (d['x'], d['y'], self.now())

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_relax(self, msg):
        d = json.loads(msg.data)
        if d['robot'] == self.ns:
            self.relax_until = float(d['until'])

    def on_map(self, msg):
        """The merged map with the teammates where they are now; the whole grid every time, so nothing stale remains."""
        if self.me is None:
            return
        now = self.now()
        mates = [(x, y, now - self.still_since[r][2] >= PARKED_AFTER_S) for r, (x, y, _) in self.others.items()]
        o = msg.info.origin.position
        grid = np.asarray(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        grid = planner_grid(grid, msg.info.resolution, (o.x, o.y), self.me[:2])
        grid = stamp_teammates(grid, msg.info.resolution, (o.x, o.y), self.me[:2], mates, now < self.relax_until)
        msg.data = array.array('b', grid.tobytes())
        self.nav_pub.publish(msg)

    def tick(self):
        pose = self.lookup(f'{self.ns}/base_footprint')
        if pose:
            self.me = pose
            self.pose_pub.publish(String(data=json.dumps(
                {'robot': self.ns, 't': round(self.found_at, 3), 'x': round(pose[0], 3), 'y': round(pose[1], 3), 'yaw': round(pose[2], 3),
                 'slam': self.by_slam})))
        pts = [(x, y, 0.1) for mate in self.others.values() for x, y in outline_points(*mate, LEN, WID)]
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id='map')
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))
        if self.grid_pub is not None and self.me is not None:
            data, (ox, oy) = team_grid(self.me, self.others.values(), LEN, WID)
            grid = OccupancyGrid(header=header)
            grid.info.resolution, grid.info.height, grid.info.width = TEAM_GRID_RES, *data.shape
            grid.info.origin.position.x, grid.info.origin.position.y, grid.info.origin.orientation.w = ox, oy, 1.0
            grid.data = array.array('b', data.tobytes())
            self.grid_pub.publish(grid)

    def on_scan(self, scan):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.first_scan = self.first_scan or now
        # hold SLAM back until every teammate is known, so none of them is written into the map
        if len(self.others) < self.n - 1 and now - self.first_scan < 30.0:
            return
        raw = scan.ranges
        if self.others:
            sensor = self.lookup(scan.header.frame_id)
            if sensor is None:
                return
            out, k = filter_ranges(scan.ranges, scan.angle_min, scan.angle_increment, sensor,
                                   [(x, y) for x, y, _ in self.others.values()], MASK_RADIUS)
            self.removed += k
            if self.cluster_on:        # second stage: robot-sized clusters near a published pose (poses may be off)
                out, kc = filter_clusters(out, scan.angle_min, scan.angle_increment, sensor,
                                          [(x, y) for x, y, _ in self.others.values()])
                self.removed_cluster += kc
            scan.ranges = out.astype('float32').tolist()
        self.scan_pub.publish(scan)
        if self.slam_pub is not None:
            scan.ranges = free_rays(raw, scan.ranges, scan.range_max).astype('float32').tolist()
            self.slam_pub.publish(scan)


def main():
    rclpy.init()
    try:
        rclpy.spin(TeamAwareness())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
