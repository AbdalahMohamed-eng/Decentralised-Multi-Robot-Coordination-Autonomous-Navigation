#!/usr/bin/env python3
"""Free-space extents of one robot along the formation axes (strategy:=sector_division, phase 3). UNVERIFIED IN GAZEBO.

One per robot, in its namespace. Thin wrapper: the measurement is langrobot_mapscale.measure.extents (pure, tested).
It reads the robot's teammate-filtered scan and its own pose, and reports how far free space reaches ahead (+u),
behind (-u), left (+v) and right (-v) of the formation frame (u = the leader's start heading).

  in : /<ns>/scan_filtered (sensor_msgs/LaserScan, team_awareness.py: teammates removed), /team/pose (own yaw, u, v)
  out: /team/free_extent   std_msgs/String JSON {robot, t, x, y, yaw, u, v, wall_m: {ahead, behind, left, right},
                           travel_m: {ahead, behind}}; a distance with no wall in LiDAR range is null (= "no wall
                           seen", never a measured wall); seen: the directions inside the sensor's field of view; front_travel_m: free
                           travel to the hall's front WALL (wide; null = none seen), wall_m.ahead may be an object

Parameters: robot_name, n_robots, start_poses, formation_leader_slot, rate_hz (default 1.0, PROVISIONAL),
half_width_m (default measure.LATERAL_HALF_WIDTH_M). No world file, no ground truth, no per-world value.
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

import bands
import logic
import measure
from layouts import unflat


def finite_or_none(x: float):
    return round(x, 3) if math.isfinite(x) else None


class FreeExtent(Node):

    def __init__(self):
        super().__init__('free_extent')
        d = self.declare_parameter
        self.ns = d('robot_name', 'robot1').value
        start = unflat(list(d('start_poses', [0.0, 0.0, 0.0]).value))
        lead = start[int(d('formation_leader_slot', 0).value)]
        self.frame = bands.Frame(lead[0], lead[1], lead[2])
        self.half_width = float(d('half_width_m', measure.LATERAL_HALF_WIDTH_M).value)
        self.sensor = tuple(float(v) for v in d('sensor_in_base', list(logic.LIDAR_IN_BASE)).value)
        rate = float(d('rate_hz', 1.0).value)
        if rate <= 0 or self.half_width <= 0:
            raise ValueError('rate_hz and half_width_m must be positive')
        self.scan, self.pose = None, None
        self.pub = self.create_publisher(String, '/team/free_extent', 20)
        self.create_subscription(LaserScan, f'/{self.ns}/scan_filtered', lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_timer(1.0 / rate, self.tick)

    def on_pose(self, msg):
        p = json.loads(msg.data)
        if p['robot'] == self.ns:
            self.pose = (p['x'], p['y'], p['yaw'])

    def tick(self):
        if self.scan is None or self.pose is None:
            return
        s, (x, y, yaw) = self.scan, self.pose
        ext = measure.extents(s.ranges, s.angle_min, s.angle_increment, yaw, self.frame.h, range_min=s.range_min,
                              half_width=self.half_width, lidar=self.sensor)
        front = measure.front_wall(s.ranges, s.angle_min, s.angle_increment, yaw, self.frame.h, s.range_min, self.sensor,
                                   ext['left'], ext['right'])
        u, v = self.frame.uv(x, y)
        t = self.get_clock().now().nanoseconds * 1e-9
        self.pub.publish(String(data=json.dumps({
            'robot': self.ns, 't': round(t, 2), 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 4),
            'seen': [k for k, w in ext.items() if not math.isnan(w)],
            'u': round(u, 3), 'v': round(v, 3), 'wall_m': {k: finite_or_none(w) for k, w in ext.items()},
            'travel_m': {k: finite_or_none(measure.travel_free(ext[k], measure.DIRECTIONS[k], yaw, self.frame.h))
                         for k in ('ahead', 'behind')},
            'front_travel_m': finite_or_none(measure.travel_free(front, 0.0, yaw, self.frame.h))})))


def main():
    rclpy.init()
    node = FreeExtent()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
