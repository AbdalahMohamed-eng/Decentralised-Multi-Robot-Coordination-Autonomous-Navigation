#!/usr/bin/env python3
"""Odometry of a robot without scan matching: wheel way + gyro (deadreckon.WheelGyro), the heading corrected by the walls in view
(wallheading.WallHeading) and the place by the distance to walls that this robot or a teammate has seen before (wallplace.WallPlace). Thin node;
replaces imu_bias.py + robot_localization for depth cameras (ADR 0004, ADR 0010).

  in : wheels  nav_msgs/Odometry (ackermann_controller), imu  sensor_msgs/Imu, and with wall_heading: scan  sensor_msgs/LaserScan and
       /team/wall_direction and, with wall_place, /team/walls from the teammates
  out: odom_filtered  nav_msgs/Odometry, TF <robot>/odom -> <robot>/base_footprint, both with the time stamp of the wheel message;
       /team/wall_direction  geometry_msgs/Vector3Stamped, 1 Hz: frame_id = robot, x = direction of the walls in the map frame [rad] as THIS robot has measured
                             it itself, y = its standard deviation; everybody works with the weighted mean of all
       /team/walls  std_msgs/String JSON {robot, walls: [[x1, y1, x2, y2, front x, front y, sd], ...]}, every 2 s: the walls this robot has stored, map [m]
Parameters: odom_frame, base_frame, robot_name, wall_heading (default false), wall_place (default false; needs wall_heading), start_x, start_y [m],
start_yaw [rad], sensor_in_base [x, y, yaw], range [min, max].
Without wheel messages nothing is published: the pose gets old and the consumers stop the robot. Without gyro for GYRO_STALE_S the heading would be
wrong in the next curve, so then nothing is published either."""
import json
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

import deadreckon
import numpy as np
import wallheading
import wallplace

GYRO_STALE_S = 0.5            # [s]
SAY_CHANGE = math.radians(0.1)    # the log names the direction of the walls again when it has changed by this
TELL_WALLS_S = 2.0            # [s] a teammate that hears nothing goes on with what it knows


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class WheelGyroOdometry(Node):

    def __init__(self):
        super().__init__('wheel_gyro_odometry')
        p = self.declare_parameter
        self.odom_frame, self.base_frame = p('odom_frame', 'odom').value, p('base_frame', 'base_footprint').value
        self.sensor = [float(v) for v in p('sensor_in_base', [0.0, 0.0, 0.0]).value]
        self.range = [float(v) for v in p('range', [0.3, 6.0]).value]
        self.odo = deadreckon.WheelGyro()
        self.me, self.start_yaw = p('robot_name', '').value, float(p('start_yaw', 0.0).value)
        self.start = (float(p('start_x', 0.0).value), float(p('start_y', 0.0).value))
        self.walls = wallheading.WallHeading() if p('wall_heading', False).value else None
        self.places = wallplace.WallPlace() if p('wall_place', False).value and self.walls else None
        self.gyro_t, self.reported, self.told, self.moved = None, False, None, (0.0, 0.0)
        self.pub = self.create_publisher(Odometry, 'odom_filtered', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'wheels', self.on_wheels, qos_profile_sensor_data)
        if self.walls:
            self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
            self.team = self.create_publisher(Vector3Stamped, '/team/wall_direction', 10)
            self.create_subscription(Vector3Stamped, '/team/wall_direction', self.on_team, 10)
            self.create_timer(1.0, self.tell_team)
        if self.places:
            self.team_walls = self.create_publisher(String, '/team/walls', 10)
            self.create_subscription(String, '/team/walls', self.on_walls, 10)
            self.create_timer(TELL_WALLS_S, self.tell_walls)

    def on_imu(self, msg):
        self.gyro_t = seconds(msg.header.stamp)
        self.odo.on_gyro(self.gyro_t, msg.angular_velocity.z)
        if not self.reported and self.odo.bias.learned_s >= deadreckon.gyrobias.AVERAGE_S:
            self.reported = True
            self.get_logger().info(f'gyro yaw bias {self.odo.bias.bias:.5f} rad/s removed')

    def on_wheels(self, msg):
        t, p = seconds(msg.header.stamp), msg.pose.pose.position
        if self.gyro_t is None or t - self.gyro_t > GYRO_STALE_S:
            self.get_logger().error('no gyro: no odometry published, the robot must stand still', throttle_duration_sec=5.0)
            return
        x, y, yaw = self.odo.on_wheels(t, p.x, p.y, msg.twist.twist.linear.x)
        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = msg.header.stamp, self.odom_frame, self.base_frame
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        out.twist.twist.linear.x = msg.twist.twist.linear.x
        out.twist.twist.linear.y = self.odo.rate * self.odo.axle
        out.twist.twist.angular.z = self.odo.rate
        self.pub.publish(out)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = out.header, self.base_frame
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = out.pose.pose.orientation
        self.tf.sendTransform(tf)

    def on_scan(self, msg):
        t = seconds(msg.header.stamp)
        if self.gyro_t is None or not -0.2 < self.gyro_t - t < deadreckon.KEEP_S:
            return                                                  # no heading for this scan: do not guess
        turned = self.odo.turned - self.moved[1]
        way = self.odo.way - self.moved[0]
        self.walls.moved(way, turned)
        self.moved = (self.odo.way, self.odo.turned)
        r = np.asarray(msg.ranges, float)
        a = msg.angle_min + msg.angle_increment * np.arange(r.size) + self.sensor[2]
        ok = np.isfinite(r) & (r >= self.range[0]) & (r <= self.range[1])
        pts = np.column_stack([self.sensor[0] + r[ok] * np.cos(a[ok]), self.sensor[1] + r[ok] * np.sin(a[ok])])
        self.odo.turn(self.walls.look(self.odo.heading(t), pts))
        if self.places:
            self.places.moved(way)
            here = self.odo.place(t)
            if here is not None and self.walls.w is not None:
                c, s = math.cos(self.start_yaw), math.sin(self.start_yaw)
                there = (self.start[0] + c * here[0] - s * here[1], self.start[1] + s * here[0] + c * here[1])
                dx, dy = self.places.look(there, self.start_yaw + self.odo.heading(t), self.start_yaw + self.walls.w, [q[3] for q in self.walls.pieces])
                self.odo.shift(c * dx + s * dy, -s * dx + c * dy)

    def on_walls(self, msg):
        try:
            d = json.loads(msg.data)
            if d['robot'] != self.me:
                self.places.from_rows(d['robot'], d['walls'])
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warning(f'/team/walls: message not used: {e}', throttle_duration_sec=10.0)

    def tell_walls(self):
        self.team_walls.publish(String(data=json.dumps({'robot': self.me, 'walls': self.places.to_rows()})))

    def on_team(self, msg):
        if msg.header.frame_id != self.me:
            self.walls.tell(wallheading.quarter(msg.vector.x - self.start_yaw), msg.vector.y, msg.header.frame_id)

    def tell_team(self):
        if self.walls.w is not None and (self.told is None or abs(wallheading.quarter(self.walls.w - self.told)) > SAY_CHANGE):
            self.told = self.walls.w
            own = 'none'
            if self.walls.own is not None:
                own = f'{math.degrees(wallheading.quarter(self.walls.own[0] + self.start_yaw)):.2f} deg (+- {math.degrees(self.walls.sd):.2f})'
            self.get_logger().info(f'walls run at {math.degrees(wallheading.quarter(self.told + self.start_yaw)):.2f} deg in the map; '
                                   f'own measurement {own}, heard from {len(self.walls.team)}')
        if self.walls.own is None:
            return
        out = Vector3Stamped()
        out.header.stamp, out.header.frame_id = self.get_clock().now().to_msg(), self.me
        out.vector.x, out.vector.y = wallheading.quarter(self.walls.own[0] + self.start_yaw), self.walls.sd
        self.team.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(WheelGyroOdometry())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
