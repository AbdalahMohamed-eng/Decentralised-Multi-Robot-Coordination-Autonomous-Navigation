#!/usr/bin/env python3
"""Known-spawn-pose map fusion. /<robot>/map (local grids) -> /map (frame 'map', transient local).

No feature matching and no cross-robot loop closure: each grid is placed with the robot's spawn
pose. Occupied over free over unknown.

Parameters: n_robots; start_poses [x1, y1, yaw1, ...] (spawn poses, from the launch file; the same list as
the spawner and the spawn TF; the one prior of the stack); out_dir (merger.json: time per merge); planning_map
(default false): also publish /map_planning, logic.gap_fill of the merged canvas at the FULL canvas size, for Nav2,
the explorer and the allocator's reachability only. /map is unchanged.
clear_no_return (default false; only with planning_map): /map_planning also marks free the unknown cells along each
robot's no-return rays (+inf in /<robot>/scan AND /<robot>/scan_filtered) up to logic.NO_RETURN_RANGE, from the
sensor pose in TF 'map' (SLAM estimate + known spawn pose), never through a cell occupied in /map
(logic.clear_no_return). SIMULATION ASSUMPTION (see README / METRICS.md). /map, SLAM input and scoring unchanged.
Canvas: no bounds and nothing per world. logic.grow_canvas: the union of the local map extents, growing, never
shrinking, on a lattice anchored at the map frame origin. /map is the known part of it (logic.grow_crop)."""
import json
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from layouts import names, unflat
from logic import CANVAS_RES, NO_RETURN_RANGE, clear_no_return, compose2d, cut_out, gap_fill, grow_canvas, grow_crop, local_extent, resample_into

SCAN_CACHE = 20                 # raw scans kept per robot (4 s at 5 Hz) until the filtered copy arrives
MAX_MAP_ODOM_AGE_S = 0.5        # [s] leader_nav2_params.yaml transform_tolerance: the staleness Nav2 itself accepts
PENDING_MAX_S = 2.0             # [s] of newer scans a scan may wait for its TF before it is skipped (TF cache 10 s)
DEFAULT_SCAN_PERIOD_S = 0.2     # [s] measured 4.8 Hz (u4 evidence.txt, topic hz scan_filtered); replaced by the measured period
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Merger(Node):

    def __init__(self):
        super().__init__('map_merger')
        d = self.declare_parameter
        n = d('n_robots', 1).value
        self.names = names(n)
        raw = d('start_poses', Parameter.Type.DOUBLE_ARRAY).value     # required: no default pose
        if raw is None:
            raise ValueError('parameter start_poses is required')
        start = unflat(raw)
        if len(start) != n:
            raise ValueError(f'start_poses holds {len(start)} poses for {n} robots')
        self.poses = dict(zip(self.names, start, strict=True))
        self.origin, self.size = None, None
        self.box = None                    # canvas (r0, r1, c0, c1) in absolute lattice cells (logic.grow_canvas)
        # DIAGNOSTIC ONLY (owner, 2026-12-19: growing vs old fixed canvas): [x0, y0, width, height in cells], given on
        # the command line; [] (default) = the growing canvas. A fixed canvas is a per-world bound: never in a result.
        fixed = [float(v) for v in d('diagnostic_fixed_canvas', [0.0]).value]
        self.fixed_box = None
        if len(fixed) == 4:
            c0, r0 = int(round(fixed[0] / CANVAS_RES)), int(round(fixed[1] / CANVAS_RES))
            self.fixed_box = (r0, r0 + int(fixed[3]), c0, c0 + int(fixed[2]))
        self.out_dir = os.path.expanduser(d('out_dir', '').value)
        self.planning = bool(d('planning_map', False).value)
        self.merge_ms, self.plan_ms, self.plan_filled = [], [], 0
        self.no_return = bool(d('clear_no_return', False).value)
        # a ray without a return is free only as far as the sensor sees (config/sensors.yaml range)
        self.nr_range = min(NO_RETURN_RANGE, float(d('no_return_range', NO_RETURN_RANGE).value))
        if self.no_return and not self.planning:
            raise ValueError('clear_no_return needs planning_map')
        # no_return_free (robots with a camera): a ray that saw nothing makes /map free too, not only /map_planning. slam_toolbox gives a map the
        # size of what it has HIT: in the factory nothing stood within 6 m of the start places, all seven maps stayed 0 x 0, there was no merged
        # map and nobody ever got ready (n7_pictures_check2_nostart2 2026-12-23). at: where each sensor was last, the canvas reaches round it
        self.nr_free = bool(d('no_return_free', False).value)
        if self.nr_free and not self.no_return:
            raise ValueError('no_return_free needs clear_no_return')
        self.at = {name: tuple(p[:2]) for name, p in self.poses.items()} if self.nr_free else {}
        self.nr_layer, self.nr_rays, self.nr_scans, self.nr_cleared, self.occupied = None, 0, 0, 0, None
        self.nr_skip = {'before_first_merge': 0, 'no_raw_pair': 0, 'no_tf': 0}
        self.nr_pose_source = {'map_at_stamp': 0, 'odom_composed': 0, 'map_odom_too_old': 0}
        self.nr_pending = []               # [(robot, filtered scan, raw ranges, stamp)] waiting for their TF
        self.nr_map_odom_age = []          # [s] scan stamp - latest map -> odom stamp, for odom_composed poses
        self.get_logger().info(f'growing canvas, start poses {self.poses}')
        self.local, self.crop = {}, None
        for name in self.names:
            self.create_subscription(OccupancyGrid, f'/{name}/map',
                                     lambda m, k=name: self.local.__setitem__(k, m), LATCHED)
        self.pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        if self.no_return:
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.raw = {name: [] for name in self.names}           # [(stamp, ranges)] until the filtered copy arrives
            for name in self.names:
                self.create_subscription(LaserScan, f'/{name}/scan', lambda s, k=name: self.on_raw(k, s),
                                         qos_profile_sensor_data)
                self.create_subscription(LaserScan, f'/{name}/scan_filtered', lambda s, k=name: self.on_filtered(k, s),
                                         qos_profile_sensor_data)
        self.plan_pub = self.create_publisher(OccupancyGrid, '/map_planning', LATCHED) if self.planning else None
        self.create_timer(1.0, self.publish)

    @staticmethod
    def stamp(s):
        return s.header.stamp.sec + s.header.stamp.nanosec * 1e-9

    def on_raw(self, name, scan):
        cache = self.raw[name]
        cache.append((self.stamp(scan), scan.ranges))
        del cache[:-SCAN_CACHE]

    def pair(self, name, t):
        """Raw scan nearest to t within half a scan period (the period measured from the raw stamps)."""
        cache = self.raw[name]
        if not cache:
            return None
        stamps = [c[0] for c in cache]
        period = float(np.median(np.diff(stamps))) if len(stamps) > 2 else DEFAULT_SCAN_PERIOD_S
        k = int(np.argmin([abs(s - t) for s in stamps]))
        if abs(stamps[k] - t) > 0.5 * period:
            return None
        return cache.pop(k)[1]

    @staticmethod
    def pose2d(tf):
        q, p = tf.transform.rotation, tf.transform.translation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def sensor_pose(self, name, frame, t, stamp_msg):
        """Sensor pose in 'map' for a scan stamped t: map -> frame at the stamp if TF has it; otherwise
        odom -> frame at the stamp (odometry TF, high rate) composed with the LATEST map -> odom (the SLAM correction,
        which changes slowly; its age is recorded). None if neither is available."""
        when = rclpy.time.Time.from_msg(stamp_msg)
        try:
            pose = self.pose2d(self.tf.lookup_transform('map', frame, when))
            self.nr_pose_source['map_at_stamp'] += 1
            return pose
        except TransformException:
            pass
        try:
            odom_sensor = self.tf.lookup_transform(f'{name}/odom', frame, when)
            map_odom = self.tf.lookup_transform('map', f'{name}/odom', rclpy.time.Time())
        except TransformException:
            return None
        age = t - (map_odom.header.stamp.sec + map_odom.header.stamp.nanosec * 1e-9)
        if age > MAX_MAP_ODOM_AGE_S:
            # a stale SLAM correction would place the cleared rays wrongly (phase2_final n7: up to 117 s old)
            self.nr_pose_source['map_odom_too_old'] += 1
            return None
        self.nr_pose_source['odom_composed'] += 1
        self.nr_map_odom_age.append(age)
        return compose2d(self.pose2d(map_odom), self.pose2d(odom_sensor))

    def on_filtered(self, name, scan):
        if self.nr_layer is None and not self.nr_free:
            self.nr_skip['before_first_merge'] += 1
            return
        t = self.stamp(scan)
        raw = self.pair(name, t)
        if raw is None:
            self.nr_skip['no_raw_pair'] += 1
            return
        self.nr_pending.append((name, scan, raw, t))
        if self.nr_layer is not None:                                 # else: the first merge makes the layer, then they are used
            self.drain_pending()

    def drain_pending(self):
        """Clear rays of the paired scans whose pose TF now has. A scan often arrives before the TF of its stamp
        (the merger's single executor is busy merging; phase2_final n2: 69 % of scans had no TF at arrival), so a
        scan waits up to PENDING_MAX_S of newer scans before it counts as skipped for no TF."""
        keep = []
        newest = max((p[3] for p in self.nr_pending), default=0.0)
        for name, scan, raw, t in self.nr_pending:
            pose = self.sensor_pose(name, scan.header.frame_id, t, scan.header.stamp)
            if pose is None:
                if newest - t > PENDING_MAX_S:
                    self.nr_skip['no_tf'] += 1
                else:
                    keep.append((name, scan, raw, t))
                continue
            if self.nr_free:
                self.at[name] = pose[:2]
            self.use_scan(scan, raw, pose)
        self.nr_pending = keep

    def use_scan(self, scan, raw, pose):
        self.nr_scans += 1
        self.nr_rays += clear_no_return(self.nr_layer, self.occupied, raw, scan.ranges, scan.angle_min,
                                        scan.angle_increment, pose, self.origin, max_range=self.nr_range)

    def regrow_layer(self, old_box):
        """Keep the no-return layer on the canvas lattice when the canvas grows."""
        R0, R1, C0, C1 = self.box                                    # noqa: N806
        new = np.zeros((R1 - R0, C1 - C0), bool)
        if self.nr_layer is not None and old_box is not None:
            r0, r1, c0, c1 = old_box
            new[r0 - R0:r1 - R0, c0 - C0:c1 - C0] = self.nr_layer
        self.nr_layer = new

    def publish(self):
        if not self.local:
            return
        t0 = time.perf_counter()
        old_box = self.box
        extents = [local_extent(m.info.width, m.info.height, m.info.resolution,
                                (m.info.origin.position.x, m.info.origin.position.y), self.poses[name])
                   for name, m in self.local.items() if m.info.width and m.info.height]
        extents += [(x - self.nr_range, x + self.nr_range, y - self.nr_range, y + self.nr_range) for x, y in self.at.values()]
        self.box = self.fixed_box or grow_canvas(extents, self.box)
        if self.box is None:
            return                                                    # nobody has seen anything yet
        R0, R1, C0, C1 = self.box                                   # noqa: N806 (absolute lattice cells)
        self.origin, self.size = (round(C0 * CANVAS_RES, 6), round(R0 * CANVAS_RES, 6)), (C1 - C0, R1 - R0)
        canvas = np.full((self.size[1], self.size[0]), -1, np.int8)
        for name, m in self.local.items():
            data = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
            o = m.info.origin.position
            resample_into(canvas, data, m.info.resolution, (o.x, o.y), self.poses[name], CANVAS_RES, self.origin)
        if self.no_return:
            if self.box != old_box or self.nr_layer is None:
                self.regrow_layer(old_box)
            self.occupied = canvas >= 65                             # rays stop before /map obstacles
            if self.nr_free:
                self.drain_pending()
                canvas[(canvas < 0) & self.nr_layer] = 0              # /map evidence wins here too
        rows, cols = np.nonzero(canvas >= 0)
        self.crop = grow_crop(rows + R0, cols + C0, self.crop)        # absolute cells: stable while the canvas grows
        if self.crop is None:
            return
        r0, r1, c0, c1 = self.crop
        out = OccupancyGrid()
        out.header.frame_id, out.header.stamp = 'map', self.get_clock().now().to_msg()
        out.info.resolution = CANVAS_RES
        out.info.width, out.info.height = c1 - c0, r1 - r0
        out.info.origin.position.x = round(c0 * CANVAS_RES, 6)
        out.info.origin.position.y = round(r0 * CANVAS_RES, 6)
        out.info.origin.orientation.w = 1.0
        out.data = cut_out(canvas, self.box, self.crop).ravel().tolist()
        self.pub.publish(out)
        self.merge_ms.append(1000 * (time.perf_counter() - t0))
        if self.planning:
            t1 = time.perf_counter()
            source = canvas
            if self.no_return:
                source = canvas.copy()
                cleared = (canvas < 0) & self.nr_layer                  # unknown cells only: /map evidence wins
                source[cleared] = 0
                self.nr_cleared = int(cleared.sum())
            filled, self.plan_filled = gap_fill(source)
            plan = OccupancyGrid()
            plan.header = out.header
            plan.info.resolution = CANVAS_RES
            plan.info.width, plan.info.height = self.size
            plan.info.origin.position.x, plan.info.origin.position.y = self.origin
            plan.info.origin.orientation.w = 1.0
            plan.data = filled.ravel().tolist()
            self.plan_pub.publish(plan)
            self.plan_ms.append(1000 * (time.perf_counter() - t1))
        if self.out_dir and len(self.merge_ms) % 10 == 0:
            self.write()

    def write(self):
        """merger.json: time from the first resample to publish (inclusive), per merge."""
        t = sorted(self.merge_ms)
        data = {'merges': len(t), 'mean_ms': round(sum(t) / len(t), 1), 'p95_ms': round(t[int(0.95 * (len(t) - 1))], 1),
                'max_ms': round(t[-1], 1), 'canvas_origin': self.origin, 'canvas_size': self.size,
                'start_poses': self.poses, 'planning_map': self.planning,
                'diagnostic_fixed_canvas': self.fixed_box is not None}
        if self.plan_ms:
            p = sorted(self.plan_ms)
            data['planning_map_ms'] = {'n': len(p), 'mean_ms': round(sum(p) / len(p), 1), 'max_ms': round(p[-1], 1),
                                       'last_filled_cells': self.plan_filled}
        if self.no_return:
            data['clear_no_return'] = {'rays_used': self.nr_rays, 'scans_used': self.nr_scans,
                                       'scans_skipped': dict(self.nr_skip),
                                       'pose_source': dict(self.nr_pose_source),
                                       'map_odom_age_s': ({'mean': round(float(np.mean(self.nr_map_odom_age)), 3),
                                                           'max': round(float(np.max(self.nr_map_odom_age)), 3)}
                                                          if self.nr_map_odom_age else None),
                                       'last_cleared_cells': self.nr_cleared, 'range_m': self.nr_range}
        os.makedirs(self.out_dir, exist_ok=True)
        path = os.path.join(self.out_dir, 'merger.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(data, fh, indent=1)
        os.replace(path + '.tmp', path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Merger())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
