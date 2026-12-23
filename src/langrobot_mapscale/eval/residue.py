#!/usr/bin/env python3
"""EVALUATOR ONLY. Counts, per LiDAR scan, how many returns belong to a teammate, before and after the team filter.

  residue.py <run_dir> <n>   ->  residue.csv (one line per scan), residue.json (summary)

Ground truth (/eval/ground_truth) is used here and nowhere in the stack. A return "belongs to a teammate" when its
end point, computed from the TRUE sensor pose, lies inside the TRUE outline (0.34 x 0.20 m) of another robot, grown by
TOL. Raw = /robotN/scan. Filtered = /robotN/scan_filtered (the scan SLAM and the costmaps see), matched by stamp; the
same ray index in the filtered scan counts as residue when it is finite and still ends inside a teammate outline.
Also counted: filtered returns that were NOT on a teammate in the raw scan but were removed (filter hit a wall), per scan.
"""
import bisect
import json
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

LEN, WID, TOL = 0.34, 0.20, 0.04          # outline [m] and tolerance on a ray end point
NEAR = 1.0                                # [m] teammates closer than this (centre) count as "near"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Residue(Node):

    def __init__(self, out, n):
        super().__init__('mapscale_residue', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out, self.names = out, [f'robot{i}' for i in range(1, n + 1)]
        self.gt = {k: [] for k in self.names}                 # robot -> [(t, x, y, yaw)]
        self.raw = {}                                         # (robot, stamp_ns) -> (ranges, team mask, any)
        self.static = {}
        self.csv = open(os.path.join(out, 'residue.csv'), 'w', buffering=1)
        self.csv.write('t,robot,n_valid,team_raw,team_filtered,wall_removed,teammates_near,teammates_in_view\n')
        self.rows = []
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(TFMessage, '/eval/ground_truth', self.on_truth, 500)
        for ns in self.names:
            self.create_subscription(LaserScan, f'/{ns}/scan', lambda m, k=ns: self.on_raw(k, m),
                                     qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{ns}/scan_filtered', lambda m, k=ns: self.on_filtered(k, m),
                                     qos_profile_sensor_data)

    def on_truth(self, msg):
        for tr in msg.transforms:
            k = tr.child_frame_id
            if k in self.gt:
                s, t = tr.header.stamp, tr.transform.translation
                self.gt[k].append((s.sec + s.nanosec * 1e-9, t.x, t.y, yaw_of(tr.transform.rotation)))
                del self.gt[k][:-400]

    def pose_at(self, k, t):
        h = self.gt[k]
        if len(h) < 2:
            return None
        i = bisect.bisect_left([p[0] for p in h], t)
        if i == 0 or i >= len(h):
            return None                                         # outside the buffered window
        a, b = h[i - 1], h[i]
        f = (t - a[0]) / max(b[0] - a[0], 1e-6)
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dyaw

    def sensor_pose(self, ns, scan, t):
        base = self.pose_at(ns, t)
        if base is None:
            return None
        if scan.header.frame_id not in self.static:
            try:
                tr = self.tf.lookup_transform(f'{ns}/base_footprint', scan.header.frame_id,
                                              rclpy.time.Time()).transform
                self.static[scan.header.frame_id] = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
            except TransformException:
                return None
        ox, oy, oyaw = self.static[scan.header.frame_id]
        c, s = math.cos(base[2]), math.sin(base[2])
        return base[0] + c * ox - s * oy, base[1] + s * ox + c * oy, base[2] + oyaw

    def team_mask(self, ns, scan, sp, t):
        """Boolean per ray: the end point lies inside a teammate's true outline. Also near / in-view teammate counts."""
        r = np.asarray(scan.ranges, float)
        fin = np.isfinite(r) & (r > scan.range_min)
        ang = sp[2] + scan.angle_min + scan.angle_increment * np.arange(r.size)
        ex, ey = sp[0] + np.where(fin, r, 0) * np.cos(ang), sp[1] + np.where(fin, r, 0) * np.sin(ang)
        mask, near, view = np.zeros(r.size, bool), 0, 0
        me = self.pose_at(ns, t)
        for k in self.names:
            if k == ns:
                continue
            p = self.pose_at(k, t)
            if p is None:
                continue
            c, s = math.cos(p[2]), math.sin(p[2])
            dx, dy = ex - p[0], ey - p[1]
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            inside = fin & (np.abs(lx) <= LEN / 2 + TOL) & (np.abs(ly) <= WID / 2 + TOL)
            mask |= inside
            near += math.hypot(p[0] - me[0], p[1] - me[1]) < NEAR
            view += int(inside.any())
        return mask, near, view, fin

    def on_raw(self, ns, scan):
        t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        sp = self.sensor_pose(ns, scan, t)
        if sp is None:
            return
        mask, near, view, fin = self.team_mask(ns, scan, sp, t)
        self.raw[(ns, scan.header.stamp.sec, scan.header.stamp.nanosec)] = (mask, fin, near, view, sp, t)
        if len(self.raw) > 200:
            del self.raw[next(iter(self.raw))]

    def on_filtered(self, ns, scan):
        key = (ns, scan.header.stamp.sec, scan.header.stamp.nanosec)
        raw = self.raw.pop(key, None)
        if raw is None:
            return
        mask, fin, near, view, sp, t = raw
        f = np.asarray(scan.ranges, float)
        if f.size != mask.size:
            return
        kept = np.isfinite(f) & (f > scan.range_min)
        still = int((mask & kept).sum())
        wall_removed = int((fin & ~mask & ~kept).sum())
        row = (round(t, 2), ns, int(fin.sum()), int(mask.sum()), still, wall_removed, near, view)
        self.rows.append(row)
        self.csv.write(','.join(map(str, row)) + '\n')

    def summary(self):
        rows = self.rows
        if not rows:
            return {'scans': 0}
        a = np.array([[r[2], r[3], r[4], r[5], r[6], r[7]] for r in rows], float)
        late = np.array([r[0] for r in rows]) > 35.0            # the filter holds scans back for up to 30 s
        a = a[late] if late.any() else a
        near = a[:, 4] > 0
        out = {'scans': int(len(a)), 'robots': len(self.names),
               'points_per_scan_valid': round(a[:, 0].mean(), 1),
               'team_points_per_scan_raw': round(a[:, 1].mean(), 3),
               'team_points_per_scan_filtered': round(a[:, 2].mean(), 3),
               'fraction_scans_with_team_points_raw': round((a[:, 1] > 0).mean(), 4),
               'fraction_scans_with_team_points_filtered': round((a[:, 2] > 0).mean(), 4),
               'wall_points_removed_per_scan': round(a[:, 3].mean(), 3),
               'fraction_scans_with_teammate_within_1m': round(near.mean(), 4)}
        if near.any():
            out['when_a_teammate_is_within_1m'] = {
                'scans': int(near.sum()),
                'team_points_raw': round(a[near, 1].mean(), 2), 'team_points_filtered': round(a[near, 2].mean(), 2),
                'fraction_with_team_points_filtered': round((a[near, 2] > 0).mean(), 4)}
        raw_sum = a[:, 1].sum()
        out['fraction_of_team_points_surviving'] = round(a[:, 2].sum() / raw_sum, 4) if raw_sum else None
        per = {}
        for r in self.rows:
            if r[0] > 35.0:
                p = per.setdefault(r[1], [0, 0, 0])
                p[0] += 1
                p[1] += r[3]
                p[2] += r[4]
        out['per_robot'] = {k: {'scans': v[0], 'team_raw_per_scan': round(v[1] / v[0], 3),
                                'team_filtered_per_scan': round(v[2] / v[0], 3)} for k, v in sorted(per.items())}
        return out

    def write(self):
        with open(os.path.join(self.out, 'residue.json'), 'w') as fh:
            json.dump(self.summary(), fh, indent=1)


def main():
    rclpy.init()
    node = Residue(sys.argv[1], int(sys.argv[2]))
    node.create_timer(30.0, node.write)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.write()


if __name__ == '__main__':
    main()
