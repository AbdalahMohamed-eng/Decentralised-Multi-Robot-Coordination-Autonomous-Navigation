"""Formation metrics from the running simulation.

Sources
  /langrobot/follower_states      controller-side errors (odometry-based)
  /langrobot/leader_state
  /langrobot/ground_truth         tf2_msgs/TFMessage bridged from Gazebo
                                  (/world/<world>/dynamic_pose/info), model poses = truth
  /map                            SLAM map: static-obstacle clearance of each robot's TRUE
                                  footprint to occupied cells (approximate: map resolution 5 cm
                                  and SLAM error; cells within 0.45 m of another robot ignored)

Every ``period`` seconds a row per follower is appended to <output_dir>/<run>/metrics.csv, and
summary.json is rewritten (so it is valid even if the process is killed). Collisions are
checked on Gazebo ground truth with oriented rectangles (robot footprint), not with odometry.
"""
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from langrobot_msgs.msg import FollowerState, LeaderState
from langrobot_formation.leader_state_publisher import yaw_from_quat


def rect(x, y, yaw, length, width, cx=0.0):
    """Corners of a length x width rectangle centred cx ahead of (x, y) along yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for dx, dy in ((length / 2, width / 2), (length / 2, -width / 2),
                   (-length / 2, -width / 2), (-length / 2, width / 2)):
        dx += cx
        pts.append((x + c * dx - s * dy, y + s * dx + c * dy))
    return pts


def rects_overlap(a, b):
    """Separating axis test for two convex quads."""
    for poly in (a, b):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            nx, ny = y2 - y1, x1 - x2
            pa = [nx * px + ny * py for px, py in a]
            pb = [nx * px + ny * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


class MetricsLogger(Node):

    def __init__(self):
        super().__init__('metrics_logger')
        self.robots = list(self.declare_parameter(
            'robots', ['leader'] + [f'follower_{i}' for i in range(1, 7)]).value)
        self.period = self.declare_parameter('period', 0.5).value
        self.length = self.declare_parameter('footprint_length', 0.34).value
        self.width = self.declare_parameter('footprint_width', 0.20).value
        out_root = os.path.expanduser(self.declare_parameter('output_dir', '~/.ros/langrobot_metrics').value)
        self.run_dir = os.path.join(out_root, time.strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.run_dir, exist_ok=True)
        self.csv_file = open(os.path.join(self.run_dir, 'metrics.csv'), 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['sim_time', 'robot', 'status', 'along_err', 'cross_err', 'gap_ahead',
                           'cmd_v', 'leader_age', 'est_x', 'est_y', 'gt_x', 'gt_y', 'loc_err',
                           'leader_v', 'min_pair_dist', 'collision', 'phase'])
        # Swarm mode: /langrobot/mission_phase (DEPLOYMENT/ASSEMBLY/EXPLORATION/COMPLETED);
        # 'formation' when no mission node runs.
        self.phase = 'formation'
        self.by_phase = {}
        self.gt = {}
        self.fs = {}
        self.leader = None
        self.leader_msgs = 0
        self.t0 = None
        self.stats = {r: {'n': 0, 'along_abs_sum': 0.0, 'along_abs_max': 0.0, 'cross_abs_sum': 0.0,
                          'cross_abs_max': 0.0, 'loc_err_max': 0.0, 'status_counts': {}}
                      for r in self.robots if r != 'leader'}
        self.min_pair = math.inf
        self.min_pair_who = ''
        self.collisions = []
        self.leader_dist_start = None
        lx, ly, lyaw = self.declare_parameter('leader_spawn', [0.0, 0.0, 0.0]).value
        self.origin = (float(lx), float(ly), float(lyaw))
        self.occ = None
        self.clearance = {r: math.inf for r in self.robots}
        self.contacts = []
        self.create_subscription(OccupancyGrid, '/map', self._on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TFMessage, '/langrobot/ground_truth', self._on_gt, 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_fs, 50)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 10)
        self.create_subscription(String, '/langrobot/mission_phase', self._on_phase,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(self.period, self._on_timer)
        self.create_timer(10.0, self._log_summary)
        self.get_logger().info(f'Writing metrics to {self.run_dir}')

    def _on_gt(self, msg):
        for t in msg.transforms:
            if t.child_frame_id in self.robots:
                self.gt[t.child_frame_id] = (t.transform.translation.x, t.transform.translation.y,
                                             yaw_from_quat(t.transform.rotation))

    def _on_map(self, msg):
        data = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        iy, ix = np.nonzero(data >= 65)
        r = msg.info.resolution
        o = msg.info.origin.position
        # cell centres in map frame -> world frame (map origin = leader start pose)
        mx, my = o.x + (ix + 0.5) * r, o.y + (iy + 0.5) * r
        ox, oy, oyaw = self.origin
        c, s = math.cos(oyaw), math.sin(oyaw)
        self.occ = np.stack([ox + c * mx - s * my, oy + s * mx + c * my], axis=1)

    def _clearance(self, name, pose):
        """Distance from the robot's true footprint rectangle to the nearest occupied cell."""
        if self.occ is None or len(self.occ) == 0:
            return math.inf
        x, y, yaw = pose
        d = self.occ - np.array([x, y])
        near = d[np.einsum('ij,ij->i', d, d) < 1.5 ** 2]
        for other, p in self.gt.items():  # ignore teammates written into the map
            if other != name and other in self.robots and len(near):
                q = near + np.array([x, y]) - np.array(p[:2])
                near = near[np.einsum('ij,ij->i', q, q) > 0.45 ** 2]
        if len(near) == 0:
            return math.inf
        c, s = math.cos(yaw), math.sin(yaw)
        xr = c * near[:, 0] + s * near[:, 1]
        yr = -s * near[:, 0] + c * near[:, 1]
        dx = np.maximum(np.abs(xr) - self.length / 2, 0.0)
        dy = np.maximum(np.abs(yr) - self.width / 2, 0.0)
        return float(np.min(np.hypot(dx, dy)))

    def _on_phase(self, msg):
        self.phase = msg.data.split(':')[0].strip()

    def _phase_stats(self):
        return self.by_phase.setdefault(self.phase, {'min_pair_dist': math.inf, 'collisions': 0,
                                                     'static_contacts': 0, 'min_static_clearance': math.inf})

    def _on_fs(self, msg):
        self.fs[msg.robot_name] = msg

    def _on_leader(self, msg):
        self.leader = msg
        self.leader_msgs += 1
        if self.leader_dist_start is None:
            self.leader_dist_start = msg.distance_travelled

    def _on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        # Pairwise ground-truth check.
        min_d, who, coll = math.inf, '', []
        names = [r for r in self.robots if r in self.gt]
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = self.gt[names[i]], self.gt[names[j]]
                d = math.hypot(a[0] - b[0], a[1] - b[1])
                if d < min_d:
                    min_d, who = d, f'{names[i]}-{names[j]}'
                if d < self.length + 0.05 and rects_overlap(rect(*a, self.length, self.width),
                                                            rect(*b, self.length, self.width)):
                    coll.append(f'{names[i]}-{names[j]}')
        if min_d < self.min_pair:
            self.min_pair, self.min_pair_who = min_d, who
        ph = self._phase_stats()
        ph['min_pair_dist'] = min(ph['min_pair_dist'], min_d)
        ph['collisions'] += len(coll)
        for c in coll:
            self.collisions.append({'sim_time': round(now, 2), 'pair': c, 'phase': self.phase})
            self.get_logger().error(f'COLLISION (ground truth footprint overlap): {c}')

        for name in names:
            c = self._clearance(name, self.gt[name])
            if c < self.clearance[name]:
                self.clearance[name] = c
            ph['min_static_clearance'] = min(ph['min_static_clearance'], c)
            if c <= 0.0:
                ph['static_contacts'] += 1
                self.contacts.append({'sim_time': round(now, 2), 'robot': name, 'phase': self.phase})
                self.get_logger().error(f'CONTACT with static obstacle (map cell inside true footprint): {name}',
                                        throttle_duration_sec=2.0)
        lv = self.leader.linear_velocity if self.leader else float('nan')
        for name, st in sorted(self.fs.items()):
            gt = self.gt.get(name)
            ex, ey = st.pose.position.x, st.pose.position.y
            loc = math.hypot(ex - gt[0], ey - gt[1]) if gt else float('nan')
            self.csv.writerow([f'{now:.2f}', name, st.status, f'{st.along_track_error:.3f}',
                               f'{st.cross_track_error:.3f}', f'{st.gap_ahead:.3f}',
                               f'{st.cmd_linear_velocity:.3f}', f'{st.leader_state_age:.3f}',
                               f'{ex:.3f}', f'{ey:.3f}',
                               f'{gt[0]:.3f}' if gt else '', f'{gt[1]:.3f}' if gt else '',
                               f'{loc:.3f}', f'{lv:.3f}', f'{min_d:.3f}', int(bool(coll)), self.phase])
            s = self.stats.get(name)
            if s is None:
                continue
            s['status_counts'][str(st.status)] = s['status_counts'].get(str(st.status), 0) + 1
            if st.status in (FollowerState.STATUS_TRACKING, FollowerState.STATUS_HOLDING):
                s['n'] += 1
                a, c = abs(st.along_track_error), abs(st.cross_track_error)
                s['along_abs_sum'] += a
                s['cross_abs_sum'] += c
                s['along_abs_max'] = max(s['along_abs_max'], a)
                s['cross_abs_max'] = max(s['cross_abs_max'], c)
            if math.isfinite(loc):
                s['loc_err_max'] = max(s['loc_err_max'], loc)
        self.csv_file.flush()
        self._write_summary(now)

    def _summary(self, now):
        out = {'run_dir': self.run_dir, 'sim_duration_s': round(now - (self.t0 or now), 1),
               'leader_distance_m': round((self.leader.distance_travelled - self.leader_dist_start), 2)
               if self.leader and self.leader_dist_start is not None else 0.0,
               'min_pairwise_centre_distance_m': round(self.min_pair, 3) if math.isfinite(self.min_pair) else None,
               'min_pair': self.min_pair_who, 'collision_events': len(self.collisions),
               'collisions': self.collisions[:50],
               'min_static_clearance_m': {k: (round(v, 3) if math.isfinite(v) else None)
                                          for k, v in self.clearance.items()},
               'static_contact_events': len(self.contacts), 'static_contacts': self.contacts[:50],
               'by_phase': {k: {kk: (round(vv, 3) if isinstance(vv, float) and math.isfinite(vv) else
                                     (None if isinstance(vv, float) else vv)) for kk, vv in v.items()}
                            for k, v in self.by_phase.items()},
               'followers': {}}
        for name, s in self.stats.items():
            n = max(s['n'], 1)
            out['followers'][name] = {
                'samples_tracking_or_holding': s['n'],
                'along_track_mean_abs_m': round(s['along_abs_sum'] / n, 3),
                'along_track_max_abs_m': round(s['along_abs_max'], 3),
                'cross_track_mean_abs_m': round(s['cross_abs_sum'] / n, 3),
                'cross_track_max_abs_m': round(s['cross_abs_max'], 3),
                'odom_vs_ground_truth_max_m': round(s['loc_err_max'], 3),
                'status_counts': s['status_counts']}
        return out

    def _write_summary(self, now):
        with open(os.path.join(self.run_dir, 'summary.json'), 'w') as f:
            json.dump(self._summary(now), f, indent=2)

    def _log_summary(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        s = self._summary(now)
        worst_cross = max((v['cross_track_max_abs_m'] for v in s['followers'].values()), default=0)
        self.get_logger().info(
            f"t={s['sim_duration_s']}s leader {s['leader_distance_m']} m | min pair dist "
            f"{s['min_pairwise_centre_distance_m']} m ({s['min_pair']}) | collisions "
            f"{s['collision_events']} | static contacts {s['static_contact_events']} | "
            f"worst cross-track {worst_cross} m")


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
