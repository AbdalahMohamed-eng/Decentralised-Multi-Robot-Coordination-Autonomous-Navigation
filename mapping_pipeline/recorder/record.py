#!/usr/bin/env python3
"""Passive run recorder: logs ground-truth and estimated poses, mission phase and the SLAM map to disk.

    record.py <out_dir>     -> <out_dir>/poses.jsonl, map.npz (last), map_<t>.npz

Subscribes only; publishes nothing. Run inside the same isolated namespace as the simulation
(see record_regress.sh). render.py turns the files into a video afterwards, so no rendering
load is added while the simulation runs.

poses.jsonl, one row per PERIOD:  t, phase,
    p   {robot: [x, y, yaw]}         ground truth, world frame
    pt  {robot: sim time}            time of each ground-truth pose
    e   {robot: [x, y, yaw, time]}   the robot's OWN estimate, map frame (= leader start pose);
                                     missing while the robot reports it is not localised
Estimates come from the state topics the robots publish anyway, so no TF listener is needed:
/langrobot/leader_state (SLAM + odometry) and /langrobot/follower_states (map_to_odom + odometry).
With more than one team (mapping runs) those topics are /langrobot/team_<n>/...; they are picked up
when they appear. They need the workspace to be sourced (langrobot_msgs); without it only ground
truth is recorded.
"""
import json
import math
import os
import re
import signal
import sys

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

try:
    from langrobot_msgs.msg import FollowerState, LeaderState
except ImportError:
    FollowerState = LeaderState = None

PERIOD = 0.2       # [sim s] pose sampling
MAP_PERIOD = 10.0  # [sim s] map snapshots
STALE = 0.5        # [sim s] an older estimate is not written
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# best effort: the publisher never waits for, or resends to, the recorder
LOSSY = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
TEAM_TOPIC = re.compile(r'^/langrobot/team_\d+/(leader_state|follower_states)$')


def robot_names():
    """{robot_id: namespace} from the robot registry: LeaderState carries only the id."""
    try:
        path = os.path.join(get_package_share_directory('langrobot_bringup'), 'config', 'robots.yaml')
        with open(path) as fh:
            return {r['id']: r['namespace'] for r in yaml.safe_load(fh)['robots']}
    except (LookupError, OSError):      # not installed: there is only the one leader then
        return {}


NAMES = robot_names()


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Recorder(Node):

    def __init__(self, out):
        super().__init__('run_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        os.makedirs(out, exist_ok=True)
        self.out = out
        self.fh = open(os.path.join(out, 'poses.jsonl'), 'w', buffering=1)
        self.pose, self.phase, self.last = {}, '', -1.0
        self.pose_t, self.est = {}, {}
        self.last_map = -MAP_PERIOD
        self.create_subscription(TFMessage, '/langrobot/ground_truth', self._gt, 50)
        self.create_subscription(String, '/langrobot/mission_phase', self._phase, LATCHED)
        self.create_subscription(OccupancyGrid, '/map', self._map, LATCHED)
        if LeaderState is None:
            self.get_logger().warn('langrobot_msgs not found: estimated poses are NOT recorded')
        else:
            self.create_subscription(LeaderState, '/langrobot/leader_state', self._leader, LOSSY)
            self.create_subscription(FollowerState, '/langrobot/follower_states', self._follower, LOSSY)
            self.team_topics = set()
            self.create_timer(2.0, self._find_teams)

    def _phase(self, m):
        self.phase = m.data

    def _find_teams(self):
        for topic, _ in self.get_topic_names_and_types():
            match = TEAM_TOPIC.match(topic)
            if match and topic not in self.team_topics:
                self.team_topics.add(topic)
                kind, callback = ((LeaderState, self._leader) if match[1] == 'leader_state'
                                  else (FollowerState, self._follower))
                self.create_subscription(kind, topic, callback, LOSSY)

    def _leader(self, m):
        self._estimate(NAMES.get(m.robot_id, 'leader'), m, m.status != LeaderState.STATUS_NOT_LOCALIZED)

    def _follower(self, m):
        self._estimate(m.robot_name, m, m.status != FollowerState.STATUS_NOT_LOCALIZED)

    def _estimate(self, name, m, localised):
        if not localised:           # the pose in the message is only the last known one
            self.est.pop(name, None)
            return
        p = m.pose.position
        self.est[name] = [round(p.x, 3), round(p.y, 3), round(yaw_of(m.pose.orientation), 3),
                          round(seconds(m.header.stamp), 3)]

    def _gt(self, m):
        t = self.get_clock().now().nanoseconds * 1e-9
        for tr in m.transforms:
            self.pose[tr.child_frame_id] = [round(tr.transform.translation.x, 3),
                                            round(tr.transform.translation.y, 3),
                                            round(yaw_of(tr.transform.rotation), 3)]
            self.pose_t[tr.child_frame_id] = round(seconds(tr.header.stamp) or t, 3)
        if t - self.last >= PERIOD:
            self.last = t
            row = {'t': round(t, 2), 'phase': self.phase, 'p': self.pose, 'pt': self.pose_t,
                   'e': {k: v for k, v in self.est.items() if t - v[3] <= STALE}}
            self.fh.write(json.dumps(row) + '\n')

    def _map(self, m):
        # last map only; origin is in the map frame (= leader start pose)
        o = m.info.origin.position
        t = self.get_clock().now().nanoseconds * 1e-9
        grid = {'data': np.array(m.data, np.int8).reshape(m.info.height, m.info.width),
                'res': m.info.resolution, 'origin': (o.x, o.y), 't': t}
        np.savez_compressed(os.path.join(self.out, 'map.npz'), **grid)
        if t - self.last_map >= MAP_PERIOD:     # history for coverage over time
            self.last_map = t
            np.savez_compressed(os.path.join(self.out, f'map_{int(t):06d}.npz'), **grid)


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Recorder(sys.argv[1])
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(1))
    while rclpy.ok() and not stop:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.fh.close()


if __name__ == '__main__':
    main()
