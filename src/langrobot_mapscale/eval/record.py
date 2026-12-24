#!/usr/bin/env python3
"""Passive recorder for scoring (reads ground truth; never part of the mapping stack).

    record.py <run_dir> <n> [--bandwidth]
        ->  truth.csv, estimate.csv, maps.npz, coverage_maps/ (merged, every 5 sim s),
            robot_maps/ (every robot's own local map, every 5 sim s), safety_events.jsonl,
            explorer_states.csv (every explorer state change seen on /team/status, receive time in sim s;
                                 COMMS_DOWN from the last receipt when a robot is silent for COMMS_GAP_S)
        --bandwidth: bandwidth.csv, serialized bytes and messages per topic per 5 sim s, measured at THIS subscriber
            (CDR payload size; no DDS/UDP overhead, no fan-out to other subscribers). Off by default: the extra
            subscriptions (every /robotK/scan) add CPU load to the measured run.
"""
import json
import math
import os
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from langrobot_msgs.msg import SafetyStatus

SNAP_S = 5          # [sim s] snapshot interval of the merged and the per-robot maps
COMMS_GAP_S = 2.0   # [sim s] no explorer status for this long = comms down (explorer reports at 2 Hz: 4 missed)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):

    def __init__(self, out, n, bandwidth=False):
        super().__init__('mapscale_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        os.makedirs(os.path.join(out, 'coverage_maps'), exist_ok=True)
        os.makedirs(os.path.join(out, 'robot_maps'), exist_ok=True)
        self.out = out
        self.names = [f'robot{i}' for i in range(1, n + 1)]
        self.truth = open(os.path.join(out, 'truth.csv'), 'w', buffering=1)
        self.truth.write('t,robot,x,y,yaw\n')
        self.est = open(os.path.join(out, 'estimate.csv'), 'w', buffering=1)
        self.est.write('t,robot,x,y,yaw\n')
        # SLAM correction lag per robot: sim now - stamp of the newest map -> robotK/odom (the staleness that Nav2's
        # transform_tolerance, 0.5 s, judges). Summarised by eval/tf_lag.py.
        self.lag = open(os.path.join(out, 'tf_lag.csv'), 'w', buffering=1)
        self.lag.write('t,robot,lag_s\n')
        self.events = open(os.path.join(out, 'safety_events.jsonl'), 'w', buffering=1)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.maps, self.status, self.snap = {}, {}, -1
        self.create_subscription(TFMessage, '/eval/ground_truth', self.on_truth, 500)
        self.create_subscription(OccupancyGrid, '/map', lambda m: self.maps.__setitem__('merged', m), LATCHED)
        for ns in self.names:
            self.create_subscription(OccupancyGrid, f'/{ns}/map',
                                     lambda m, k=ns: self.maps.__setitem__(k, m), LATCHED)
            self.create_subscription(SafetyStatus, f'/{ns}/safety_status',
                                     lambda m, k=ns: self.on_safety(k, m), 50)
        self.states = open(os.path.join(out, 'explorer_states.csv'), 'w', buffering=1)
        self.states.write('t,robot,state\n')
        self.last_state, self.last_heard = {}, {}
        self.create_subscription(String, '/team/status', self.on_status, 200)
        self.bw, self.bw_bucket = {}, None
        if bandwidth:
            self.bw_file = open(os.path.join(out, 'bandwidth.csv'), 'w', buffering=1)
            self.bw_file.write('t_bucket,topic,messages,bytes\n')
            topics = [('/map', OccupancyGrid, LATCHED), ('/team/pose', String, 200), ('/team/status', String, 200),
                      ('/team/assign', String, 100), ('/team/frontiers', String, 10),
                      ('/team/allocator_status', String, 10)]
            for ns in self.names:
                topics += [(f'/{ns}/map', OccupancyGrid, LATCHED), (f'/{ns}/scan', LaserScan, qos_profile_sensor_data)]
            for topic, kind, qos in topics:
                self.create_subscription(kind, topic, lambda raw, k=topic: self.on_raw(k, raw), qos, raw=True)
        self.create_timer(0.2, self.sample)

    def on_status(self, msg):
        d = json.loads(msg.data)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.last_heard[d['robot']] = now
        if d.get('state') != self.last_state.get(d['robot']):
            self.last_state[d['robot']] = d.get('state')
            self.states.write(f"{now:.2f},{d['robot']},{d.get('state')}\n")

    def check_silence(self, now):
        """A robot whose status has not arrived for COMMS_GAP_S is logged as COMMS_DOWN (from the last receipt)."""
        for ns, t in self.last_heard.items():
            if now - t > COMMS_GAP_S and self.last_state.get(ns) != 'COMMS_DOWN':
                self.last_state[ns] = 'COMMS_DOWN'
                self.states.write(f'{t:.2f},{ns},COMMS_DOWN\n')

    def on_raw(self, topic, raw):
        bucket = int(self.get_clock().now().nanoseconds * 1e-9 // SNAP_S) * SNAP_S
        if bucket != self.bw_bucket:
            self.flush_bandwidth()
            self.bw_bucket = bucket
        m, b = self.bw.get(topic, (0, 0))
        self.bw[topic] = (m + 1, b + len(raw))

    def flush_bandwidth(self):
        if self.bw_bucket is not None:
            for topic, (m, b) in sorted(self.bw.items()):
                self.bw_file.write(f'{self.bw_bucket},{topic},{m},{b}\n')
        self.bw = {}

    def on_truth(self, msg):
        for tr in msg.transforms:
            s = tr.header.stamp
            t = tr.transform.translation
            self.truth.write(f'{s.sec + s.nanosec * 1e-9:.3f},{tr.child_frame_id},{t.x:.4f},{t.y:.4f},'
                             f'{yaw_of(tr.transform.rotation):.4f}\n')

    def on_safety(self, ns, m):
        if m.status != self.status.get(ns):
            self.status[ns] = m.status
            self.events.write(json.dumps({'t': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 'robot': ns,
                                          'status': int(m.status), 'detail': m.detail}) + '\n')

    def sample(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.check_silence(now)
        for ns in self.names:
            try:
                e = self.tf.lookup_transform('map', f'{ns}/base_footprint', rclpy.time.Time()).transform
            except TransformException:
                continue
            self.est.write(f'{now:.3f},{ns},{e.translation.x:.4f},{e.translation.y:.4f},{yaw_of(e.rotation):.4f}\n')
            try:
                s = self.tf.lookup_transform('map', f'{ns}/odom', rclpy.time.Time()).header.stamp
                self.lag.write(f'{now:.3f},{ns},{now - (s.sec + s.nanosec * 1e-9):.3f}\n')
            except TransformException:
                pass
        if int(now // SNAP_S) != self.snap and self.maps:
            self.snap = int(now // SNAP_S)
            self.save(os.path.join(self.out, 'coverage_maps', f'{int(now):06d}.npz'), ['merged'])
            self.save(os.path.join(self.out, 'robot_maps', f'{int(now):06d}.npz'), self.names)
            if self.snap % 6 == 0:
                self.save(os.path.join(self.out, 'maps.npz'))

    def save(self, path, keys=None):
        data = {}
        for k, m in self.maps.items():
            if keys and k not in keys:
                continue
            o = m.info.origin.position
            if len(m.data) != m.info.height * m.info.width:          # one bad message must not end the recording of the whole run
                self.get_logger().error(f'map {k!r}: {len(m.data)} cells for {m.info.height} x {m.info.width}: not saved')
                continue
            data[k] = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
            data[k + '_info'] = np.array([m.info.resolution, o.x, o.y])
        if data:
            np.savez_compressed(path + '.tmp.npz', **data)
            os.replace(path + '.tmp.npz', path)


def main():
    rclpy.init()
    node = Recorder(sys.argv[1], int(sys.argv[2]), '--bandwidth' in sys.argv[3:])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # started with & by the run scripts, SIGINT is ignored by Python: only rclpy reacts (ExternalShutdownException)
        pass
    except RuntimeError:    # rclpy's RCLError: the signal came while the executor was building its wait set
        if rclpy.ok():      # not a shutdown: a real error
            raise
    finally:                # the last map is what score.py scores: save it whatever ended the recording
        node.save(os.path.join(sys.argv[1], 'maps.npz'))
        if node.bw_bucket is not None:
            node.flush_bandwidth()


if __name__ == '__main__':
    main()
