#!/usr/bin/env python3
"""Passive recorder for scoring (reads ground truth; never part of the mapping stack).

    record.py <out_dir>  ->  trajectory.csv, safety_events.jsonl
"""
import json
import math
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from langrobot_msgs.msg import SafetyStatus


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):

    def __init__(self, out):
        super().__init__('stage1_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        os.makedirs(out, exist_ok=True)
        self.traj = open(os.path.join(out, 'trajectory.csv'), 'w', buffering=1)
        self.traj.write('t,true_x,true_y,true_yaw,est_x,est_y,est_yaw\n')
        self.events = open(os.path.join(out, 'safety_events.jsonl'), 'w', buffering=1)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.status = None
        self.create_subscription(TFMessage, '/eval/ground_truth', self.on_truth, 100)
        self.create_subscription(SafetyStatus, '/leader/safety_status', self.on_safety, 50)

    def on_truth(self, msg):
        for tr in msg.transforms:
            s = tr.header.stamp
            row = [s.sec + s.nanosec * 1e-9, tr.transform.translation.x, tr.transform.translation.y,
                   yaw_of(tr.transform.rotation)]
            try:
                e = self.tf.lookup_transform('map', 'leader/base_footprint', rclpy.time.Time()).transform
                row += [e.translation.x, e.translation.y, yaw_of(e.rotation)]
            except TransformException:
                row += ['', '', '']
            self.traj.write(','.join(f'{v:.4f}' if v != '' else '' for v in row) + '\n')

    def on_safety(self, m):
        if m.status != self.status:
            self.status = m.status
            self.events.write(json.dumps({'t': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                          'status': int(m.status), 'detail': m.detail}) + '\n')


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
