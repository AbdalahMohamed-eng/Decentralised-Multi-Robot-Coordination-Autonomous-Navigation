#!/usr/bin/env python3
"""Starts the team together and applies ONE stop condition, chosen by the parameter stop_rule:

  plateau (default, the 1/2/7 campaign; alloc.PlateauStop): the explored free area of the merged map has not grown
      by more than eps for `window` sim seconds, after at least `min_attempts` goals were attempted.
  completion (alloc.CompletionStop): for completion_ticks consecutive ticks the allocator offered no frontier to any
      idle robot (/team/allocator_status) and no robot was driving.
Either way TIME_LIMIT after time_limit sim seconds. Same rule for any team size. It assigns no goals (that is the
allocator). It also logs a coverage estimate from the merged map (logic.coverage_estimate; approximate, never a
stop condition) and, under stop_rule completion, when the plateau rule would have fired.

Writes <out_dir>/run.json: result, times, the explored-area series and the number of messages."""
import json
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import alloc
import health
from layouts import names
from logic import COMPLETED, TIME_LIMIT, coverage_estimate

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Coordinator(Node):

    def __init__(self):
        super().__init__('team_coordinator')
        self.names = names(self.declare_parameter('n_robots', 1).value)
        self.limit = float(self.declare_parameter('time_limit', 1200.0).value)
        d = self.declare_parameter
        self.stop = alloc.PlateauStop(float(d('plateau_eps_m2', 2.0).value), float(d('plateau_window_s', 180.0).value),
                                      int(d('min_attempts', 5).value))
        self.rule = d('stop_rule', 'plateau').value
        if self.rule not in ('plateau', 'completion'):
            raise ValueError(f'stop_rule must be plateau or completion, got {self.rule!r}')
        self.done = alloc.CompletionStop(int(d('completion_ticks', alloc.COMPLETION_TICKS).value))
        self.alloc_report, self.alloc_report_t, self.plateau_would_fire_s = None, None, None
        self.area, self.attempts, self.series = 0.0, 0, []
        self.estimate = (None, 0, 0)
        self.out_dir = os.path.expanduser(self.declare_parameter('out_dir', '~/.ros/langrobot_mapscale').value)
        self.status, self.t_start, self.wall_start, self.result = {}, None, None, ''
        self.map_msg = None
        # failure handling: a robot silent for lost_s no longer blocks the completion rule; with start_timeout_s > 0 the
        # mission starts without robots that are not ready that long after the first one was (0 = wait for all)
        self.lost_s = float(d('robot_lost_s', health.DEFAULT_LOST_S).value)
        self.start_timeout, self.first_ready, self.missing = float(d('start_timeout_s', 0.0).value), None, []
        self.heard = {}
        self.counts = {k: {n: 0 for n in self.names} for k in ('pose', 'result', 'status', 'map_upload')}
        self.counts['assign'] = 0
        self.create_subscription(String, '/team/status', self.on_status, 200)
        self.create_subscription(String, '/team/pose', lambda m: self.count('pose', m), 200)
        self.create_subscription(String, '/team/result', lambda m: self.count('result', m), 100)
        self.create_subscription(String, '/team/assign', self.on_assign, 100)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(String, '/team/allocator_status', self.on_alloc, 10)
        for n in self.names:
            self.create_subscription(OccupancyGrid, f'/{n}/map', lambda m, k=n: self.bump('map_upload', k), LATCHED)
        self.start_pub = self.create_publisher(String, '/team/start', LATCHED)
        self.stop_pub = self.create_publisher(String, '/team/stop', LATCHED)
        self.create_timer(1.0, self.tick)

    def bump(self, kind, name):
        if self.t_start is not None and not self.result:
            self.counts[kind][name] += 1

    def on_assign(self, msg):
        if 'cancel' not in json.loads(msg.data) and self.t_start is not None and not self.result:
            self.attempts += 1
            self.counts['assign'] += 1

    def on_map(self, msg):
        self.area = alloc.known_free_m2(msg.data, msg.info.resolution)
        self.map_msg = msg

    def on_alloc(self, msg):
        self.alloc_report, self.alloc_report_t = json.loads(msg.data), self.now()

    def count(self, kind, msg):
        self.bump(kind, json.loads(msg.data)['robot'])

    def on_status(self, msg):
        d = json.loads(msg.data)
        self.status[d['robot']], self.heard[d['robot']] = d, self.now()
        self.bump('status', d['robot'])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if self.result:
            return
        if self.t_start is None:
            ready = [n for n in self.names if self.status.get(n, {}).get('ready')]
            if ready and self.first_ready is None:
                self.first_ready = self.now()
            late = bool(ready) and self.start_timeout > 0 and self.now() - self.first_ready >= self.start_timeout
            if len(ready) == len(self.names) or late:
                self.missing = [n for n in self.names if n not in ready]
                if self.missing:
                    self.get_logger().error(f'starting without {self.missing}: not ready after {self.start_timeout} s')
                self.t_start, self.wall_start = self.now(), time.time()
                self.start_pub.publish(String(data='start'))
                self.write()
            return
        t = self.now() - self.t_start
        if not self.series or t - self.series[-1][0] >= 5.0:
            m = self.map_msg
            if m is not None:
                self.estimate = coverage_estimate(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width))
            est = self.estimate[0]
            self.series.append([round(t, 1), round(self.area, 1), self.attempts,
                                None if est is None else round(100 * est, 1)])
        plateau = self.stop.update(t, self.area, self.attempts)
        if plateau and self.plateau_would_fire_s is None:
            self.plateau_would_fire_s = round(t, 1)
        if self.rule == 'plateau':
            rule_fired = 'PLATEAU' if plateau else None
        else:
            now = self.now()
            driving = [bool(self.status.get(n, {}).get('driving', True)) for n in self.names
                       if now - self.heard.get(n, self.t_start) <= self.lost_s]
            complete = self.done.update(self.now(), self.alloc_report, self.alloc_report_t, driving)
            rule_fired = COMPLETED if complete else None
        fired = TIME_LIMIT if t > self.limit else rule_fired
        if fired:
            self.result = fired
            self.stop_pub.publish(String(data=fired))
            self.get_logger().info(f'FINISHED {fired}')
        self.write()

    def write(self):
        os.makedirs(self.out_dir, exist_ok=True)
        now = self.now()
        data = {'result': self.result, 'robots': self.names, 'started_without': self.missing, 't_start': self.t_start, 't_end': round(now, 2),
                'wall_elapsed_s': round(time.time() - self.wall_start, 1), 'time_limit_s': self.limit,
                'stop_rule': {'rule': self.rule, 'eps_m2': self.stop.eps, 'window_s': self.stop.window,
                              'min_attempts': self.stop.min_attempts, 'completion_ticks': self.done.ticks,
                              'completion_counts': 'allocator reports (ticks)'},
                'plateau_would_fire_s': self.plateau_would_fire_s,
                'goal_attempts': self.attempts, 'explored_free_m2': round(self.area, 1),
                'coverage_estimate': {
                    'pct': None if self.estimate[0] is None else round(100 * self.estimate[0], 2),
                    'free_cells': self.estimate[1], 'open_unknown_cells': self.estimate[2],
                    'definition': 'merged map only (no ground truth): known free / (known free + unknown cells in '
                                  'unknown regions touching known free space); approximate, never a stop condition'},
                'explored_series_t_m2_attempts': [s[:3] for s in self.series],
                'series_t_m2_attempts_estimate_pct': self.series,
                'messages_published': self.counts, 'last_status': self.status}
        path = os.path.join(self.out_dir, 'run.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(data, fh, indent=1)
        os.replace(path + '.tmp', path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Coordinator())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
