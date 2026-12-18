#!/usr/bin/env python3
"""Wait for a mapping run to end and write $HOME_OUT/result.json (pilot P1: does AMCL on a growing
map keep the followers localised, with no safety hold?).

    pilot_probe.py <wall_timeout_s> <startup_timeout_s>
"""
import collections
import json
import os
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from langrobot_msgs.msg import FollowerState

LATCHED = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FINAL = ('COMPLETED', 'STUCK', 'TIME_LIMIT', 'NO_FRONTIER')
FOLLOWERS = 3
MIN_KNOWN_M2 = 40.0


def main():
    known = [0.0]
    wall_limit, startup_limit = float(sys.argv[1]), float(sys.argv[2])
    rclpy.init()
    node = rclpy.create_node('pilot_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    s = {'phase': '', 'safety': '', 'map': '', 'holds': [], 'events': [], 't_explore': None,
         'status': {}, 'lost': collections.Counter(), 'lost_after_start': collections.Counter()}

    def phase(m):
        if m.data == 'EXPLORING' and s['t_explore'] is None:
            s['t_explore'] = node.get_clock().now().nanoseconds * 1e-9
        s['phase'] = m.data

    def safety(m):
        state = m.data.split('|')[0]
        if state != s['safety'] and state != 'RUN':
            s['holds'].append([round(node.get_clock().now().nanoseconds * 1e-9, 1), m.data])
        s['safety'] = state

    def follower(m):
        if m.status == FollowerState.STATUS_NOT_LOCALIZED and s['status'].get(m.robot_name) != m.status:
            s['lost'][m.robot_name] += 1
            if s['t_explore'] is not None:
                s['lost_after_start'][m.robot_name] += 1
        s['status'][m.robot_name] = m.status

    def grid(m):
        known[0] = sum(1 for v in m.data if v >= 0) * m.info.resolution ** 2
        s['map'] = f'{m.info.width * m.info.resolution:.0f}x{m.info.height * m.info.resolution:.0f} m, {known[0]:.0f} m2 known'

    node.create_subscription(String, '/langrobot/mission_phase', phase, LATCHED)
    node.create_subscription(String, '/langrobot/safety_state', safety, 10)
    node.create_subscription(String, '/langrobot/fleet_events', lambda m: s['events'].append(m.data), LATCHED)
    node.create_subscription(FollowerState, '/langrobot/follower_states', follower, 50)
    node.create_subscription(OccupancyGrid, '/langrobot/merged_map', grid, LATCHED)

    t0, next_print, why = time.time(), 0.0, 'wall-time limit'
    while time.time() - t0 < wall_limit:
        rclpy.spin_once(node, timeout_sec=0.2)
        wall = time.time() - t0
        sim = node.get_clock().now().nanoseconds * 1e-9
        if wall >= next_print:
            next_print = wall + 30.0
            print(f'wall {wall:5.0f} sim {sim:6.1f} phase {s["phase"]} safety {s["safety"]} map {s["map"]} '
                  f'followers {s["status"]}', flush=True)
        if s['phase'] in FINAL:
            why = s['phase']
            break
        if s['t_explore'] is None and wall > startup_limit:
            why = 'never started exploring'
            break

    try:
        with open(os.path.join(os.environ['HOME_OUT'], 'mapping', 'exploration.json')) as fh:
            goals = json.load(fh)['goals']
    except OSError:
        goals = []
    checks = {'ended_normally': why in ('COMPLETED', 'TIME_LIMIT'), 'no_safety_hold': not s['holds'],
              'a_goal_succeeded': any(g.get('result') == 'SUCCEEDED' for g in goals),
              'all_followers_localised': sum(v != FollowerState.STATUS_NOT_LOCALIZED
                                             for v in s['status'].values()) == FOLLOWERS,
              'map_grew': known[0] >= MIN_KNOWN_M2}
    result = {'pass': all(checks.values()), 'checks': checks, 'goals': len(goals),
              'end': why, 't_explore_sim': s['t_explore'], 'map': s['map'], 'safety_holds': s['holds'],
              'not_localised_episodes': dict(s['lost']), 'not_localised_after_start': dict(s['lost_after_start']),
              'events': s['events'][-30:], '_sim_time_s': round(node.get_clock().now().nanoseconds * 1e-9, 1),
              '_wall_time_s': round(time.time() - t0, 1)}
    with open(os.path.join(os.environ['HOME_OUT'], 'result.json'), 'w') as fh:
        json.dump(result, fh, indent=1)
    print(json.dumps(result, indent=1))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
