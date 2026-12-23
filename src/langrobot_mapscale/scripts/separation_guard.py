#!/usr/bin/env python3
"""Per-robot inter-robot safety term, between the navigation commands and the ultrasonic supervisor.

  in : /<robot>/cmd_vel_guard_in   TwistStamped  (what the stamper produced from the controller / explorer)
       /team/pose                  JSON          every robot's pose (5 Hz, SLAM + known spawn pose; no ground truth)
  out: /<robot>/cmd_vel_nominal    TwistStamped  (what the ultrasonic supervisor takes as nominal)
       /team/guard                 JSON          one line when the guard acts (rate-limited)
The static-obstacle supervisor is unchanged and stays the last gate. Numbers and reasons: interrobot.py.
Writes guard_<robot>.json (counts, closest approach seen, every action episode)."""
import json
import math
import os

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import String

import interrobot as ir
from layouts import robot_index


POSE_STALE_S = 2.0       # [s] poses come at 5 Hz
STATION_LOST_S = 10.0    # PROVISIONAL [s] 10 missed allocator ticks (it needed up to 5.3 s for one in the runs of 2026-12-21)


class SeparationGuard(Node):

    def __init__(self):
        super().__init__('separation_guard')
        self.ns = self.declare_parameter('robot_name', 'robot1').value
        self.out_dir = os.path.expanduser(self.declare_parameter('out_dir', '~/.ros/langrobot_mapscale').value)
        self.rank = robot_index(self.ns)   # yield order: robotK -> K - 1 (was the fixed 7-name list)
        self.pose, self.hist, self.rx = {}, {}, {}
        self.held_since = None
        self.counts = {'commands': 0, 'changed': 0, 'slow': 0, 'stop': 0, 'stop_inside': 0, 'yield_back': 0,
                       'inside_ok': 0}
        self.closest, self.closest_t, self.episodes, self.episode = math.inf, None, [], None
        self.pub = self.create_publisher(TwistStamped, f'/{self.ns}/cmd_vel_nominal', 10)
        self.log_pub = self.create_publisher(String, '/team/guard', 50)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.station_rx = None                 # last word of the allocator (1 Hz), the team's heartbeat; None: never heard
        self.create_subscription(String, '/team/allocator_status', self.on_station, 10)
        self.create_subscription(TwistStamped, f'/{self.ns}/cmd_vel_guard_in', self.on_cmd, 10)
        self.create_timer(5.0, self.write)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_station(self, msg):
        self.station_rx = self.now()

    def on_pose(self, msg):
        d = json.loads(msg.data)
        n, t = d['robot'], self.now()
        self.pose[n] = (d['x'], d['y'], d['yaw'])
        self.rx[n] = t
        h = self.hist.setdefault(n, [])
        h.append((t, d['x'], d['y']))
        del h[:-8]

    def others(self, t):
        out = []
        for n, p in self.pose.items():
            if n == self.ns:
                continue
            if t - self.rx[n] > POSE_STALE_S:
                out.append((n, p, (0.0, 0.0), 0.0))       # silent: it stands where it was last heard, it is not gone
                continue
            out.append((n, p, ir.estimate_velocity(self.hist[n]), max(t - self.rx[n], 0.0)))
        return out

    def on_cmd(self, msg):
        t, me = self.now(), self.pose.get(self.ns)
        v, w = msg.twist.linear.x, msg.twist.angular.z
        self.counts['commands'] += 1
        if me is None or self.ns not in self.rx:
            self.pub.publish(msg)                         # start-up, no pose yet: nothing to predict from
            return
        why = 'own_pose_lost' if t - self.rx[self.ns] > POSE_STALE_S else \
            'station_lost' if self.station_rx is not None and t - self.station_rx > STATION_LOST_S else None
        if why is not None and (v, w) != (0.0, 0.0):
            # it does not know where it is, or nobody tells it about the others any more: stop, whatever is commanded
            self.counts[why] = self.counts.get(why, 0) + 1
            self.counts['changed'] += 1
            out = TwistStamped()
            out.header = msg.header
            self.pub.publish(out)
            self.track(t, 'stop', {'other': why, 'dist': self.closest if self.closest != math.inf else 0.0})
            return
        oth = self.others(t)
        held = 0.0 if self.held_since is None else t - self.held_since
        # a robot's own pose is also aged; predict it forward by its age with the command it is executing
        me = (*ir.rollout(me, v, w, max(t - self.rx[self.ns], 0.0)), me[2] + w * max(t - self.rx[self.ns], 0.0))
        nearest = min(oth, key=lambda o: math.hypot(o[1][0] - me[0], o[1][1] - me[1]), default=None)
        i_yield = nearest is not None and robot_index(nearest[0]) < self.rank   # only the higher number backs out
        v2, w2, info = ir.guard(me, v, w, oth, held_s=held, i_yield=i_yield)
        d = info['dist']
        if d < self.closest:
            self.closest, self.closest_t = d, round(t, 1)
        if info['action'] in ('slow', 'stop', 'stop_inside', 'yield_back'):
            self.held_since = self.held_since or t
        elif info['action'] == 'none':
            self.held_since = None
        a = info['action']
        if a in self.counts:
            self.counts[a] += 1
        if (v2, w2) != (v, w):
            self.counts['changed'] += 1
            out = TwistStamped()
            out.header = msg.header
            out.twist = msg.twist
            out.twist.linear.x, out.twist.angular.z = v2, w2
            self.pub.publish(out)
        else:
            self.pub.publish(msg)
        self.track(t, a, info)

    def track(self, t, action, info):
        acting = action in ('slow', 'stop', 'stop_inside', 'yield_back')
        if acting and self.episode is None:
            self.episode = {'t0': round(t, 1), 'other': info['other'], 'action': action, 'min_dist': info['dist']}
            self.log_pub.publish(String(data=json.dumps({'robot': self.ns, **self.episode})))
        elif acting:
            self.episode['min_dist'] = min(self.episode['min_dist'], info['dist'])
            if action != self.episode['action']:
                self.episode['action'] += '>' + action
        elif self.episode is not None and t - self.episode['t0'] > 0:
            self.episode['t1'] = round(t, 1)
            self.episodes.append(self.episode)
            self.episode = None

    def write(self):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, f'guard_{self.ns}.json'), 'w') as fh:
            json.dump({'robot': self.ns, 'params': {'FOOTPRINT_R': ir.FOOTPRINT_R, 'MARGIN': ir.MARGIN,
                                                    'D_HARD': ir.D_HARD, 'D_SLOW': ir.D_SLOW,
                                                    'HORIZON': ir.HORIZON, 'YIELD_AFTER': ir.YIELD_AFTER},
                       'counts': self.counts, 'closest_centre_distance_m': None if self.closest == math.inf
                       else round(self.closest, 3), 'closest_t': self.closest_t,
                       'episodes': self.episodes[-400:]}, fh, indent=1)


def main():
    rclpy.init()
    node = SeparationGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.write()
    node.destroy_node()


if __name__ == '__main__':
    main()
