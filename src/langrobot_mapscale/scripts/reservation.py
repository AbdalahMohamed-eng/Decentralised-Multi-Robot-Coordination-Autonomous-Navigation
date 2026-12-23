#!/usr/bin/env python3
"""Route reservation: one corridor in space and time per robot, granted before it departs.

Independent of the frontier allocation (allocator.py owns frontiers; this node owns corridors).
  in : /team/route_request  JSON {robot, id, path:[[x,y],...], relaxed}   planned path, map frame
       /team/route_release  JSON {robot, id, reason}             arrival, failure, cancel
       /team/pose           JSON
  out: /team/route_reply    JSON {robot, id, granted, with, at, dt, kind}
Writes reservation.jsonl (every request, grant, denial, release, expiry, with sim time) and reservation.json."""
import json
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import health
import interrobot as ir


class Reservations(Node):

    def __init__(self):
        super().__init__('route_reservation')
        self.out_dir = os.path.expanduser(self.declare_parameter('out_dir', '~/.ros/langrobot_mapscale').value)
        os.makedirs(self.out_dir, exist_ok=True)
        self.log = open(os.path.join(self.out_dir, 'reservation.jsonl'), 'w', buffering=1)
        self.book, self.poses, self.heard = ir.ReservationBook(
            float(self.declare_parameter('v_res', ir.V_RES).value)), {}, {}
        self.lost_s = float(self.declare_parameter('robot_lost_s', health.DEFAULT_LOST_S).value)
        self.counts = {'requests': 0, 'granted': 0, 'denied_route': 0, 'denied_parked': 0, 'released': {},
                       'expired': 0}
        self.reply = self.create_publisher(String, '/team/route_reply', 50)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(String, '/team/route_request', self.on_request, 50)
        self.create_subscription(String, '/team/route_release', self.on_release, 50)
        self.create_timer(1.0, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def note(self, **kw):
        kw['t'] = round(self.now(), 1)
        self.log.write(json.dumps(kw) + '\n')
        with open(os.path.join(self.out_dir, 'reservation.json'), 'w') as fh:
            json.dump({**self.counts, 'active': {r: {'id': v.ident, 'points_left': len(v.remaining())}
                                                 for r, v in self.book.res.items()}}, fh, indent=1)

    def on_pose(self, msg):
        d = json.loads(msg.data)
        self.poses[d['robot']], self.heard[d['robot']] = (d['x'], d['y'], d['yaw']), self.now()

    def on_request(self, msg):
        d = json.loads(msg.data)
        robot, ident, now = d['robot'], d['id'], self.now()
        self.counts['requests'] += 1
        self.book.release(robot)                      # a new request replaces this robot's older one
        pts = ir.sample_path([tuple(p) for p in d['path']])
        c = self.book.conflict(robot, pts, now, self.poses, ir.R_PARK_MIN if d.get('relaxed') else ir.R_PARK)
        if c is None:
            self.book.grant(robot, ident, pts, now)
            self.counts['granted'] += 1
            self.note(event='grant', robot=robot, id=ident, points=len(pts), length_m=round(pts[-1][2], 1))
            out = {'robot': robot, 'id': ident, 'granted': True}
        else:
            self.counts['denied_parked' if c['kind'] == 'parked' else 'denied_route'] += 1
            self.note(event='deny', robot=robot, id=ident, **{k: c[k] for k in ('with', 'at', 'dt', 'kind')})
            out = {'robot': robot, 'id': ident, 'granted': False, **c}
        self.reply.publish(String(data=json.dumps(out)))

    def on_release(self, msg):
        d = json.loads(msg.data)
        r = self.book.res.get(d['robot'])
        if r is not None and r.ident == d['id']:
            self.book.release(d['robot'])
            k = d.get('reason', '')
            self.counts['released'][k] = self.counts['released'].get(k, 0) + 1
            self.note(event='release', robot=d['robot'], id=d['id'], reason=k)

    def tick(self):
        now = self.now()
        for robot, r in list(self.book.res.items()):
            if robot in self.poses:
                r.advance(self.poses[robot])
            if now - self.heard.get(robot, r.t0) > self.lost_s:      # silent: its corridor is free, it is parked there
                self.book.release(robot)
                self.counts['released']['lost'] = self.counts['released'].get('lost', 0) + 1
                self.note(event='release', robot=robot, id=r.ident, reason='lost')
        for robot in self.book.expired(now):
            r = self.book.release(robot)
            self.counts['expired'] += 1
            self.note(event='expire', robot=robot, id=r.ident)


def main():
    rclpy.init()
    node = Reservations()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()


if __name__ == '__main__':
    main()
