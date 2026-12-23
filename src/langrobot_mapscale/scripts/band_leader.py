#!/usr/bin/env python3
"""Band division of the formation leader (strategy:=bands). UNVERIFIED IN GAZEBO.

Runs in the namespace of the robot in the formation's leader slot (launch argument formation_leader_slot), like
sector_leader.py. The logic is langrobot_mapscale.bands.BandPlan; this node only feeds it: the team start, every
robot's pose (/team/pose), a centre-line free test on the merged map, and the result of the leader's convoy goal.

  in : /team/start, /team/pose, /map (or /map_planning with planning_map), /team/assign (convoy goal ids),
       /team/result (the leader's convoy result), /team/sectors_active (region done / help, for the labels)
  out: /team/bands         std_msgs/String JSON, latched: phase, advance, frame, cuts, robot -> region, convoy,
                           convoy targets, parameters, every event so far (bands.BandPlan.to_json)
       /team/band_markers  visualization_msgs/MarkerArray, latched: cut lines, a translucent area per region,
                           "Robot K - REGION" labels, convoy targets
  file: <out_dir>/bands.json  the latest /team/bands (overwritten on every change; the run record)

Parameters: n_robots, start_poses, formation_leader_slot, band_step_m, band_min_advance_m, band_advance_timeout_s,
band_pair_right, band_train_gap_m, planning_map, out_dir. No world file, no ground truth, no per-world value.
"""
import json
import os

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy import ndimage
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from langrobot_formation.frontiers import OccGrid, effective_free

import alloc
import bands
from layouts import colours, names, unflat

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DRAW_M = 40.0             # regions are unbounded; RViz draws them this far from the leader's start (display only)
FILL_ALPHA = 0.14         # region fill (display only), as sector_leader.py
DONE_ALPHA = 0.05


class BandLeader(Node):

    def __init__(self):
        super().__init__('band_leader')
        d = self.declare_parameter
        n = int(d('n_robots', 1).value)
        self.names = names(n)
        start = unflat(list(d('start_poses', [0.0]).value))
        self.plan = bands.BandPlan(start, int(d('formation_leader_slot', 0).value), self.names,
                                   float(d('band_step_m', bands.DEFAULT_STEP_M).value),
                                   float(d('band_min_advance_m', bands.DEFAULT_MIN_ADVANCE_M).value),
                                   float(d('band_advance_timeout_s', bands.DEFAULT_ADVANCE_TIMEOUT_S).value),
                                   str(d('band_pair_right', 'higher').value),
                                   float(d('band_train_gap_m', bands.DEFAULT_TRAIN_GAP_M).value))
        self.out_dir = os.path.expanduser(d('out_dir', '~/.ros/langrobot_mapscale').value)
        self.xp = alloc.explore_params()
        self.colours = colours(n)
        self.poses, self.map_msg, self.convoy_goal, self.active = {}, None, {}, {'working': {}, 'done': []}
        self.pub = self.create_publisher(String, '/team/bands', LATCHED)
        self.mk_pub = self.create_publisher(MarkerArray, '/team/band_markers', LATCHED)
        topic = '/map_planning' if bool(d('planning_map', False).value) else '/map'
        self.create_subscription(OccupancyGrid, topic, lambda m: setattr(self, 'map_msg', m), LATCHED)
        self.create_subscription(String, '/team/start', self.on_start, LATCHED)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(String, '/team/assign', self.on_assign, 50)
        self.create_subscription(String, '/team/result', self.on_result, 50)
        self.create_subscription(String, '/team/sectors_active', self.on_active, LATCHED)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'band plan: leader {self.plan.leader}, groups rear to front {self.plan.groups}, '
                               f'params {self.plan.to_json()["params"]}')
        self.publish()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_start(self, msg):
        if self.plan.phase == 'WAIT_START':
            self.plan.start(self.now())
            self.publish()

    def on_pose(self, msg):
        d = json.loads(msg.data)
        self.poses[d['robot']] = (d['x'], d['y'], d['yaw'])

    def on_assign(self, msg):
        d = json.loads(msg.data)
        if d.get('kind') == 'convoy' and d['robot'] == self.plan.leader:
            self.convoy_goal[d['id']] = d['advance']

    def on_result(self, msg):
        d = json.loads(msg.data)
        if d['robot'] == self.plan.leader and d.get('id') in self.convoy_goal:
            self.plan.on_leader_result(self.convoy_goal.pop(d['id']), d['result'])

    def on_active(self, msg):
        self.active = json.loads(msg.data)
        self.draw()

    def free_test(self):
        """is_free(u) on the centre line: the cell is free (effective_free) with at least the allocator's goal
        clearance to anything not free, on the latest map. Built once, on the first call."""
        cache = {}

        def is_free(u):
            if 'g' not in cache:
                m = self.map_msg
                if m is None:
                    return False
                g = OccGrid.from_msg_data(m.data, m.info.width, m.info.height, m.info.resolution,
                                          m.info.origin.position.x, m.info.origin.position.y,
                                          self.xp.free_threshold, self.xp.occupied_threshold)
                free_like, _ = effective_free(g)
                cache['g'], cache['ok'] = g, free_like & (ndimage.distance_transform_edt(free_like) * g.res
                                                          >= self.xp.goal_clearance)
            g, ok = cache['g'], cache['ok']
            x, y = self.plan.frame.xy(u, 0.0)
            r, c = g.to_cell(x, y)
            return g.inside(r, c) and bool(ok[r, c])

        return is_free

    def tick(self):
        if self.plan.update(self.now(), self.poses, self.free_test()):
            self.publish()

    def publish(self):
        d = self.plan.to_json(self.now())
        self.pub.publish(String(data=json.dumps(d)))
        os.makedirs(self.out_dir, exist_ok=True)
        path = os.path.join(self.out_dir, 'bands.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(d, fh, indent=1)
        os.replace(path + '.tmp', path)
        new = [e for e in d['events'] if e['event'] in ('cut', 'release', 'blocked', 'advance_start', 'advance_end')]
        if new:
            self.get_logger().info(f'band event {new[-1]}')
        self.draw()

    # ------------------------------------------------------------ RViz
    def draw(self):
        p, f = self.plan, self.plan.frame
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        def mk(ns, k, kind):
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type = 'map', ns, k, kind
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 1.0
            arr.markers.append(m)
            return m

        def pt(u, v, z=0.02):
            x, y = f.xy(u, v)
            return Point(x=x, y=y, z=z)

        cuts = mk('band_cuts', 0, Marker.LINE_LIST)
        cuts.scale.x, cuts.color = 0.08, ColorRGBA(r=0.1, g=0.1, b=0.1, a=0.9)
        for b in p.cuts:
            cuts.points += [pt(b, -DRAW_M), pt(b, DRAW_M)]
        centre = mk('band_centre_line', 0, Marker.LINE_LIST)
        centre.scale.x, centre.color = 0.03, ColorRGBA(r=0.3, g=0.3, b=0.3, a=0.6)
        centre.points = [pt(-DRAW_M, 0.0), pt(DRAW_M, 0.0)]
        done = set(self.active.get('done', []))
        working = self.active.get('working', {})
        for robot, r in sorted(p.regions.items()):
            col = self.colours[self.names.index(robot)]
            u0 = -DRAW_M if r['u_min'] is None else max(r['u_min'], -DRAW_M)
            u1 = DRAW_M if r['u_max'] is None else min(r['u_max'], DRAW_M)
            v0, v1 = {'left': (0.0, DRAW_M), 'right': (-DRAW_M, 0.0), 'both': (-DRAW_M, DRAW_M)}[r['side']]
            fill = mk('band_fill', r['id'], Marker.TRIANGLE_LIST)
            fill.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=DONE_ALPHA if r['id'] in done else FILL_ALPHA)
            if u1 > u0:
                fill.points = [pt(u0, v0), pt(u1, v0), pt(u1, v1), pt(u0, v0), pt(u1, v1), pt(u0, v1)]
            label = mk('band_label', r['id'], Marker.TEXT_VIEW_FACING)
            lu = (max(u0, -12.0) + min(u1, 12.0)) / 2 if u1 > u0 else u0
            lv = {'left': 3.0, 'right': -3.0, 'both': 0.0}[r['side']]
            x, y = f.xy(lu, lv)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 1.0
            label.scale.z = 0.8
            label.color = ColorRGBA(r=col[0] * 0.6, g=col[1] * 0.6, b=col[2] * 0.6, a=1.0)
            helpers = [h for h, w in working.items() if w == r['id'] and h != robot]
            label.text = f"Robot {robot[5:]} - {r['name']}" + (' (done)' if r['id'] in done else '') + \
                (f" + help {', '.join(h[5:] for h in helpers)}" if helpers else '')
        for robot, (x, y, _) in sorted(p.targets.items()):
            col = self.colours[self.names.index(robot)]
            t = mk('band_convoy_target', self.names.index(robot), Marker.CYLINDER)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, 0.05
            t.scale.x, t.scale.y, t.scale.z = 0.5, 0.5, 0.1
            t.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.8)
        self.mk_pub.publish(arr)


def main():
    rclpy.init()
    try:
        rclpy.spin(BandLeader())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
