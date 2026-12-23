#!/usr/bin/env python3
"""Formation-anchored sector division, the leader's side (strategy:=sector_division). UNVERIFIED IN GAZEBO.

Runs in the namespace of the robot in the formation's leader slot. The logic is langrobot_mapscale.sector_division.
DivisionPlan (pure, tested); this node only feeds it and draws it.

  in : /team/start, /team/pose, /team/status (idle robots), /team/free_extent (free_extent.py, every robot),
       /team/assign (which goal id carries which measurement target), /team/result (measurement step results),
       /team/division_active (allocator: region done, who works where; for the labels)
  out: /team/division          std_msgs/String JSON, latched: frame, ends, lateral split, regions with owners and
                               labels, measurement targets, every event so far (DivisionPlan.to_json)
       /team/division_markers  visualization_msgs/MarkerArray, latched: a translucent area per region, band cuts,
                               the lateral split line, "Robot 5 - band 2, right" labels, measurement targets
  file: <out_dir>/division.json  the latest /team/division (overwritten on every change; the run record)

Parameters: n_robots, start_poses, formation_leader_slot, div_direction, div_pair_right, div_rear_report_timeout_s,
div_max_redivisions, div_redivide_min_change_m, div_lateral_report_max_m, measure_timeout_s, measure_max_run_m,
measure_max_step_m, measure_min_step_m, measure_goal_margin_m, out_dir. No world file, no ground truth, no per-world
value.
"""
import json
import os

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

import measure
import sector_division as sd
from layouts import colours, names, unflat

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DRAW_M = 40.0             # regions are unbounded; RViz draws them this far from the leader's start (display only)
FILL_ALPHA, DONE_ALPHA = 0.14, 0.05    # display only, as band_leader.py
FREE_COLOUR = (0.6, 0.6, 0.6)


class DivisionLeader(Node):

    def __init__(self):
        super().__init__('division_leader')
        d = self.declare_parameter
        n = int(d('n_robots', 1).value)
        self.names = names(n)
        start = unflat(list(d('start_poses', [0.0]).value))
        run_kw = {'timeout_s': float(d('measure_timeout_s', measure.DEFAULT_RUN_TIMEOUT_S).value),
                  'max_run_m': float(d('measure_max_run_m', measure.DEFAULT_MAX_RUN_M).value),
                  'max_step_m': float(d('measure_max_step_m', measure.DEFAULT_MAX_STEP_M).value),
                  'min_step_m': float(d('measure_min_step_m', measure.DEFAULT_MIN_STEP_M).value),
                  'margin_m': float(d('measure_goal_margin_m', measure.DEFAULT_GOAL_MARGIN_M).value)}
        self.plan = sd.DivisionPlan(
            start, int(d('formation_leader_slot', 0).value), self.names, str(d('div_pair_right', 'higher').value),
            float(d('div_rear_report_timeout_s', sd.DEFAULT_REAR_REPORT_TIMEOUT_S).value),
            int(d('div_max_redivisions', sd.DEFAULT_MAX_REDIVISIONS).value),
            float(d('div_redivide_min_change_m', sd.DEFAULT_REDIVIDE_MIN_CHANGE_M).value),
            float(d('div_lateral_report_max_m', sd.DEFAULT_LATERAL_REPORT_MAX_M).value), run_kw,
            float(d('div_follow_clear_m', sd.DEFAULT_FOLLOW_CLEAR_M).value),
            float(d('div_depart_timeout_s', sd.DEFAULT_DEPART_TIMEOUT_S).value),
            sensor_range_m=float(d('sensor_range', sd.LIDAR_MAX_RANGE_M).value),
            div_direction=str(d('div_direction', sd.DEFAULT_DIRECTION).value))
        self.out_dir = os.path.expanduser(d('out_dir', '~/.ros/langrobot_mapscale').value)
        self.colours = colours(n)
        self.poses, self.status, self.active = {}, {}, {'working': {}, 'done': []}
        self.pub = self.create_publisher(String, '/team/division', LATCHED)
        self.mk_pub = self.create_publisher(MarkerArray, '/team/division_markers', LATCHED)
        self.create_subscription(String, '/team/start', self.on_start, LATCHED)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(String, '/team/status', self.on_status, 100)
        self.create_subscription(String, '/team/free_extent', lambda m: self.plan.on_extent(json.loads(m.data)), 50)
        self.create_subscription(String, '/team/assign', self.on_assign, 50)
        self.create_subscription(String, '/team/result', self.on_result, 50)
        self.create_subscription(String, '/team/division_active', self.on_active, LATCHED)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'sector division: leader {self.plan.leader}, groups rear to front '
                               f'{self.plan.div.groups}, measuring {sorted(self.plan.runs)}')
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

    def on_status(self, msg):
        d = json.loads(msg.data)
        self.status[d['robot']] = d.get('state')

    def on_assign(self, msg):
        d = json.loads(msg.data)
        if d.get('kind') in ('measure', 'depart'):
            self.plan.on_goal(d['robot'], d['id'], d['seq'])

    def on_result(self, msg):
        d = json.loads(msg.data)
        self.plan.on_result(d['robot'], d.get('id'), d['result'], self.now())

    def on_active(self, msg):
        self.active = json.loads(msg.data)
        self.draw()

    def tick(self):
        idle = {r for r, s in self.status.items() if s == 'IDLE'}
        n_before = len(self.plan.events)
        if self.plan.tick(self.now(), self.poses, idle, dict(self.status)):
            for e in self.plan.events[n_before:]:
                self.get_logger().info(f'division event {e}')
            self.publish()

    def publish(self):
        d = self.plan.to_json(self.now())
        self.pub.publish(String(data=json.dumps(d)))
        os.makedirs(self.out_dir, exist_ok=True)
        path = os.path.join(self.out_dir, 'division.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(d, fh, indent=1)
        os.replace(path + '.tmp', path)
        self.draw()

    # ------------------------------------------------------------ RViz
    def draw(self):
        div, f = self.plan.div, self.plan.div.region_frame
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

        cuts = mk('division_cuts', 0, Marker.LINE_LIST)
        cuts.scale.x, cuts.color = 0.08, ColorRGBA(r=0.1, g=0.1, b=0.1, a=0.9)
        for e in div.edges[1:-1]:
            cuts.points += [pt(e, -DRAW_M), pt(e, DRAW_M)]
        split = mk('division_split', 0, Marker.LINE_LIST)
        split.scale.x, split.color = 0.06, ColorRGBA(r=0.8, g=0.1, b=0.1, a=0.8)
        split.points = [pt(-DRAW_M, div.v_split), pt(DRAW_M, div.v_split)]
        done = set(self.active.get('done', []))
        working = self.active.get('working', {})
        for k, (name, r) in enumerate(div.regions.items()):
            col = FREE_COLOUR if r['owner'] == sd.FREE else self.colours[self.names.index(r['owner'])]
            u0 = -DRAW_M if r['u_min'] is None else max(r['u_min'], -DRAW_M)
            u1 = DRAW_M if r['u_max'] is None else min(r['u_max'], DRAW_M)
            v0, v1 = {'left': (div.v_split, DRAW_M), 'right': (-DRAW_M, div.v_split),
                      'both': (-DRAW_M, DRAW_M)}[r['side']]
            fill = mk('division_fill', k, Marker.TRIANGLE_LIST)
            fill.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=DONE_ALPHA if k in done else FILL_ALPHA)
            if u1 > u0:
                fill.points = [pt(u0, v0), pt(u1, v0), pt(u1, v1), pt(u0, v0), pt(u1, v1), pt(u0, v1)]
            label = mk('division_label', k, Marker.TEXT_VIEW_FACING)
            lu = (max(u0, -12.0) + min(u1, 12.0)) / 2 if u1 > u0 else u0
            lv = div.v_split + {'left': 3.0, 'right': -3.0, 'both': 0.0}[r['side']]
            x, y = f.xy(lu, lv)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 1.0
            label.scale.z = 0.8
            label.color = ColorRGBA(r=col[0] * 0.6, g=col[1] * 0.6, b=col[2] * 0.6, a=1.0)
            helpers = [h for h, w in working.items() if w == k and h != r['owner']]
            label.text = div.label(name) + (' (done)' if k in done else '') + \
                (f" + Robot {', '.join(h[5:] for h in helpers)}" if helpers else '')
        for robot, tgt in sorted(self.plan.targets.items()):
            col = self.colours[self.names.index(robot)]
            t = mk('division_measure_target', self.names.index(robot), Marker.CYLINDER)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = tgt['x'], tgt['y'], 0.05
            t.scale.x, t.scale.y, t.scale.z = 0.5, 0.5, 0.1
            t.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.8)
        self.mk_pub.publish(arr)


def main():
    rclpy.init()
    try:
        rclpy.spin(DivisionLeader())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
