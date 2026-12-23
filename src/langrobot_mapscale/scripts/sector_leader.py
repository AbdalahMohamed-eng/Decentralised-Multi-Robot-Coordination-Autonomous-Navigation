#!/usr/bin/env python3
"""Sector assignment of the formation leader (strategy:=sector).

Runs in the namespace of the robot in the formation's leader slot (launch argument formation_leader_slot; robot names
are not hard-coded). From the team's start poses (the one documented prior, the same list the merger and
team_awareness get) it divides the plane into n unbounded angular sectors around the formation centre, measured from
the leader's heading, and maps every robot to a sector by its slot direction (langrobot_mapscale.sectors.plan).

Publishes (latched):
  /team/sectors         std_msgs/String JSON: the plan (centre, heading, sectors, robot -> sector)
  /team/sector_markers  visualization_msgs/MarkerArray: boundary lines, a translucent fan per sector and a label
                        "Robot K - NAME" (re-drawn when /team/sectors_active reports a help-mode switch)
"""
import json
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from layouts import colours, names, unflat
from sectors import plan

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DRAW_RADIUS_M = 30.0      # sectors are unbounded; RViz draws them this far (display only)
FAN_STEP_DEG = 3.0        # angular step of a sector's filled fan (display only)


class SectorLeader(Node):

    def __init__(self):
        super().__init__('sector_leader')
        d = self.declare_parameter
        n = int(d('n_robots', 1).value)
        self.names = names(n)
        start = unflat(list(d('start_poses', [0.0]).value))
        self.leader = int(d('formation_leader_slot', 0).value)
        self.plan = plan(start, self.leader, self.names)
        self.colours = colours(n)
        self.pub = self.create_publisher(String, '/team/sectors', LATCHED)
        self.mk_pub = self.create_publisher(MarkerArray, '/team/sector_markers', LATCHED)
        self.create_subscription(String, '/team/sectors_active', self.on_active, LATCHED)
        self.pub.publish(String(data=json.dumps(self.plan)))
        self.draw(self.plan['robot_sector'])
        self.get_logger().info(f"sector plan (leader {self.plan['leader']}): "
                               + ', '.join(f"{s['robot']} {s['name']}" for s in self.plan['sectors']))

    def on_active(self, msg):
        self.draw({r: s for r, s in json.loads(msg.data)['working'].items()}, json.loads(msg.data).get('done', []))

    def draw(self, working, done=()):
        p = self.plan
        cx, cy, h = p['centre'][0], p['centre'][1], p['heading_rad']
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        lines = Marker()
        lines.header.frame_id, lines.ns, lines.id, lines.type = 'map', 'sector_bounds', 0, Marker.LINE_LIST
        lines.scale.x, lines.color = 0.06, ColorRGBA(r=0.1, g=0.1, b=0.1, a=0.9)
        for k, s in enumerate(p['sectors']):
            owner = s['robot']
            col = self.colours[self.names.index(owner)]
            a0, a1 = math.radians(s['from_deg']) + h, math.radians(s['to_deg']) + h
            if a1 <= a0:
                a1 += 2 * math.pi
            lines.points += [Point(x=cx, y=cy), Point(x=cx + DRAW_RADIUS_M * math.cos(a0),
                                                      y=cy + DRAW_RADIUS_M * math.sin(a0))]
            fan = Marker()
            fan.header.frame_id, fan.ns, fan.id, fan.type = 'map', 'sector_fill', k, Marker.TRIANGLE_LIST
            fan.scale.x = fan.scale.y = fan.scale.z = 1.0
            fan.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.06 if k in done else 0.14)
            steps = max(2, int(math.degrees(a1 - a0) / FAN_STEP_DEG))
            for j in range(steps):
                b0, b1 = a0 + (a1 - a0) * j / steps, a0 + (a1 - a0) * (j + 1) / steps
                fan.points += [Point(x=cx, y=cy), Point(x=cx + DRAW_RADIUS_M * math.cos(b0), y=cy + DRAW_RADIUS_M * math.sin(b0)),
                               Point(x=cx + DRAW_RADIUS_M * math.cos(b1), y=cy + DRAW_RADIUS_M * math.sin(b1))]
            arr.markers.append(fan)
            label = Marker()
            label.header.frame_id, label.ns, label.id, label.type = 'map', 'sector_label', k, Marker.TEXT_VIEW_FACING
            mid = (a0 + a1) / 2
            label.pose.position.x, label.pose.position.y, label.pose.position.z = \
                cx + 6.0 * math.cos(mid), cy + 6.0 * math.sin(mid), 1.0
            label.scale.z = 0.8
            label.color = ColorRGBA(r=col[0] * 0.6, g=col[1] * 0.6, b=col[2] * 0.6, a=1.0)
            helpers = [r for r, w in working.items() if w == k and r != owner]
            label.text = f"Robot {owner[5:]} - {s['name']}" + (' (done)' if k in done else '') + \
                (f" + help {', '.join(h_[5:] for h_ in helpers)}" if helpers else '')
            arr.markers.append(label)
        arr.markers.append(lines)
        self.mk_pub.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(SectorLeader())


if __name__ == '__main__':
    main()
