#!/usr/bin/env python3
"""Which objects still need pictures, and from where (views.py). One node for the team, on the station computer (launch argument pictures:=true).

  in : /team/pictures   std_msgs/String JSON {robot, camera, x, y, yaw, fov}: every saved picture (picture_recorder.py)
       /team/pose       where the robots are (which places can be reached)
       <map_topic>      the merged map
  out: /team/views      std_msgs/String JSON {t, offers: [{x, y, yaw, gain, at}], aisles: [...], facets, possible, ready, left, pictures}.
       aisles: narrow aisles, driven through once: {x, y, yaw, gain, at, from, via, open}. In at from [x, y], over via, out at x, y; open: nobody has seen the
       other end yet, x, y is as far as it is known. Those worth a drive are among the offers too
       /team/view_markers   for RViz: green = photographed from enough sides, orange = not yet
       <out_dir>/views.json  the state over time

Parameter sides: one_side | three_sides (views.RULES), the same as for picture_recorder.py.
It only advises. The allocator gives the places to robots that have nothing left to explore; without this node the mission ends as before."""
import json
import math
import os
import time

import numpy as np
import rclpy
import views
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PERIOD_S = 3.0          # [s] the map changes once a second, a robot needs 10 s and more per goal


class ViewPlanner(Node):

    def __init__(self):
        super().__init__('view_planner')
        d = self.declare_parameter
        yaws, fovs = list(d('camera_yaws', [0.0]).value), list(d('camera_fovs', [1.0]).value)
        if len(yaws) != len(fovs) or not yaws:
            raise ValueError('camera_yaws and camera_fovs: one value per camera')
        self.cameras = [views.Camera(float(y), float(f)) for y, f in zip(yaws, fovs, strict=True)]
        self.out = os.path.join(os.path.expanduser(str(d('out_dir', '').value) or '.'), 'views.json')
        self.rule = views.RULES[str(d('sides', views.STANDARD).value)]                  # views.RULES: what a surface needs
        self.most = int(d('offers', 40).value)          # places offered at the same time: enough that some lie near every robot
        self.shots, self.poses, self.map_msg, self.series, self.ms = [], {}, None, [], []
        self.create_subscription(OccupancyGrid, str(d('map_topic', '/map_planning').value), lambda m: setattr(self, 'map_msg', m), LATCHED)
        self.create_subscription(String, '/team/pictures', self.on_picture, 200)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.pub = self.create_publisher(String, '/team/views', LATCHED)
        self.markers = self.create_publisher(MarkerArray, '/team/view_markers', LATCHED)
        self.create_timer(PERIOD_S, self.tick)

    def on_picture(self, msg):
        p = json.loads(msg.data)
        self.shots.append((p['x'], p['y'], p['yaw'], p['fov']))

    def on_pose(self, msg):
        p = json.loads(msg.data)
        self.poses[p['robot']] = (p['x'], p['y'])

    def tick(self):
        m = self.map_msg
        if m is None or not self.poses:
            return
        t0 = time.perf_counter()
        o = m.info.origin.position
        vm = views.ViewMap(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width), m.info.resolution, (o.x, o.y), self.rule)
        offers, state = views.plan(vm, self.shots, self.cameras, self.poses.values(), self.most)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.pub.publish(String(data=json.dumps(dict(state, t=round(now, 2), offers=offers, pictures=len(self.shots)))))
        self.ms.append(1000 * (time.perf_counter() - t0))
        self.series.append([round(now, 1), len(self.shots), state['facets'], state['possible'], state['ready']])
        self.draw(vm)
        with open(self.out + '.new', 'w') as fh:
            json.dump({'columns': ['t', 'pictures', 'facets', 'possible', 'ready'], 'series': self.series, 'offers': offers,
                       'rule': {'pictures': self.rule.pictures, 'spread_deg': round(math.degrees(self.rule.spread), 1), 'floor': self.rule.floor,
                                'max_slant_deg': round(math.degrees(views.MAX_SLANT), 1), 'far_m': views.FAR_M, 'facet_m': views.FACET_M},
                       'cycle_ms': {'mean': round(sum(self.ms) / len(self.ms)), 'max': round(max(self.ms))}}, fh, indent=1)
        os.replace(self.out + '.new', self.out)

    def draw(self, vm):
        have = vm.ready(*vm.seen(self.shots))
        mk = Marker()
        mk.header.frame_id, mk.header.stamp = 'map', self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = 'views', 0, Marker.SPHERE_LIST, Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 0.14
        for (x, y), ok in zip(vm.xy, have, strict=True):
            mk.points.append(Point(x=float(x), y=float(y), z=0.3))
            mk.colors.append(ColorRGBA(r=0.1, g=0.75, b=0.2, a=1.0) if ok else ColorRGBA(r=1.0, g=0.55, b=0.0, a=1.0))
        self.markers.publish(MarkerArray(markers=[mk]))


def main():
    rclpy.init()
    try:
        rclpy.spin(ViewPlanner())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
