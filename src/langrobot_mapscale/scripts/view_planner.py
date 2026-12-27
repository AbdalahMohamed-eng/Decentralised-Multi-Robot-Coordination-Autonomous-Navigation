#!/usr/bin/env python3
"""Which objects still need pictures, and from where (views.py). One node for the team, on the station computer (launch argument pictures:=true).

  in : /team/pictures   std_msgs/String JSON {robot, camera, x, y, yaw, fov}: every saved picture (picture_recorder.py)
       /team/pose       where the robots are (which places can be reached)
       /team/assign, /team/result   photo places that robots are on their way to: no second robot is sent for the same surfaces
       <map_topic>      the merged map
  out: /team/views      std_msgs/String JSON {t, offers: [{x, y, yaw, gain, at}], aisles: [...], facets, possible, ready, left, pictures, still}.
       aisles: narrow aisles, driven through once: {x, y, yaw, gain, at, from, via, open}. In at from [x, y], over via, out at x, y; open: nobody has seen the
       other end yet, x, y is as far as it is known. Those worth a drive are among the offers too
       still: [[goal id, gain], ...] of the robots on their way to a photo: what it still adds to those taken by now (a teammate may have passed there)
       /team/view_markers   for RViz: green = photographed from enough sides, orange = not yet; the tops of the outer walls 1.2 m above the rest
       <out_dir>/views.json  the state over time

Parameters sides: one_side | three_sides (views.RULES) and save_rule: needed | all, the same as for picture_recorder.py.
wall_height_m: the outer walls are photographed up to this height (views.Tops; 0: no matter how high); it needs camera_z, camera_up_deg and image too. Only with
save_rule all: with needed the recorder keeps no photo that shows nothing but the top of a wall.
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
SOON_S = 4.0            # [s] after the arrival: the photo has been taken and heard of
EXPLORES_S = 60.0       # [s] a robot that was given a place to explore and has not answered since: it does not count as exploring any more
PERIOD_S = 3.0          # [s] the map changes once a second, a robot needs 10 s and more per goal


class ViewPlanner(Node):

    def __init__(self):
        super().__init__('view_planner')
        d = self.declare_parameter
        yaws, fovs = list(d('camera_yaws', [0.0]).value), list(d('camera_fovs', [1.0]).value)
        if len(yaws) != len(fovs) or not yaws:
            raise ValueError('camera_yaws and camera_fovs: one value per camera')
        self.cameras = [views.Camera(float(y), float(f)) for y, f in zip(yaws, fovs, strict=True)]
        keep = str(d('save_rule', 'all').value)                                         # as picture_recorder.py: are the photos taken in passing kept?
        up, lens = math.radians(float(d('camera_up_deg', 0.0).value)), float(d('camera_z', 0.35).value)
        wall, shape = float(d('wall_height_m', 0.0).value), list(d('image', [640, 400]).value)
        self.tops = views.tops(wall, lens, up, float(fovs[0]), shape) if keep == 'all' else None    # needed: the recorder would drop such a photo
        if self.tops:
            self.get_logger().info(f'outer walls up to {wall:g} m: photographed from {self.tops.near:.1f} to {self.tops.far:.1f} m away')
        elif wall > 0.0 and keep == 'all':
            self.get_logger().warning(f'no place shows this camera a wall up to {wall:g} m: the tops of the walls are not asked for')
        self.out = os.path.join(os.path.expanduser(str(d('out_dir', '').value) or '.'), 'views.json')
        self.rule = views.RULES[str(d('sides', views.STANDARD).value)]                  # views.RULES: what a surface needs
        self.least = views.MIN_GAIN[keep]
        self.most = int(d('offers', 40).value)          # places offered at the same time: enough that some lie near every robot
        self.shots, self.poses, self.map_msg, self.series, self.ms = [], {}, None, [], []
        self.soon = {}                                  # robot -> [goal id, pose, until]: what it is on its way to photograph
        self.explores = {}                              # robot -> (goal id, when it was given): the team is not done exploring
        self.create_subscription(OccupancyGrid, str(d('map_topic', '/map_planning').value), lambda m: setattr(self, 'map_msg', m), LATCHED)
        self.create_subscription(String, '/team/pictures', self.on_picture, 200)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(String, '/team/assign', self.on_assign, 50)
        self.create_subscription(String, '/team/result', self.on_result, 50)
        self.pub = self.create_publisher(String, '/team/views', LATCHED)
        self.markers = self.create_publisher(MarkerArray, '/team/view_markers', LATCHED)
        self.create_timer(PERIOD_S, self.tick)

    def on_picture(self, msg):
        p = json.loads(msg.data)
        self.shots.append((p['x'], p['y'], p['yaw'], p['fov']))

    def on_pose(self, msg):
        p = json.loads(msg.data)
        self.poses[p['robot']] = (p['x'], p['y'])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_assign(self, msg):
        p = json.loads(msg.data)
        if 'goal' in p and 'kind' not in p:                         # to explore; a look into a gap (kind: look) does not hold the last photo places back
            self.explores[p['robot']] = (p['id'], self.now())
        elif self.explores.get(p['robot'], [None])[0] == p.get('cancel', -1) or 'goal' in p:
            self.explores.pop(p['robot'], None)
        if p.get('kind') == 'view':
            self.soon[p['robot']] = [p['id'], p['goal'], math.inf]
        elif self.soon.get(p['robot'], [None])[0] == p.get('cancel', -1):
            del self.soon[p['robot']]

    def on_result(self, msg):
        p = json.loads(msg.data)
        if self.explores.get(p['robot'], [None])[0] == p['id']:
            del self.explores[p['robot']]
        if self.soon.get(p['robot'], [None])[0] == p['id']:
            if p['result'] == 'SUCCEEDED':
                self.soon[p['robot']][2] = self.now() + SOON_S
            else:
                del self.soon[p['robot']]

    def on_the_way(self):
        """The photos that robots will take at the places they are driving to."""
        return [(x, y, yaw + c.yaw, c.fov) for _, (x, y, yaw), until in self.soon.values() if self.now() < until for c in self.cameras]

    def tick(self):
        m = self.map_msg
        if m is None or not self.poses:
            return
        t0, now = time.perf_counter(), self.now()
        o = m.info.origin.position
        vm = views.ViewMap(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width), m.info.resolution, (o.x, o.y), self.rule,
                           self.tops)
        top = views.TOP_EARLY if any(now - t < EXPLORES_S for _, t in self.explores.values()) else 1.0
        offers, state = views.plan(vm, self.shots, self.cameras, self.poses.values(), self.most, self.on_the_way(), self.least, top)
        driving = [(ident, goal) for ident, goal, until in self.soon.values() if until == math.inf]
        gains = views.still_adds(vm, self.shots, self.cameras, [goal for _, goal in driving], top)
        still = [[ident, round(g, 1)] for (ident, _), g in zip(driving, gains, strict=True)]
        self.pub.publish(String(data=json.dumps(dict(state, t=round(now, 2), offers=offers, pictures=len(self.shots), still=still))))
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
        for (x, y), ok, top in zip(vm.xy, have, vm.top, strict=True):
            mk.points.append(Point(x=float(x), y=float(y), z=1.5 if top else 0.3))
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
