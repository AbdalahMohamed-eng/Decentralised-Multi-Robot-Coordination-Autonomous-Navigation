#!/usr/bin/env python3
"""Fast offline team simulation: the REAL Python nodes (allocator, division_leader, coordinator, explorer, reservation,
separation_guard, free_extent) on a simulated clock (eval/fake_ros.py), with a simple world in place of Gazebo, SLAM and
Nav2. For trying many worlds, start formations, sensors and failures in seconds. Label of every result: PLANNED (offline).
It is NOT Gazebo evidence and not evidence about real robots.

  fastsim.py --world depot --layout assembled_column_08 -n 7 [--sensor lidar|rgbd] [--fail 'dead:robot4@120'] [--png p.png]
  fastsim.py --world hall:30x15:clutter=8:seed=3 --formation wedge:0.8 -n 7

Simplified, and therefore not tested here:
  - SLAM: poses are exact (or with a fixed offset per robot, --pose-error); a scan enters the map after 0.5 m or 0.5 rad
    of motion and MAP_DELAY_S later, as slam_toolbox + merger do;
  - Nav2: Dijkstra on known-free cells with clearance cost instead of Smac Hybrid; a robot that must turn more than
    45 deg spends the time of the arc (0.8 m radius) instead of driving it, so 'no path' refusals caused by the turning
    circle do not occur (use --refuse P to inject them); the last 0.8 m it drives straight to the goal, already turned to the goal heading;
  - the ultrasonic supervisor: the robot stops when a true obstacle is closer than 0.15 m ahead.
worlds: a name in config/worlds.yaml, or hall:<W>x<H>[:clutter=N][:rooms=K][:racks=x|y][:aisle=GAP][:seed=S] (generated)."""
import argparse
import heapq
import importlib.util
import json
import math
import os
import random
import re
import sys
import tempfile
import time

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(PKG, 'langrobot_mapscale'), HERE,  os.path.join(PKG, '..', 'langrobot_formation')]
import fake_ros  # noqa: E402

ALIGN_M = 0.8                 # [m] before the goal a drive with a goal heading turns to it: the turning radius
DT = 0.1                      # [s] simulation step = the command period of the guard and the controller
RES = 0.05
MAP_DELAY_S = 3.0             # [s] scan -> /map: map_update_interval 2 s + merger 1 s
BODY = 0.17                   # [m] robot seen by a teammate's sensor, and the contact distance to a wall / 2
NARROW_M = 0.55               # [m] --aisles: a place with less room than this to the next thing is in a narrow aisle (views.NARROW_M)
CONTACT_ROBOTS = 0.25         # [m] centre distance counted as contact (width 0.20 m plus 0.05)
CONTACT_WALL = 0.10           # [m] half width: the centre this close to a true obstacle is a contact
RAYS = {'lidar': 360, 'rgbd': 174, 'rgbd_mast': 174, 'd455_mast': 174}
SENSORS = sorted(RAYS)        # profiles of config/sensors.yaml


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(PKG, 'scripts', f'{name}.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


class World:
    """True occupancy (bool), cell size RES, origin (x, y)."""

    def __init__(self, occ, origin):
        self.occ, self.origin = occ, origin
        self.dist = ndimage.distance_transform_edt(~occ) * RES

    def cells(self, x, y):
        return (np.floor((np.asarray(y) - self.origin[1]) / RES).astype(int),
                np.floor((np.asarray(x) - self.origin[0]) / RES).astype(int))

    def clearance(self, x, y):
        r, c = self.cells(x, y)
        h, w = self.occ.shape
        return float(self.dist[r, c]) if 0 <= r < h and 0 <= c < w else 0.0


def make_world(spec):
    if not spec.startswith('hall:'):
        import check_worlds
        import worldmap
        import yaml
        with open(os.path.join(PKG, 'config', 'worlds.yaml')) as fh:
            cfg = yaml.safe_load(fh)[spec]
        g = worldmap.true_map(check_worlds.world_path(spec, cfg))
        return World(g.data > 0, g.origin)
    parts = spec.split(':')
    w, h = (float(v) for v in parts[1].split('x'))
    opt = dict(p.split('=') for p in parts[2:])
    rng = random.Random(int(opt.get('seed', 0)))
    m = 0.5
    occ = np.zeros((int((h + 2 * m) / RES), int((w + 2 * m) / RES)), bool)

    def box(x0, y0, x1, y1):
        occ[max(0, int((y0 + m) / RES)):int((y1 + m) / RES) + 1, max(0, int((x0 + m) / RES)):int((x1 + m) / RES) + 1] = True
    box(-0.2, -0.2, w + 0.2, 0.0)
    box(-0.2, h, w + 0.2, h + 0.2)
    box(-0.2, -0.2, 0.0, h + 0.2)
    box(w, -0.2, w + 0.2, h + 0.2)
    rooms = int(opt.get('rooms', 0))
    for k in range(1, rooms):                         # cross walls with one 2 m door each, alternating sides
        x = w * k / rooms
        door = h * (0.25 if k % 2 else 0.75)
        box(x - 0.1, 0.0, x + 0.1, door - 1.0)
        box(x - 0.1, door + 1.0, x + 0.1, h)
    if 'aisle' in opt:                                # one rack 1 m deep along the lower wall, GAP metres from it
        box(3.0, float(opt['aisle']), w - 3.0, float(opt['aisle']) + 1.0)
    if 'racks' in opt:                                # rows of racks 1 m deep with 2.5 m aisles, along x or across it (y)
        lo, hi = 7.0, w - 2.5                         # the start area and a cross aisle at both ends stay clear
        if opt['racks'] == 'x':
            for y in np.arange(2.5, h - 3.4, 3.5):
                box(lo, y, hi, y + 1.0)
        else:
            for x in np.arange(lo, hi - 0.9, 3.5):
                box(x, 2.5, x + 1.0, h - 2.5)
    for _ in range(int(opt.get('clutter', 0))):
        a, b = rng.uniform(0.6, 1.8), rng.uniform(0.6, 1.8)
        x, y = rng.uniform(6.5, w - 2.5), rng.uniform(1.6, h - 1.6 - b)
        if x > 6.0:                                   # the start area (first 6 m) stays clear
            box(x, y, min(x + a, w), y + b)
    return World(occ, (-m, -m))


def formation_poses(name, n, spacing, x, y, yaw):
    """World start poses of a formation with its leader (slot 0) at (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    if name == 'scatter':
        rng = random.Random(int(spacing * 100))
        out = [(0.0, 0.0)]
        while len(out) < n:
            p = (-rng.uniform(0.0, 4.5), rng.uniform(-4.0, 4.0))
            if all(math.dist(p, q) >= 0.9 for q in out):
                out.append(p)
    else:
        def slot(k):
            side = 1 if k % 2 else -1
            return {'column': (-k * spacing, 0.0), 'row': (0.0, side * ((k + 1) // 2) * spacing),
                    'wedge': (-((k + 1) // 2) * spacing, side * ((k + 1) // 2) * spacing),
                    'two_columns': (-(k // 2) * spacing, -(k % 2) * spacing),
                    'circle': (1.6 * (math.cos(2 * math.pi * k / n) - 1), 1.6 * math.sin(2 * math.pi * k / n))}[name]
        out = [slot(k) for k in range(n)]
    return [(x + c * u - s * v, y + s * u + c * v, yaw) for u, v in out]


class Robot:
    def __init__(self, name, pose, speed):
        self.name, self.pose, self.speed = name, list(pose), speed
        self.cmd, self.cmd_t = (0.0, 0.0), -1.0
        self.path, self.handle, self.at, self.progress = None, None, 0, None
        self.goal_yaw, self.crab = None, 0.0
        self.scan_from, self.path_m = None, 0.0
        self.scan_off_until, self.moved_t, self.moved_from = -1.0, 0.0, tuple(pose[:2])
        self.spin, self.slip = False, [0.0, 0.0, 0.0]      # wheels turn on the spot; error of the published pose


class Sim:
    def __init__(self, a):
        self.a, self.world = a, make_world(a.world)
        self.rng = random.Random(a.seed)
        import layouts
        import yaml
        if a.formation:
            name, _, sp = a.formation.partition(':')
            self.start = formation_poses(name, a.n, float(sp or 0.8), *a.at)
        else:
            with open(os.path.join(PKG, 'config', 'start_layouts.yaml')) as fh:
                self.start = layouts.poses(yaml.safe_load(fh), a.world, a.layout, a.n)
        self.names = layouts.names(a.n)
        bad = [k for k, p in zip(self.names, self.start, strict=False) if self.world.clearance(p[0], p[1]) < 0.2]
        if bad:
            raise SystemExit(f'start poses of {bad} are not in free space')
        fake_ros.install()
        self.bus = fake_ros.Bus()
        self.bus.log = []
        with open(os.path.join(PKG, 'config', 'sensors.yaml')) as fh:
            prof = yaml.safe_load(fh)[a.sensor]
        self.fov, self.rays, (self.rmin, self.rmax) = prof['fov'], RAYS[a.sensor], prof['range']
        self.rmax = min(self.rmax, a.sees) if a.sees else self.rmax
        self.sensor_in_base = [float(v) for v in prof['pose_in_base']]
        self.robots = {k: Robot(k, p, a.speed) for k, p in zip(self.names, self.start, strict=False)}
        self.err = {k: (self.rng.uniform(-1, 1) * a.pose_error, self.rng.uniform(-1, 1) * a.pose_error)
                    for k in self.names}
        h, w = self.world.occ.shape
        self.map, self.nr = np.full((h, w), -1, np.int8), np.zeros((h, w), bool)
        self.pending, self.known_msg, self.contacts, self.events = [], None, [], []
        self.crop, self.relax = None, {}
        self.bus.subs['/team/nav_relax'] = [(lambda m: self.relax.update(
            {json.loads(m.data)['robot']: json.loads(m.data)['until']}), None)]
        self.failures = [self.parse_failure(f) for f in a.fail]
        self.nodes()

    @staticmethod
    def parse_failure(text):
        m = re.fullmatch(r'(dead|mute|scan|slow|block|spin):(robot\d+)@([\d.]+)(?:\+([\d.]+))?', text)
        if not m:
            raise SystemExit(f'--fail {text}: expected dead|mute|scan|slow|block|spin:robotK@T[+DURATION]')
        return {'kind': m.group(1), 'robot': m.group(2), 't': float(m.group(3)), 'dur': float(m.group(4) or 1e9)}

    # ------------------------------------------------------------ the real nodes, parameters as launch + division_go.sh
    def nodes(self):
        import layouts
        import sector_division
        a, bus, n = self.a, self.bus, self.a.n
        import yaml
        flat, out = layouts.flat(self.start), a.out
        groups = sector_division.Division(self.start, 0, self.names, 'higher').groups if n > 1 else [[]]
        rear = set(groups[0]) if len(groups) > 1 else set()
        S = {k: load_script(k) for k in ('allocator', 'coordinator', 'division_leader', 'explorer', 'reservation',
                                         'separation_guard', 'free_extent')}
        for k in self.names:
            bus.servers[f'/{k}/compute_path_to_pose'] = lambda g, r=k: self.serve_plan(r, g)
            bus.servers[f'/{k}/follow_path'] = lambda g, r=k: self.serve_follow(r, g)
        extra = {}
        for kv in a.param:
            k, _, v = kv.partition('=')
            extra[k] = json.loads(v) if re.fullmatch(r'-?[\d.]+|true|false', v) else v
        extra.setdefault('nav_reverse', self.fov < 6.0)
        extra.setdefault('joint_tours', bool(self.fov < 6.0 and a.strategy == 'sector_division'))
        extra.setdefault('quick_goals', bool(self.fov < 6.0 and a.strategy == 'sector_division'))
        extra.setdefault('taken_cost', float(self.fov < 6.0 and a.strategy == 'sector_division'))
        extra.setdefault('curve_radius_m', 0.7 if self.fov < 6.0 else 0.0)              # as the launch file
        self.driven = {k: set() for k in self.names}
        self.shots, self.planner = {}, None                             # --pictures: when each camera takes one, as picture_recorder.py
        if a.pictures:
            import pictures
            import views
            with open(os.path.join(PKG, 'config', 'sensors.yaml')) as fh:
                color = yaml.safe_load(fh)[a.sensor]['color']
            yaws = [math.radians(float(v)) for v in a.picture_yaws.split(',')] if a.picture_yaws else \
                [math.radians(m['yaw']) for m in color['cameras'].values()]
            self.picture_fov, self.sides, front = color['fov'], a.picture_sides, next(iter(color['cameras'].values()))
            self.shots = {(k, y): pictures.Selection(0.3, math.radians(15)) for k in self.names for y in yaws}
            self.wanted, self.wanted_t = views.Wanted() if a.picture_rule == 'needed' else None, -1e9
            self.best = {k: views.BestView(self.wanted, s, a.picture_hold) for k, s in self.shots.items()} if self.wanted and a.picture_hold > 0 else {}
            extra.setdefault('view_round', True)
            self.planner = bus.make(load_script('view_planner').ViewPlanner, 'station', out_dir=out, map_topic='/map_planning', camera_yaws=yaws,
                                    camera_fovs=[color['fov']] * len(yaws), sides=a.picture_sides, save_rule=a.picture_rule,
                                    camera_z=front['z'], camera_up_deg=front['up'], image=color['image'], wall_height_m=a.wall_height)
        self.allocator = bus.make(S['allocator'].Allocator, 'station', n_robots=n, out_dir=out, strategy=a.strategy,
                                  planning_map=True, abort_blacklists_frontier=True, blacklist_expiry_s=120.0, sensor_range=self.rmax,
                                  sensor_fov=self.fov, **extra)
        self.coord = bus.make(S['coordinator'].Coordinator, 'station', n_robots=n, out_dir=out,
                              time_limit=float(a.limit), stop_rule='completion', completion_ticks=30)
        if a.strategy == 'sector_division':
            self.leader = bus.make(S['division_leader'].DivisionLeader, self.names[0], n_robots=n, start_poses=flat,
                                   out_dir=out, measure_max_step_m=self.rmax, sensor_range=self.rmax,
                                   div_lateral_report_max_m=self.rmax - 0.5,
                                   **{k: v for k, v in extra.items() if k.startswith(('div_', 'measure_'))})
        self.book = bus.make(S['reservation'].Reservations, 'station', out_dir=out,
                             v_res=sys.modules['interrobot'].V_RES_SHARE * a.speed)
        for k in self.names:
            bus.make(S['separation_guard'].SeparationGuard, robot_name=k, out_dir=out)
            bus.make(S['free_extent'].FreeExtent, robot_name=k, start_poses=flat, sensor_in_base=self.sensor_in_base)
            bus.make(S['explorer'].Explorer, robot_name=k, arrival_time=1.0 if extra['quick_goals'] else 3.0,
                     run_out=a.sensor != 'lidar', out_dir=out, use_reservation=True, map_topic='/map_planning',
                     nav_map=a.team_map, sensor_in_base=self.sensor_in_base,
                     boot_mode='scan_limited', boot_direction=-1 if k in rear else 1,
                     boot_follow=k not in rear and k != self.names[0] and a.strategy == 'sector_division',
                     boot_reverse_timeout_s=150.0, boot_reverse_keep_clear_m=1.5)
            bus.subs.setdefault(f'/{k}/cmd_vel', []).append((lambda m, r=k: self.to_guard(r, m.linear.x, m.angular.z), k))
            bus.subs.setdefault(f'/{k}/cmd_vel_nominal', []).append((lambda m, r=k: self.on_cmd(r, m), k))

    def to_guard(self, k, v, w):
        m = fake_ros.Msg()
        m.twist.linear.x, m.twist.angular.z = v, w
        self.bus.publish(f'/{k}/cmd_vel_guard_in', m, k)

    def on_cmd(self, k, m):
        self.robots[k].cmd, self.robots[k].cmd_t = (m.twist.linear.x, m.twist.angular.z), self.bus.t

    # ------------------------------------------------------------ planner and path follower
    def serve_plan(self, k, goal):
        fut, handle = fake_ros.Future(), fake_ros.GoalHandle(lambda h: None)
        p = goal.goal.pose.position
        path = None if self.rng.random() < self.a.refuse else self.plan(k, (p.x, p.y))
        res = fake_ros.Msg(status=4 if path else 6)
        path = path or []
        ahead = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(path, path[1:], strict=False)]       # it drives forward only
        M = fake_ros.Msg                                                                                  # noqa: N806
        res.result.path.poses = [M(pose=M(position=M(x=x, y=y), orientation=M(z=math.sin(h / 2), w=math.cos(h / 2))))
                                 for (x, y), h in zip(path, [*ahead, *ahead[-1:]], strict=False)]
        o = goal.goal.pose.orientation
        res.result.path.goal_yaw = 2.0 * math.atan2(o.z, o.w)
        handle.result_future.set(res)
        fut.set(handle)
        return fut

    def plan(self, k, goal):
        """Dijkstra on 0.1 m cells that are known free in /map_planning, 0.25 m clear and not under a teammate."""
        import logic
        m = self.plan_msg
        g = np.asarray(m.data).reshape(m.info.height, m.info.width)
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        me = self.robots[k].pose
        if self.a.team_map:                           # team_awareness.py nav_map
            mates = [(r.pose[0], r.pose[1], self.bus.t - r.moved_t >= 2.0) for o, r in self.robots.items() if o != k]
            g = logic.stamp_teammates(g, RES, (ox, oy), me[:2], mates, self.bus.t < self.relax.get(k, -1.0))
        else:                                         # obstacle layer: teammates within 8 m, body only
            mates = [(r.pose[0], r.pose[1], False) for o, r in self.robots.items()
                     if o != k and math.dist(r.pose[:2], me[:2]) < 8.0]
            g = logic.stamp_teammates(g, RES, (ox, oy), me[:2], mates)
        d = ndimage.distance_transform_edt((g >= 0) & (g < 25)) * RES
        d = d[::2, ::2]
        h, w = d.shape
        x0, y0 = self.robots[k].pose[:2]
        s, e = (int((y0 - oy) / 0.1), int((x0 - ox) / 0.1)), (int((goal[1] - oy) / 0.1), int((goal[0] - ox) / 0.1))
        if not (0 <= e[0] < h and 0 <= e[1] < w) or d[e] < (NARROW_M if self.a.aisles == 'refused' else 0.25):
            return None
        cost, prev, heap = {s: 0.0}, {}, [(math.dist(s, e), s)]
        while heap:
            _, c = heapq.heappop(heap)
            if c == e:
                break
            for dr, dc, step in ((0, 1, 1), (1, 0, 1), (0, -1, 1), (-1, 0, 1), (1, 1, 1.414), (1, -1, 1.414),
                                 (-1, 1, 1.414), (-1, -1, 1.414)):
                q = (c[0] + dr, c[1] + dc)
                if not (0 <= q[0] < h and 0 <= q[1] < w):
                    continue
                clear = d[q]
                if clear < 0.25 and math.dist(q, s) > 4:
                    continue
                v = cost[c] + step * (1.0 + 2.0 * max(0.0, 0.8 - clear))
                if v < cost.get(q, 1e18):
                    cost[q], prev[q] = v, c
                    heapq.heappush(heap, (v + math.dist(q, e), q))
        if e not in prev:
            return None
        cells = [e]
        while cells[-1] != s:
            cells.append(prev[cells[-1]])
        pts = [(ox + (c + 0.5) * 0.1, oy + (r + 0.5) * 0.1) for r, c in cells[::-1]]
        if len(pts) > 9:                              # smooth the 8-connected staircase
            arr = np.array(pts)
            for _ in range(2):
                arr[1:-1] = (arr[:-2] + arr[1:-1] + arr[2:]) / 3.0
            pts = [tuple(p) for p in arr]
        return [(x0, y0), *pts[1:-1], tuple(goal)]

    def serve_follow(self, k, goal):
        r, fut = self.robots[k], fake_ros.Future()
        r.handle = fake_ros.GoalHandle(lambda h, r=r: self.end(r, 5) if r.handle is h else None)
        q = goal.path.goal_yaw
        r.goal_yaw = q if isinstance(q, float) and self.fov < 6.0 else None
        r.path, r.at, r.progress = [(p.pose.position.x, p.pose.position.y) for p in goal.path.poses], 0, None
        fut.set(r.handle)
        return fut

    def end(self, r, status):
        h, r.handle, r.path = r.handle, None, None
        h.result_future.set(fake_ros.Msg(status=status))
        self.to_guard(r.name, 0.0, 0.0)

    def follow(self, r):
        x, y, yaw = r.pose
        far, r.crab = math.dist((x, y), r.path[-1]), 0.0
        left = 0.0 if r.goal_yaw is None else math.remainder(r.goal_yaw - yaw, 2 * math.pi)
        if far < 0.25:
            if abs(left) < 0.2:                        # a Smac path ends with the goal heading; time of the arc
                self.end(r, 4)
            else:
                self.to_guard(r.name, 0.0, math.copysign(r.speed / 0.8, left))
            return
        t = self.bus.t
        if self.a.aisles == 'stuck' and r.at and self.world.clearance(x, y) < NARROW_M and self.world.clearance(*r.path[-1]) < NARROW_M:
            self.end(r, 6)                             # the path follower gives up as soon as it is in the narrow aisle
            return
        if r.progress is None or math.dist((x, y), r.progress[1]) > 0.05 or abs(yaw - r.progress[2]) > 0.3:
            r.progress = (t, (x, y), yaw)
        elif t - r.progress[0] > 5.0:                  # SimpleProgressChecker of leader_nav2_params.yaml
            self.end(r, 6)
            return
        if r.goal_yaw is not None and 0.25 <= far < ALIGN_M:
            # the end of a Smac path: it arrives with the goal heading. Turned here, then straight to the goal whatever the heading (before 2026-12-25 it
            # turned at the goal, where explorer.py had stopped it already: 8 to 82 deg off; Gazebo 8 to 14 deg in the median, 1 of 269 goals above 40)
            if abs(left) >= 0.2:
                self.to_guard(r.name, 0.0, math.copysign(r.speed / 0.8, left))
            else:
                r.crab = math.remainder(math.atan2(r.path[-1][1] - y, r.path[-1][0] - x) - yaw, 2 * math.pi)
                self.to_guard(r.name, 0.5 * r.speed, 0.0)
            return
        while r.at < len(r.path) - 1 and math.dist((x, y), r.path[r.at]) < 0.6:
            r.at += 1
        tx, ty = r.path[r.at]
        e = math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw), math.cos(math.atan2(ty - y, tx - x) - yaw))
        if abs(e) > math.pi / 4:                       # time of the arc, see the module text
            self.to_guard(r.name, 0.0, math.copysign(r.speed / 0.8, e))
        else:
            v = r.speed * (0.5 if abs(e) > 0.35 else 1.0)
            self.to_guard(r.name, v, max(-v / 0.8, min(v / 0.8, 2.0 * v * math.sin(e) / 0.6)))

    # ------------------------------------------------------------ sensing and the merged map
    def cast(self, k):
        """(filtered ranges, raw ranges, angles in the robot frame): walls, and teammates in the raw scan only."""
        x, y, yaw = self.robots[k].pose
        ang = np.linspace(-self.fov / 2, self.fov / 2, self.rays, endpoint=self.fov < 6.0)
        s = np.arange(self.rmin, self.rmax, RES * 0.8)
        ca, sa = np.cos(yaw + ang), np.sin(yaw + ang)
        rr, cc = self.world.cells(x + np.outer(ca, s), y + np.outer(sa, s))
        h, w = self.world.occ.shape
        hit = self.world.occ[np.clip(rr, 0, h - 1), np.clip(cc, 0, w - 1)]
        wall = np.where(hit.any(1), s[hit.argmax(1)], np.inf)
        mate = np.full(ang.size, np.inf)
        for o, q in self.robots.items():
            if o != k:
                dx, dy = q.pose[0] - x, q.pose[1] - y
                along, across = dx * ca + dy * sa, np.abs(-dx * sa + dy * ca)
                mate = np.where((along > 0) & (across < BODY), np.minimum(mate, along), mate)
        raw = np.minimum(wall, mate)
        raw[raw > self.rmax] = np.inf
        return np.where(mate < wall, np.inf, wall), raw, ang, np.minimum(np.minimum(wall, mate), self.rmax)

    def sense(self, k):
        r = self.robots[k]
        if r.scan_off_until > self.bus.t or k in self.bus.dead:
            return
        filt, raw, ang, reach = self.cast(k)
        # angles in the scan frame, which is turned by sensor_in_base yaw against the base (pi for the LiDAR)
        stamp = fake_ros.Msg(sec=int(self.bus.t), nanosec=int(self.bus.t % 1 * 1e9))
        msg = {'header': fake_ros.Msg(stamp=stamp),
               'angle_min': float(ang[0]) - self.sensor_in_base[2], 'angle_increment': float(ang[1] - ang[0]), 'range_min': self.rmin}
        self.bus.publish(f'/{k}/scan', fake_ros.Msg(ranges=raw, **msg), k)
        self.bus.publish(f'/{k}/scan_filtered', fake_ros.Msg(ranges=filt, **msg), k)
        p, q = r.pose, r.scan_from
        if q is not None and math.dist(p[:2], q[:2]) < 0.5 and abs(math.remainder(p[2] - q[2], 2 * math.pi)) < 0.5:
            return
        r.scan_from = tuple(p)
        ex, ey = self.err[k]
        s = np.arange(0.0, self.rmax, RES * 0.8)
        ca, sa = np.cos(p[2] + ang), np.sin(p[2] + ang)
        rr, cc = self.world.cells(p[0] + ex + np.outer(ca, s), p[1] + ey + np.outer(sa, s))
        seen = (s[None, :] < reach[:, None] - RES) & (s[None, :] >= (0.0 if self.fov > 6 else self.rmin))
        ret = np.isfinite(filt)
        hr, hc = self.world.cells(p[0] + ex + ca[ret] * (filt[ret] + RES / 2), p[1] + ey + sa[ret] * (filt[ret] + RES / 2))
        # depth camera: a ray that saw nothing is free in the SLAM map too (logic.free_rays); LiDAR: only in /map_planning
        has_return = (np.isfinite(raw) | (np.isposinf(filt) & (self.fov < 6.0)))[:, None]
        self.pending.append((self.bus.t + MAP_DELAY_S, k, (rr[seen & has_return], cc[seen & has_return]),
                             (rr[seen & ~has_return], cc[seen & ~has_return]), (hr, hc)))

    def merge(self):
        import logic
        h, w = self.map.shape

        def ok(rc):
            r, c = rc
            m = (r >= 0) & (r < h) & (c >= 0) & (c < w)
            return r[m], c[m]
        for item in [p for p in self.pending if p[0] <= self.bus.t]:
            self.pending.remove(item)
            if self.bus.silent(item[1]):
                continue
            free, none, occ = ok(item[2]), ok(item[3]), ok(item[4])
            keep = self.map[free] < 65
            self.map[free[0][keep], free[1][keep]] = 0
            self.nr[none] = True
            self.map[occ] = 100
        rows, cols = np.nonzero(self.map >= 0)
        self.crop = logic.grow_crop(rows, cols, self.crop)
        if self.crop is None:
            return
        r0, r1, c0, c1 = max(0, self.crop[0]), min(h, self.crop[1]), max(0, self.crop[2]), min(w, self.crop[3])

        def grid(data, r, c):
            m = fake_ros.Msg(data=data.ravel())
            m.info.resolution, (m.info.height, m.info.width) = RES, data.shape
            m.info.origin.position.x = self.world.origin[0] + c * RES
            m.info.origin.position.y = self.world.origin[1] + r * RES
            return m
        src = self.map.copy()
        src[(src < 0) & self.nr] = 0
        self.plan_msg = grid(logic.gap_fill(src)[0], 0, 0)
        self.bus.publish('/map', grid(self.map[r0:r1, c0:c1].copy(), r0, c0), None, True)
        self.bus.publish('/map_planning', self.plan_msg, None, True)

    # ------------------------------------------------------------ run
    def fail_now(self):
        t = self.bus.t - (self.coord.t_start or 0.0)
        for f in self.failures:
            if self.coord.t_start is None or f.get('done') or t < f['t']:
                continue
            f['done'] = True
            r = self.robots[f['robot']]
            self.events.append({'t': round(t, 1), 'failure': f['kind'], 'robot': f['robot']})
            if f['kind'] == 'dead':
                self.bus.dead.add(f['robot'])
                r.cmd = (0.0, 0.0)
            elif f['kind'] == 'mute':
                self.bus.muted[f['robot']] = self.bus.t + f['dur']
            elif f['kind'] == 'scan':
                r.scan_off_until = self.bus.t + f['dur']
            elif f['kind'] == 'slow':
                r.speed *= 0.3
            elif f['kind'] == 'block':
                r.speed = 0.0
            elif f['kind'] == 'spin':
                r.spin = True

    def move(self):
        for r in self.robots.values():
            if r.name in self.bus.dead:
                continue
            if r.path is not None:
                self.follow(r)
            v, w = r.cmd if self.bus.t - r.cmd_t <= 0.5 else (0.0, 0.0)    # controller reference_timeout 0.5 s
            if r.scan_off_until > self.bus.t:
                v = w = 0.0                                                # the supervisor stops on a stale scan
            if r.spin and v < 0:                       # it backs out. SIMPLIFICATION: SLAM then finds the position again
                r.spin, r.slip = False, [0.0, 0.0, 0.0]
            if r.spin and (v or w):                    # against an obstacle: only the estimate moves (n7_rel_r11: 25 deg/s)
                r.slip = [r.slip[0] - 0.1 * DT, r.slip[1], r.slip[2] + 0.45 * DT]
                v = w = 0.0
            x, y, yaw = r.pose
            sign = 1.0 if v >= 0 else -1.0
            way = yaw + (r.crab if r.path is not None else 0.0)
            if v and self.world.clearance(x + sign * 0.2 * math.cos(way), y + sign * 0.2 * math.sin(way)) < 0.15:
                v = 0.0
            yaw, way = yaw + w * DT, way + w * DT
            x, y = x + v * DT * math.cos(way), y + v * DT * math.sin(way)
            r.path_m += abs(v) * DT
            r.pose = [x, y, math.atan2(math.sin(yaw), math.cos(yaw))]
            if math.dist((x, y), r.moved_from) > 0.1:
                r.moved_t, r.moved_from = self.bus.t, (x, y)
            if self.world.clearance(x, y) < CONTACT_WALL:
                self.contacts.append((round(self.bus.t, 1), r.name, 'wall'))
        ks = list(self.robots)
        for i, a in enumerate(ks):
            for b in ks[i + 1:]:
                if math.dist(self.robots[a].pose[:2], self.robots[b].pose[:2]) < CONTACT_ROBOTS:
                    self.contacts.append((round(self.bus.t, 1), a, b))

    def run(self):
        from std_msgs.msg import String
        wall, k = time.time(), 0
        while not self.coord.result and self.bus.t < self.a.limit + 60:
            t = k * DT
            if k % 2 == 0:
                for name, r in self.robots.items():
                    ex, ey = self.err[name]
                    self.bus.publish('/team/pose', String(data=json.dumps(
                        {'robot': name, 'x': r.pose[0] + ex + r.slip[0], 'y': r.pose[1] + ey + r.slip[1],
                         'yaw': r.pose[2] + r.slip[2]})), name)
            if k % 5 == 0:
                for name in self.names:
                    self.sense(name)
            if k % 4 == 0:
                for name, r in self.robots.items():
                    self.driven[name].add((int(r.pose[0] // 0.5), int(r.pose[1] // 0.5)))
                for (name, turn), key in self.shots.items():
                    x, y, yaw = self.robots[name].pose
                    shot = (x + self.err[name][0], y + self.err[name][1], yaw + turn, self.picture_fov)
                    if name in self.bus.dead:
                        continue
                    needed, place = self.needed(shot), (x, y, yaw)
                    if needed is not None and (name, turn) in self.best:
                        best = self.best[name, turn].offer(self.bus.t, place, shot)
                        if best is None:
                            continue
                        place, shot, _ = best
                    elif not key.wants(*place, needed):
                        continue
                    key.saved(*place)
                    if self.wanted:
                        self.wanted.saved(shot)
                    self.bus.publish('/team/pictures', String(data=json.dumps(
                        dict(zip(('x', 'y', 'yaw', 'fov'), shot, strict=True), robot=name, camera='c'))), name)
            if k % 10 == 0:
                self.merge()
            self.fail_now()
            self.bus.advance(t)
            self.move()
            k += 1
        return self.report(time.time() - wall)

    def needed(self, shot):
        """The question of picture_recorder.py with save_rule needed."""
        m = self.planner.map_msg
        if self.wanted is None or m is None:
            return None
        if self.bus.t - self.wanted_t >= 5.0:
            import views
            self.wanted_t, o = self.bus.t, m.info.origin.position
            self.wanted.use_map(views.ViewMap(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width), m.info.resolution, (o.x, o.y),
                                              views.RULES[self.sides]))
        return lambda: self.wanted.wants(shot)

    def report(self, wall):
        reach = self.reachable()
        known = (self.map == 0) & reach
        a, sec = self.allocator, self.allocator.sectors
        done = getattr(sec, 'done', set()) if sec else set()
        n_reg = getattr(sec, 'n', 0) if sec else 0
        t0 = self.coord.t_start or 0.0
        out = {'label': 'PLANNED (offline fastsim), not Gazebo', 'world': self.a.world, 'n': self.a.n,
               'start': self.a.formation or self.a.layout, 'sensor': self.a.sensor, 'seed': self.a.seed,
               'failures': self.events, 'result': self.coord.result or 'NEVER_STARTED',
               'time_s': round(self.bus.t - t0, 1), 'coverage_pct': round(100.0 * known.sum() / max(1, reach.sum()), 1),
               'regions_done': f'{len(done)}/{n_reg}', 'granted': a.counts['granted'], 'released': a.counts['released'],
               'visits': a.counts.get('visit_results'), 'make_way': a.counts.get('make_way_results'),
               'no_work_s': a.counts['no_work_cycles'], 'path_m': {k: round(r.path_m, 1) for k, r in self.robots.items()},
               **({} if self.planner is None else {'views': {**(a.counts.get('views') or {}), **self.photographed()},
                                                       'view_goals': a.counts.get('view_results'),
                                                       'view_goals_near': a.counts.get('view_grants_near'), 'run_ups': a.counts.get('run_up_results')}),
               'floor_driven_by_two_pct': self.driven_twice(),
               'contacts': len({(c[1], c[2], int(c[0] // 5)) for c in self.contacts}), 'contact_list': self.contacts[:3],
               'wall_s': round(wall, 1)}
        return out

    def photographed(self) -> dict:
        """Share [%] of the outline that has at least one, and at least two pictures, on the map of the end."""
        import views
        m, o = self.planner.map_msg, self.planner.map_msg.info.origin.position
        vm = views.ViewMap(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width), m.info.resolution, (o.x, o.y), views.RULES[self.sides])
        n = vm.seen(self.planner.shots)[0][~vm.floor]
        return {f'outline_{k}_pct': round(100.0 * float((n >= k).mean()), 1) for k in (1, 2)}

    def driven_twice(self) -> float:
        """Of the 0.5 m squares that any robot drove through: how many did two or more robots drive through?"""
        squares = [c for cells in self.driven.values() for c in cells]
        return round(100.0 * sum(squares.count(c) > 1 for c in set(squares)) / max(1, len(set(squares))), 1)

    def reachable(self):
        free = self.world.dist > 0.2
        lab, _ = ndimage.label(free)
        r, c = self.world.cells(self.start[0][0], self.start[0][1])
        return ndimage.binary_dilation(lab == lab[r, c], iterations=4) & ~self.world.occ

    def png(self, path):
        import cv2
        img = np.full((*self.map.shape, 3), 200, np.uint8)
        img[self.map == 0] = 255
        img[self.world.occ] = (170, 170, 170)
        img[self.map == 100] = 0
        img = cv2.resize(img[::-1], None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        for k, r in self.robots.items():
            rr, cc = self.world.cells(r.pose[0], r.pose[1])
            p = (int(cc) * 2, (self.map.shape[0] - int(rr)) * 2)
            cv2.circle(img, p, 6, (0, 0, 220), -1)
            cv2.putText(img, k[5:], (p[0] + 7, p[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 220), 2)
        cv2.imwrite(path, img)


def parser():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--world', default='depot')
    p.add_argument('--layout', default='assembled_column_08')
    p.add_argument('--formation', default='', help='column|row|wedge|two_columns|circle|scatter[:spacing]; replaces --layout')
    p.add_argument('--at', type=float, nargs=3, default=[6.0, 4.0, 0.0], help='leader pose of --formation')
    p.add_argument('-n', type=int, default=7)
    p.add_argument('--sensor', choices=SENSORS, default='lidar')
    p.add_argument('--strategy', default='sector_division')
    p.add_argument('--limit', type=float, default=300.0)
    p.add_argument('--speed', type=float, default=0.45)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--pose-error', type=float, default=0.0, help='[m] largest constant map offset per robot')
    p.add_argument('--refuse', type=float, default=0.0, help='probability that a plan request is refused')
    p.add_argument('--no-team-map', dest='team_map', action='store_false', help='planner as before nav_team_map')
    p.add_argument('--fail', action='append', default=[], help='dead|mute|scan|slow|block|spin:robotK@T[+DURATION]')
    p.add_argument('--sees', type=float, default=0.0, help='[m] the sensor sees no farther than this. With 4.0 the middle of the narrow aisle of '
                                                           'factory_real stays unknown from outside, as in Gazebo (n7_fast2)')
    p.add_argument('--aisles', choices=('open', 'refused', 'stuck'), default='open', help='what happens in a narrow aisle: nothing special; the planner finds '
                                                                                          'no path into it; or the path follower gives up inside')
    p.add_argument('--pictures', action='store_true', help='picture cameras and the picture round, as pictures:=true')
    p.add_argument('--picture-rule', choices=('needed', 'all'), default='all', help='as the launch argument picture_rule')
    p.add_argument('--wall-height', type=float, default=5.0, help='[m] as the launch argument wall_height_m')
    p.add_argument('--picture-hold', type=float, default=2.0, help='[s] as the launch argument picture_hold_s')
    p.add_argument('--picture-sides', choices=['one_side', 'three_sides'], default='one_side', help='as the launch argument picture_sides')
    p.add_argument('--picture-yaws', default='', help='[deg] other directions of the picture cameras, e.g. 0 or 45,-45')
    p.add_argument('--param', action='append', default=[], help='allocator / leader parameter name=value')
    p.add_argument('--out', default='', help='node output folder (default: temporary)')
    p.add_argument('--png', default='')
    p.add_argument('--log', action='store_true')
    return p


def simulate(argv):
    a = parser().parse_args(argv)
    a.out = a.out or tempfile.mkdtemp(prefix='fastsim_')
    sim = Sim(a)
    out = sim.run()
    out['out_dir'] = a.out
    if a.png:
        sim.png(a.png)
    if a.log:
        for line in sim.bus.log:
            print(*line)
    return out


if __name__ == '__main__':
    print(json.dumps(simulate(sys.argv[1:])))
