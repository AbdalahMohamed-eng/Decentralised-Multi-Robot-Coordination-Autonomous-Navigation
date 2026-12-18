#!/usr/bin/env python3
"""Validation probe: drives fault-injection scenarios against a running Gazebo simulation and
measures the outcome on Gazebo GROUND TRUTH. Run only through sim_run.sh (isolated namespace).

    probe.py <scenario> [options]      results -> $HOME_OUT/result.json

Gazebo results are simulation evidence only; they say nothing about physical safety.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import Parameter as Parameter_, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan, Range
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

from langrobot_msgs.msg import FollowerState, LeaderState, SafetyStatus
from langrobot_formation.leader_state_publisher import yaw_from_quat
from langrobot_formation.metrics_logger import rect, rects_overlap

# 7 robots unless the assemble CLI asked for fewer (ASSEMBLY_REQUEST, validated there)
N_ROBOTS = int(json.loads(os.environ.get('ASSEMBLY_REQUEST') or '{}').get('robots', 7))
ROBOTS = ['leader'] + [f'follower_{i}' for i in range(1, N_ROBOTS)]
FOLLOWERS = ROBOTS[1:]
IDS = {r: i + 1 for i, r in enumerate(ROBOTS)}
LEN, WID, BUMPER = 0.34, 0.20, 0.171
SENSORS = ['front', 'front_left', 'front_right', 'rear', 'rear_left', 'rear_right', 'rear_outer_left',
           'rear_outer_right']
OUT = os.environ.get('HOME_OUT', '.')
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _seg_dist(p, a, b):
    ax, ay, bx, by = *a, *b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def poly_distance(a, b):
    """Distance between two convex quads (0 if they overlap)."""
    if rects_overlap(a, b):
        return 0.0
    return min(min(_seg_dist(p, q[i], q[(i + 1) % 4]) for p in o for i in range(4))
               for o, q in ((a, b), (b, a)))


class Probe(Node):

    def __init__(self):
        super().__init__('validation_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.gt, self.gt_hist = {}, {r: [] for r in ROBOTS}
        self.safety, self.safety_log = {}, []
        self.fstate, self.leader, self.leader_rx = {}, None, None
        self.cmd, self.phase, self.phase_log = {}, None, []
        self.cmd_hist = {}
        self.wall_of = []            # (sim time, wall time) samples
        self.ack_hist = {}           # robot -> [(sim, wall, stop latched)]
        self.counts, self.tf, self.tf_parents = {}, {}, {}
        self.min_pair, self.min_pair_who, self.collisions = math.inf, '', []
        self.obstacles = {}          # name -> (cx, cy, yaw, sx, sy)
        self.min_clear = {}
        self.contacts = []
        self.nominal = {}            # robot -> (v, w) published at 20 Hz by the probe
        self.nom_pubs = {r: self.create_publisher(TwistStamped, f'/{r}/cmd_vel_nominal', 10) for r in ROBOTS}
        self.create_subscription(TFMessage, '/langrobot/ground_truth', self._on_gt, 50)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_fs, 100)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 20)
        self.create_subscription(String, '/langrobot/mission_phase', self._on_phase, LATCHED)
        for r in ROBOTS:
            self.create_subscription(SafetyStatus, f'/{r}/safety_status', self._on_safety, 20)
            self.create_subscription(TwistStamped, f'/{r}/cmd_vel_stamped', lambda m, r=r: self._on_cmd(r, m), 20)
        self.last_nom = 0.0
        self.fleet, self.events = {}, []
        self.create_subscription(String, '/langrobot/fleet_status', self._on_fleet, 10)
        self.create_subscription(String, '/langrobot/fleet_events', lambda m: self.events.append(m.data), LATCHED)
        self.op_pub = self.create_publisher(String, '/langrobot/operator_command', 10)
        self.estop_pub = self.create_publisher(Bool, '/langrobot/estop', 10)
        self._param_clients = {}

    # ------------------------------------------------------------ callbacks
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _count(self, k):
        self.counts[k] = self.counts.get(k, 0) + 1

    def _on_gt(self, m):
        t = self.now()
        self.wall_of.append((t, time.time()))
        del self.wall_of[:-6000]
        for tr in m.transforms:
            r = tr.child_frame_id
            if r not in self.gt_hist:
                continue
            p = (tr.transform.translation.x, tr.transform.translation.y, yaw_from_quat(tr.transform.rotation))
            self.gt[r] = p
            h = self.gt_hist[r]
            h.append((t, *p))
            del h[:-4000]
            self._check(r, p, t)

    def _check(self, r, p, t):
        a = rect(*p, LEN, WID)
        for o, q in self.gt.items():
            if o == r:
                continue
            d = math.hypot(p[0] - q[0], p[1] - q[1])
            if d < self.min_pair:
                self.min_pair, self.min_pair_who = d, f'{r}-{o}'
            if d < LEN + 0.05 and rects_overlap(a, rect(*q, LEN, WID)):
                if not self.collisions or t - self.collisions[-1][0] > 0.5:
                    self.collisions.append((round(t, 2), f'{r}-{o}'))
        for name, (cx, cy, yaw, sx, sy) in self.obstacles.items():
            d = poly_distance(a, rect(cx, cy, yaw, sx, sy))
            k = (r, name)
            self.min_clear[k] = min(self.min_clear.get(k, math.inf), d)
            if d <= 0.0 and (not self.contacts or t - self.contacts[-1][0] > 0.5):
                self.contacts.append((round(t, 2), r, name))

    def _on_fs(self, m):
        self.fstate[m.robot_name] = (m, self.now())

    def _on_leader(self, m):
        self.leader, self.leader_rx = m, self.now()

    def _on_phase(self, m):
        self.phase = m.data
        self.phase_log.append((round(self.now(), 1), m.data))

    def _on_safety(self, m):
        h = self.ack_hist.setdefault(m.robot_name, [])
        h.append((self.now(), time.time(), bool(m.stop_latched)))
        del h[:-4000]
        prev = self.safety.get(m.robot_name)
        if prev is None or prev[0].status != m.status:
            self.safety_log.append((round(self.now(), 3), m.robot_name, int(m.status), m.detail))
        self.safety[m.robot_name] = (m, self.now())

    def _on_cmd(self, r, m):
        self.cmd[r] = (m.twist.linear.x, m.twist.angular.z, self.now())
        h = self.cmd_hist.setdefault(r, [])
        h.append((self.now(), m.twist.linear.x))
        del h[:-6000]

    def _on_fleet(self, m):
        self.fleet = json.loads(m.data)

    # ------------------------------------------------------------ helpers
    def wall_at(self, sim):
        """Wall-clock time at which simulation time ``sim`` was observed."""
        return next((w for s, w in self.wall_of if s >= sim), time.time())

    def operator(self, text, settle=1.0):
        self.op_pub.publish(String(data=text))
        self.spin(settle)

    def estop(self, repeat=3):
        self.estop_wall = time.time()           # wall-clock reference for latency measurements
        for _ in range(repeat):
            self.estop_pub.publish(Bool(data=True))
            self.spin(0.02)

    def recover(self, operator='probe', timeout=40):
        """reset (if E-stopped) and resume, waiting until the fleet monitor accepts."""
        wall = time.time()
        while time.time() - wall < timeout * 4:
            self.spin(1.0)
            if self.fleet.get('swarm') == 'ESTOP':
                self.operator(f'reset {operator}')
            elif self.fleet.get('swarm') == 'HELD':
                self.operator(f"resume {operator} {self.fleet.get('resume_code')}")
            elif self.fleet.get('swarm') == 'RUN':
                return True
        return False

    def set_param(self, node, name, value, wait=True):
        cli = self._param_clients.get(node)
        if cli is None:
            cli = self._param_clients[node] = self.create_client(SetParameters, f'{node}/set_parameters')
        wall = time.time()
        while not cli.service_is_ready() and time.time() - wall < 20:
            self.spin(0.05)
        pv = ParameterValue()
        if isinstance(value, float):
            pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, value
        elif isinstance(value, bool):
            pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, value
        else:
            pv.type, pv.string_array_value = ParameterType.PARAMETER_STRING_ARRAY, list(value)
        fut = cli.call_async(SetParameters.Request(parameters=[Parameter_(name=name, value=pv)]))
        while wait and not fut.done() and time.time() - wall < 20:
            self.spin(0.02)
        ok = fut.done() and fut.result().results[0].successful
        if wait and not ok:
            print(f'set_param {node} {name} failed', flush=True)
        return ok

    def behind(self, r, dist, lateral=0.0):
        """World point ``dist`` behind r's REAR BUMPER, ``lateral`` to its left."""
        x, y, yaw = self.gt[r]
        d = -(BUMPER + dist)
        return (x + d * math.cos(yaw) - lateral * math.sin(yaw), y + d * math.sin(yaw) + lateral * math.cos(yaw), yaw)
    def spin(self, dur=0.05):
        """Spin for ``dur`` seconds of SIM time, publishing the probe's nominal commands."""
        end, wall = self.now() + dur, time.time()
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            t = self.now()
            if self.nominal and t - self.last_nom >= 0.05:
                self.last_nom = t
                for r, (v, w) in self.nominal.items():
                    m = TwistStamped()
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.header.frame_id = f'{r}/base_footprint'
                    m.twist.linear.x, m.twist.angular.z = float(v), float(w)
                    self.nom_pubs[r].publish(m)
            if t >= end and t > 0 or time.time() - wall > 20 * dur + 30:
                return

    def wait_for(self, cond, timeout, what):
        wall = time.time()
        while time.time() - wall < timeout:
            self.spin(0.1)
            if cond():
                return True
        print(f'TIMEOUT ({timeout}s wall) waiting for {what}', flush=True)
        return False

    def speed(self, r, window=0.25):
        h = self.gt_hist[r]
        if len(h) < 2:
            return 0.0
        last = h[-1]
        for s in reversed(h[:-1]):
            if last[0] - s[0] >= window:
                return math.hypot(last[1] - s[1], last[2] - s[2]) / (last[0] - s[0])
        return 0.0

    def travelled(self, r, since):
        pts = [s for s in self.gt_hist[r] if s[0] >= since]
        return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pts, pts[1:]))

    def ahead(self, r, dist, lateral=0.0):
        """World point ``dist`` ahead of r's FRONT BUMPER, ``lateral`` to its left."""
        x, y, yaw = self.gt[r]
        d = BUMPER + dist
        return (x + d * math.cos(yaw) - lateral * math.sin(yaw), y + d * math.sin(yaw) + lateral * math.cos(yaw), yaw)

    def _ign(self, service, reqtype, req):
        p = subprocess.Popen(['ign', 'service', '-s', f'/world/world_demo/{service}', '--reqtype', reqtype,
                              '--reptype', 'ignition.msgs.Boolean', '--timeout', '5000', '--req', req],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        wall = time.time()
        while p.poll() is None and time.time() - wall < 15:
            self.spin(0.02)
        return 'true' in (p.stdout.read() or '')

    def spawn_box(self, name, cx, cy, sx=0.2, sy=0.2, h=0.4, yaw=0.0):
        sdf = (f'<?xml version=\\"1.0\\"?><sdf version=\\"1.7\\"><model name=\\"{name}\\"><static>true</static>'
               f'<pose>{cx} {cy} {h / 2} 0 0 {yaw}</pose><link name=\\"l\\"><collision name=\\"c\\"><geometry><box>'
               f'<size>{sx} {sy} {h}</size></box></geometry></collision><visual name=\\"v\\"><geometry><box>'
               f'<size>{sx} {sy} {h}</size></box></geometry></visual></link></model></sdf>')
        t0 = self.now()
        self.obstacles[name] = (cx, cy, yaw, sx, sy)
        ok = self._ign('create', 'ignition.msgs.EntityFactory', f'sdf: "{sdf}"')
        if not ok:
            print(f'spawn {name} FAILED', flush=True)
        return ok, t0

    def move_box(self, name, cx, cy):
        _, _, yaw, sx, sy = self.obstacles[name]
        self.obstacles[name] = (cx, cy, yaw, sx, sy)
        return self._ign('set_pose', 'ignition.msgs.Pose',
                         f'name: "{name}", position: {{x: {cx}, y: {cy}, z: 0.2}}')

    def remove(self, name):
        ok = self._ign('remove', 'ignition.msgs.Entity', f'name: "{name}", type: MODEL')
        self.obstacles.pop(name, None)
        return ok

    def pids(self, *needles):
        out = []
        for d in os.listdir('/proc'):
            if d.isdigit() and int(d) != os.getpid():
                try:
                    c = open(f'/proc/{d}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
                except OSError:
                    continue
                if all(n in c for n in needles) and 'probe.py' not in c and not c.startswith('/bin/bash'):
                    out.append(int(d))
        return out

    def kill(self, sig, *needles):
        p = self.pids(*needles)
        for i in p:
            os.kill(i, sig)
        print(f'signal {sig} -> {needles}: {len(p)} process(es)', flush=True)
        return len(p)

    def status(self, r):
        s = self.safety.get(r)
        return None if s is None else int(s[0].status)

    def first_status(self, r, since, statuses):
        return next((t for t, n, s, _ in self.safety_log if n == r and s in statuses and t >= since), None)

    def follower_status(self):
        return {r: (int(m.status) if self.now() - t < 1.0 else 'SILENT') for r, (m, t) in sorted(self.fstate.items())}


# ================================================================ scenarios
def ready_formation(n, extra=3.0):
    ok = n.wait_for(lambda: len(n.gt) == 7 and len(n.safety) == 7 and len(n.fstate) == 6 and n.leader is not None,
                    240, '7 robots, 7 supervisors, 6 follower states, leader state')
    fleet = bool(n.get_publishers_info_by_topic('/langrobot/fleet_status'))
    if ok and fleet:
        ok = n.wait_for(lambda: n.fleet.get('all_armed') and n.fleet.get('swarm') == 'RUN', 120, 'fleet armed and RUN')
    n.spin(extra)
    return ok


def sc_health(n, args):
    """Topics, publishers, TF tree, rates, joint states, 21 ultrasonic sensors."""
    res = {'ready': ready_formation(n, 5.0)}
    counts, subs = {}, []

    def sub(msgtype, topic, qos=qos_profile_sensor_data):
        counts[topic] = 0
        subs.append(n.create_subscription(msgtype, topic, lambda m, t=topic: counts.__setitem__(t, counts[t] + 1), qos))
    for r in ROBOTS:
        for s in SENSORS:
            sub(Range, f'/{r}/ultrasonic/{s}')
        sub(JointState, f'/{r}/joint_states')
        sub(SafetyStatus, f'/{r}/safety_status')
        sub(TwistStamped, f'/{r}/cmd_vel_stamped')
    sub(LaserScan, '/leader/scan')
    sub(LaserScan, '/leader/scan_filtered')
    sub(LeaderState, '/langrobot/leader_state')
    sub(FollowerState, '/langrobot/follower_states')
    tf = {}

    def on_tf(m):
        for t in m.transforms:
            tf.setdefault(t.child_frame_id, set()).add(t.header.frame_id)
    subs.append(n.create_subscription(TFMessage, '/tf', on_tf, 1000))
    subs.append(n.create_subscription(TFMessage, '/tf_static', on_tf, QoSProfile(
        depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    n.spin(3.0)
    for k in counts:
        counts[k] = 0
    t0, w0 = n.now(), time.time()
    n.spin(10.0)
    dt, wdt = n.now() - t0, time.time() - w0
    res['sim_seconds'], res['wall_seconds'], res['real_time_factor'] = round(dt, 2), round(wdt, 2), round(dt / wdt, 3)
    res['rates_hz_sim'] = {k: round(v / dt, 1) for k, v in sorted(counts.items())}
    res['silent_topics'] = [k for k, v in counts.items() if v == 0]
    res['sensors_publishing'] = sum(1 for r in ROBOTS for s in SENSORS if counts[f'/{r}/ultrasonic/{s}'] > 0)
    res['publishers'] = {}
    for r in ROBOTS:
        for topic in (f'/{r}/cmd_vel_stamped', f'/{r}/cmd_vel_nominal', f'/{r}/ackermann_controller/reference'):
            res['publishers'][topic] = sorted(f'{i.node_namespace}/{i.node_name}'.replace('//', '/')
                                              for i in n.get_publishers_info_by_topic(topic))
        res['publishers'][f'/{r}/cmd_vel_stamped (subscribers)'] = sorted(
            f'{i.node_namespace}/{i.node_name}'.replace('//', '/')
            for i in n.get_subscriptions_info_by_topic(f'/{r}/cmd_vel_stamped') if i.node_name != 'validation_probe')
    res['multiple_final_publishers'] = [r for r in ROBOTS if len(res['publishers'][f'/{r}/cmd_vel_stamped']) != 1]
    res['qos'] = {}
    for topic in ('/langrobot/leader_state', '/langrobot/follower_states', '/langrobot/leader_trajectory',
                  '/leader/safety_status', '/leader/ultrasonic/front', '/langrobot/mission_phase'):
        res['qos'][topic] = [f'{i.node_name}: {i.qos_profile.reliability.name}/{i.qos_profile.durability.name}'
                             for i in n.get_publishers_info_by_topic(topic)]
    # TF tree
    multi = {c: sorted(p) for c, p in tf.items() if len(p) > 1}

    def root(f, seen=()):
        return f if f not in tf or f in seen else root(next(iter(tf[f])), seen + (f,))
    res['tf_frames'] = len(tf)
    res['tf_frames_with_multiple_parents'] = multi
    res['tf_roots'] = sorted({root(f) for f in tf})
    res['tf_per_robot'] = {r: sorted(f for f in tf if f.startswith(r + '/')) for r in ROBOTS}
    res['tf_unprefixed_frames'] = sorted(f for f in tf if '/' not in f)
    res['tf_edges'] = {c: sorted(p) for c, p in sorted(tf.items())}
    res['safety'] = {r: n.status(r) for r in ROBOTS}
    res['spawn_ground_truth'] = {r: [round(v, 3) for v in n.gt[r]] for r in ROBOTS if r in n.gt}
    res['min_pair_m'] = round(n.min_pair, 3)
    res['collisions'] = n.collisions
    res['nodes'] = sorted(f'{ns}/{name}'.replace('//', '/') for name, ns in n.get_node_names_and_namespaces())
    return res


def _isolate(n):
    """Obstacle bench: stop the follower controllers so the probe owns every nominal command."""
    ok = ready_formation(n, 3.0)
    n.kill(signal.SIGKILL, 'follower_controller', '--ros-args')
    n.spin(2.0)
    return ok


def _stop_all(n):
    n.nominal = {r: (0.0, 0.0) for r in n.nominal}
    n.spin(1.0)
    n.nominal = {}


def _approach(n, r, boxes, v=0.35, w=0.0, drive_time=7.0, watch=None):
    """Drive r with (v, w); boxes = [(name, dist_ahead_of_bumper, lateral, sx, sy)] appear after 1.5 s."""
    n.nominal = {r: (v, w)}
    n.spin(1.5)
    v_before = n.speed(r)
    start = n.now()
    placed = []
    for name, dist, lat, sx, sy in boxes:
        x, y, yaw = n.ahead(r, dist + sx / 2, lat)
        n.spawn_box(name, x, y, sx, sy, yaw=yaw)
        placed.append(name)
    t_spawn = n.now()
    end = n.now() + drive_time
    while n.now() < end:
        n.spin(0.1)
        if watch:
            watch()
    t_react = n.first_status(r, start, (SafetyStatus.STATUS_SLOWING_DOWN, SafetyStatus.STATUS_EMERGENCY_STOP))
    t_stop = n.first_status(r, start, (SafetyStatus.STATUS_EMERGENCY_STOP,))
    s = n.safety[r][0]
    out = {'robot': r, 'id': IDS[r], 'speed_before_mps': round(v_before, 3), 'final_status': int(s.status),
           'final_speed_mps': round(n.speed(r), 3),
           'obstacle_spawn_done_sim_s': round(t_spawn - start, 2),
           'first_reaction_after_spawn_request_s': None if t_react is None else round(t_react - start, 2),
           'estop_after_spawn_request_s': None if t_stop is None else round(t_stop - start, 2),
           'min_clearance_m': {p: round(n.min_clear.get((r, p), math.inf), 3) for p in placed},
           'contact': any(c[1] == r and c[2] in placed for c in n.contacts),
           'ranges_m': [None if not math.isfinite(x) else round(x, 3) for x in s.ranges], 'detail': s.detail}
    if t_stop is not None:
        out['distance_after_estop_m'] = round(n.travelled(r, t_stop), 3)
    return out, placed


def sc_obstacles(n, args):
    res = {'ready': _isolate(n), 'per_robot_front': [], 'cases': {}}
    # 1-9: an obstacle appears 1.0 m ahead of each robot driving at 0.35 m/s
    for r in ROBOTS:
        out, placed = _approach(n, r, [(f'front_{r}', 1.0, 0.0, 0.2, 0.2)])
        for p in placed:
            n.remove(p)
        t_rm = n.now()
        n.spin(2.5)
        out['resumes_after_obstacle_removed'] = n.speed(r) > 0.1
        out['pass'] = (not out['contact']) and out['estop_after_spawn_request_s'] is not None
        _stop_all(n)
        res['per_robot_front'].append(out)
        print(out, flush=True)

    def case(name, r, boxes, **kw):
        out, placed = _approach(n, r, boxes, **kw)
        res['cases'][name] = out
        print(name, out, flush=True)
        _stop_all(n)
        for p in placed:
            n.remove(p)
        n.spin(1.5)
        return out
    case('side_left_clear_of_path', 'leader', [('sl', 0.5, 0.45, 0.2, 0.2)], drive_time=4.0)
    case('side_right_clear_of_path', 'follower_1', [('sr', 0.5, -0.45, 0.2, 0.2)], drive_time=4.0)
    case('left_inside_turning_path', 'follower_2', [('tl', 0.55, 0.30, 0.25, 0.25)], v=0.25, w=0.30, drive_time=6.0)
    case('right_inside_turning_path', 'follower_3', [('tr', 0.55, -0.30, 0.25, 0.25)], v=0.25, w=-0.30, drive_time=6.0)
    case('behind_while_reversing', 'follower_6', [('bk', -(LEN + 0.5), 0.0, 0.2, 0.2)], v=-0.2, drive_time=5.0)
    case('multiple_simultaneous', 'follower_4', [('m1', 0.9, 0.22, 0.2, 0.2), ('m2', 1.0, -0.02, 0.2, 0.2),
                                                  ('m3', 1.2, -0.30, 0.2, 0.2)])
    case('narrow_passage_0.55m', 'follower_5', [('na', 0.7, 0.375, 0.6, 0.2), ('nb', 0.7, -0.375, 0.6, 0.2)])
    case('narrow_passage_0.24m', 'leader', [('nc', 0.7, 0.22, 0.6, 0.2), ('nd', 0.7, -0.22, 0.6, 0.2)])
    case('thin_post_3cm', 'follower_1', [('th', 0.9, 0.0, 0.03, 0.03)])
    case('thin_post_3cm_offset_9cm', 'follower_2', [('th2', 0.9, 0.09, 0.03, 0.03)])
    case('low_obstacle_front_half_width', 'follower_3', [('lw', 0.9, 0.12, 0.1, 0.1)])
    # 13/14: moving obstacle / person crossing the path
    for label, offset, speed, size in (('moving_box_oncoming', 0.0, -0.3, 0.2), ('person_crossing', 0.9, 0.5, 0.3)):
        r = 'follower_4' if offset == 0.0 else 'follower_5'
        state = {}

        def watch(r=r, state=state, offset=offset, speed=speed):
            if 'p0' not in state:
                return
            t = n.now() - state['t0']
            px, py, yaw = state['p0']
            if offset == 0.0:   # oncoming along the robot axis
                d = max(speed * t, -1.2)
                n.move_box(state['name'], px + d * math.cos(yaw), py + d * math.sin(yaw))
            else:               # crossing from the right to the left
                d = min(-offset + speed * t, offset)
                n.move_box(state['name'], px - d * math.sin(yaw), py + d * math.cos(yaw))
        n.nominal = {r: (0.35, 0.0)}
        n.spin(1.5)
        name = label
        x, y, yaw = n.ahead(r, 1.8 if offset == 0.0 else 0.9)
        bx, by = (x, y) if offset == 0.0 else (x + offset * math.sin(yaw), y - offset * math.cos(yaw))
        n.spawn_box(name, bx, by, size, size, h=1.2 if offset else 0.4)
        state.update(p0=(x, y, yaw), t0=n.now(), name=name)
        start = n.now()
        end = start + 8.0
        while n.now() < end:
            n.spin(0.1)
            watch()
        t_stop = n.first_status(r, start, (SafetyStatus.STATUS_EMERGENCY_STOP,))
        res['cases'][label] = {'robot': r, 'estop_after_s': None if t_stop is None else round(t_stop - start, 2),
                               'min_clearance_m': round(n.min_clear.get((r, name), math.inf), 3),
                               'contact': any(c[2] == name for c in n.contacts), 'final_speed': round(n.speed(r), 3)}
        print(label, res['cases'][label], flush=True)
        _stop_all(n)
        n.remove(name)
        n.spin(1.5)
    # 16: trapped front and back
    case('trapped_front_and_rear', 'follower_6', [('tp1', 0.2, 0.0, 0.2, 0.4), ('tp2', -(LEN + 0.45), 0.0, 0.2, 0.4)],
         v=0.35, drive_time=4.0)
    res['robot_collisions'] = n.collisions
    return res


def sc_failures_local(n, args):
    """Local protection: all sensors lost, supervisor crash, nominal source crash, controller timeout."""
    res = {'ready': _isolate(n)}

    def run(r, label, inject, hold=4.0):
        n.nominal = {r: (0.35, 0.0)}
        n.spin(2.0)
        v0, t0 = n.speed(r), n.now()
        inject()
        t_inj = n.now()
        n.spin(hold)
        h = [s for s in n.gt_hist[r] if s[0] >= t0]
        t_still = None
        for i in range(len(h) - 1, 0, -1):
            if math.hypot(h[i][1] - h[i - 1][1], h[i][2] - h[i - 1][2]) / max(h[i][0] - h[i - 1][0], 1e-6) > 0.02:
                t_still = h[i][0]
                break
        v1 = n.speed(r)
        res[label] = {'robot': r, 'speed_before': round(v0, 3), 'speed_after': round(v1, 3), 'stopped': v1 < 0.02,
                      'time_to_standstill_s': None if v1 >= 0.02 or t_still is None else round(t_still - t_inj, 2),
                      'distance_after_injection_m': round(n.travelled(r, t_inj), 3), 'safety_status': n.status(r)}
        print(label, res[label], flush=True)
        n.nominal = {}
        n.spin(2.0)

    run('follower_1', 'nominal_source_silent', lambda: n.nominal.clear())
    run('follower_2', 'safety_supervisor_crash', lambda: n.kill(signal.SIGKILL, 'ultrasonic_safety', '__ns:=/follower_2'), 6.0)
    run('follower_3', 'safety_supervisor_hang', lambda: n.kill(signal.SIGSTOP, 'ultrasonic_safety', '__ns:=/follower_3'), 6.0)
    run('follower_4', 'all_ultrasonic_lost', lambda: n.kill(signal.SIGKILL, 'ultrasonic_sim_adapter', '--ros-args'))
    res['after_sensor_loss_all_status'] = {r: n.status(r) for r in ROBOTS}
    return res


def sc_screens(n, args):
    """GUI run: capture the Gazebo and RViz windows with the assembled column."""
    res = {'ready': ready_formation(n, 6.0)}
    d = os.path.dirname(os.path.abspath(__file__))
    p = subprocess.run(['python3', os.path.join(d, 'screenshot.py'), OUT, 'RViz', 'Gazebo'],
                       capture_output=True, text=True, env=dict(os.environ, QT_QPA_PLATFORM='xcb'))
    res['capture'] = p.stdout + p.stderr[-500:]
    print(res['capture'])
    return res


def sc_rtf(n, args):
    """Real-time factor and per-process CPU once the system has settled (no robot is commanded)."""
    import subprocess
    n.wait_for(lambda: n.now() > 40.0, 900, 'simulation running 40 s')
    n.spin(5.0)
    here = os.path.dirname(os.path.abspath(__file__))
    prof = subprocess.Popen(['python3', os.path.join(here, 'cpu_profile.py'), '60', os.path.join(OUT, 'cpu.json')],
                            stdout=subprocess.PIPE, text=True)
    t0, w0 = n.now(), time.time()
    while time.time() - w0 < 60.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    res = {'sim_s': round(n.now() - t0, 2), 'wall_s': round(time.time() - w0, 2)}
    res['real_time_factor'] = round(res['sim_s'] / res['wall_s'], 3)
    res['cpu_profile'] = prof.communicate()[0]
    print(res['real_time_factor'], res['cpu_profile'][:300], flush=True)
    return res


SCENARIOS = {'rtf': sc_rtf, 'screens': sc_screens, 'health': sc_health, 'obstacles': sc_obstacles, 'local_failures': sc_failures_local}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario')
    ap.add_argument('rest', nargs='*')
    args = ap.parse_args()
    rclpy.init()
    if args.scenario not in SCENARIOS:
        import probe_faults                       # formation / mission scenarios
        import probe_safety                       # reverse, E-stop, silent robot, leadership
        import probe_formation                    # formation integrity
        import probe_multiform                    # numeric formation commands
        import probe_demo                         # integrated demonstration
        import probe_universal                    # universal formations (docs/formations)
        import probe_assembly                     # experiment: assemble from a scattered start, then navigate
        SCENARIOS.update(probe_universal.SCENARIOS)
        SCENARIOS.update(probe_assembly.SCENARIOS)
        SCENARIOS.update(probe_faults.SCENARIOS)
        SCENARIOS.update(probe_safety.SCENARIOS)
        SCENARIOS.update(probe_formation.SCENARIOS)
        SCENARIOS.update(probe_multiform.SCENARIOS)
        SCENARIOS.update(probe_demo.SCENARIOS)
    t_wall = time.time()
    n = Probe()
    try:
        res = SCENARIOS[args.scenario](n, args)
    finally:
        pass
    res['_collisions'] = n.collisions
    res['_min_pair_centre_m'] = None if not math.isfinite(n.min_pair) else round(n.min_pair, 3)
    res['_min_pair'] = n.min_pair_who
    res['_safety_transitions'] = n.safety_log[-400:]
    res['_phases'] = n.phase_log[-200:]
    res['_fleet_events'] = n.events[-100:]
    res['_fleet_final'] = n.fleet
    res['_sim_time_s'], res['_wall_time_s'] = round(n.now(), 1), round(time.time() - t_wall, 1)
    with open(os.path.join(OUT, 'result.json'), 'w') as fh:
        json.dump(res, fh, indent=1, default=str)
    print('RESULT written', os.path.join(OUT, 'result.json'), flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    main()
