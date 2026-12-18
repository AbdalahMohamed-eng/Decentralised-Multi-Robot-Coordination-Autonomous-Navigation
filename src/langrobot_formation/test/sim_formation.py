#!/usr/bin/env python3
"""Offline (ROS-free, Gazebo-free) kinematic simulation of the 7-robot column.

This exercises ONLY the control law in ``formation_core``. It is NOT a Gazebo result:
no wheel slip, no controller latency from ros2_control, no odometry drift, no LiDAR.

Usage:  python3 sim_formation.py [--json out.json]
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from langrobot_formation.formation_core import (  # noqa: E402
    FollowerController, FormationParams, Trail, TrailBuilder, clip, wrap)

DT = 0.02
CTRL_DT = 0.05          # 20 Hz control / publish rate


class Bicycle:
    """Rear-axle-referenced kinematic bicycle with speed and steering slew limits."""

    def __init__(self, x, y, yaw, p):
        self.x, self.y, self.yaw, self.v, self.delta = x, y, yaw, 0.0, 0.0
        self.p = p

    def step(self, v_cmd, delta_cmd, dt):
        p = self.p
        self.v += clip(v_cmd - self.v, -p.a_brake * dt, p.a_max * dt)   # plant lag-free slew
        self.delta += clip(delta_cmd - self.delta, -p.steering_rate_max * dt,
                           p.steering_rate_max * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = wrap(self.yaw + self.v * math.tan(self.delta) / p.wheelbase * dt)


class Leader:
    """Leader tracks a waypoint path with pure pursuit (stands in for Nav2/MPPI)."""

    def __init__(self, route, speed, p):
        self.route = Trail([(q[0], q[1]) for q in route])  # s = remaining distance to the goal
        self.speed = speed
        self.p = p
        self.bike = Bicycle(route[0][0], route[0][1], route[0][2] if len(route[0]) > 2 else 0.0, p)
        self.sprog = None

    def step(self, dt, hold):
        b, p = self.bike, self.p
        s_self, _ = self.route.project(b.x, b.y)
        remaining = s_self
        # follow route forward: target is s_self - Ld (towards the end of the route)
        tx, ty = self.route.point_at(max(s_self - 0.5, 0.0))
        alpha = wrap(math.atan2(ty - b.y, tx - b.x) - b.yaw)
        delta = clip(math.atan2(2 * p.wheelbase * math.sin(alpha), 0.5),
                     -p.max_steering, p.max_steering)
        v = 0.0 if (hold or remaining < 0.1) else min(self.speed, 0.3 + remaining)
        b.step(v, delta, dt)


def route_straight():
    return [(0.0, 0.0, 0.0)] + [(x * 0.1, 0.0, 0.0) for x in range(1, 101)]


def route_curved(radius=1.2):
    """5 m straight, then an S-bend of radius ~1.2 m (tighter than most real turns,
    min turning radius of the robot is ~0.6 m), then straight."""
    pts = [(0.0, 0.0)]
    x, y, yaw = 0.0, 0.0, 0.0
    ds = 0.05

    def seg(length, curv):
        nonlocal x, y, yaw
        for _ in range(int(length / ds)):
            yaw += curv * ds
            x += math.cos(yaw) * ds
            y += math.sin(yaw) * ds
            pts.append((x, y))
    seg(5.0, 0.0)
    seg(math.pi / 2 * radius, 1 / radius)      # left 90 deg
    seg(math.pi / 2 * radius, -1 / radius)     # right 90 deg
    seg(4.0, 0.0)
    return [(p0[0], p0[1], 0.0) for p0 in pts]


def run(route, label, n_followers=6, speed=0.3, comm_loss=None, t_end=60.0, p=None):
    p = p or FormationParams()
    leader = Leader(route, speed, p)
    lb = leader.bike
    tb = TrailBuilder(ds=0.05, tail_length=n_followers * p.spacing + 2.0)
    tb.reset(lb.x, lb.y, lb.yaw)
    fol = []
    for i in range(1, n_followers + 1):
        fol.append((FollowerController(p, i),
                    Bicycle(lb.x - i * p.spacing * math.cos(lb.yaw),
                            lb.y - i * p.spacing * math.sin(lb.yaw), lb.yaw, p)))
    last_rx = 0.0
    snapshot = (Trail(tb.pts), 0.0)
    t = 0.0
    next_ctrl = 0.0
    max_e = 0.0
    max_cross = 0.0
    min_gap_seen = float('inf')
    stale_stop_t = None
    log = []
    while t < t_end:
        leader.step(DT, hold=False)
        tb.update(lb.x, lb.y, lb.v)
        comm_up = not (comm_loss is not None and t >= comm_loss)
        if comm_up and t >= next_ctrl:       # leader publishes at 20 Hz
            snapshot = (Trail(list(tb.pts)), lb.v)
            last_rx = t
        if t >= next_ctrl:
            next_ctrl += CTRL_DT
            stale = (t - last_rx) > p.comm_timeout
            trail, vl = snapshot
            for idx, (c, b) in enumerate(fol):
                ahead = (lb.x, lb.y) if idx == 0 else (fol[idx - 1][1].x, fol[idx - 1][1].y)
                d = c.step(CTRL_DT, b.x, b.y, b.yaw, trail, vl, ahead, stale)
                c.cmd = (d['v'], d['delta'])
                if comm_loss is not None and t >= comm_loss and d['v'] < 1e-3 and stale_stop_t is None \
                        and all(cc.v < 1e-3 for cc, _ in fol):
                    stale_stop_t = t
        for c, b in fol:
            b.step(*getattr(c, 'cmd', (0.0, 0.0)), DT)
        # metrics, against the *true* leader trail
        truth = Trail(list(tb.pts))
        seq = [(lb.x, lb.y)] + [(b.x, b.y) for _, b in fol]
        for i, (_c, b) in enumerate(fol, start=1):
            if t > 5.0 and comm_up:
                s, cross = truth.project(b.x, b.y)
                max_e = max(max_e, abs(s - i * p.spacing))
                max_cross = max(max_cross, cross)
        for i in range(len(seq) - 1):
            min_gap_seen = min(min_gap_seen, math.dist(seq[i], seq[i + 1]))
        if int(t / DT) % 50 == 0:
            log.append((round(t, 2), round(lb.x, 2), round(lb.y, 2), round(lb.v, 2)))
        t += DT
    # settled spacing error at the end
    truth = Trail(list(tb.pts))
    final_err = [round(truth.project(b.x, b.y)[0] - i * p.spacing, 3)
                 for i, (c, b) in enumerate(fol, start=1)]
    gaps = [round(math.dist((lb.x, lb.y) if i == 0 else (fol[i - 1][1].x, fol[i - 1][1].y),
                            (b.x, b.y)), 3) for i, (c, b) in enumerate(fol)]
    res = dict(scenario=label, duration_s=t_end, leader_final=(round(lb.x, 2), round(lb.y, 2)),
               max_abs_spacing_error_m=round(max_e, 3), max_cross_track_m=round(max_cross, 3),
               min_consecutive_distance_m=round(min_gap_seen, 3),
               collision_threshold_m=0.34, collision=min_gap_seen < 0.34,
               final_spacing_error_m=final_err, final_consecutive_distance_m=gaps,
               followers_speed_final=[round(c.v, 3) for c, _ in fol])
    if comm_loss is not None:
        res['comm_loss_at_s'] = comm_loss
        res['all_followers_stopped_at_s'] = None if stale_stop_t is None else round(stale_stop_t, 2)
        res['stop_latency_s'] = None if stale_stop_t is None else round(stale_stop_t - comm_loss, 2)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--json')
    a = ap.parse_args()
    out = [
        run(route_straight(), 'straight_10m', t_end=45.0),
        run(route_curved(), 'S_bend_r1.2m', t_end=70.0),
        # leader keeps driving after comms loss, followers must stop
        run(route_curved(0.8), 'S_bend_r0.8m_v0.4', speed=0.4, t_end=60.0),
        run(route_straight(), 'comm_loss_on_straight', comm_loss=15.0, t_end=45.0),
    ]
    for r in out:
        print(json.dumps(r, indent=2))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(out, f, indent=2)


if __name__ == '__main__':
    main()
