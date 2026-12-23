"""Which way the leader cuts the hall (strategy:=sector_division, owner 2026-12-23), pure Python (no ROS, no numpy).

Directions, seen in the formation frame (u ahead of the leader's start heading, v to its left):
  vertical    the cut lines run ACROSS the heading: bands one behind the other, each split into left and right.
              The only division until 2026-12-22; every Gazebo result up to n7_rel_r19 used it.
  horizontal  the cut lines run ALONG the heading: lanes side by side, each split into a rear and a front half.

A horizontal division is the vertical one in a frame turned by 90 degrees (turned_frame): u' = v, v' = -u. The regions keep
their fields (u_min, u_max, side, v_split) and all region code works on them unchanged; 'left' (v' >= split) is the rear half.

The leader decides once it has measured the hall (sector_division.DivisionPlan): it estimates for both directions how long the
slowest robot needs (estimate) and takes the faster one. The estimate uses only what the leader knows at that moment. In short:
areas that one drive can map beat blocks that need several passes, and short ways beat long ones."""
import math

import bands

VERTICAL, HORIZONTAL, AUTO = 'vertical', 'horizontal', 'auto'
DIRECTIONS = (AUTO, VERTICAL, HORIZONTAL)
PASS_WIDTH_M = 4.5            # [m] width a robot maps in one drive between obstacles
WAY_MPS = 0.4                 # [m/s] way made good at 0.45 m/s driving speed
TURN_S = 10.0                 # [s] turning round for the next pass (0.8 m turning radius)
# PASS_WIDTH_M and TURN_S were chosen on 23 offline halls (eval/direction_check.py, docs: direction choice), then tested on others
MIN_WIDTH_M = 2.5             # [m] no strip narrower than this: goals stay 0.5 m inside a region on both sides and a robot
#                               turns with 0.8 m radius, which leaves 1.5 m for goals and turns


def turned_frame(f: 'bands.Frame') -> 'bands.Frame':
    """The formation frame turned by +90 degrees about its origin: u' = v, v' = -u."""
    return bands.Frame(f.x0, f.y0, f.h + math.pi / 2)


def turned_box(b: dict) -> dict:
    """The hall box {u_rear, u_front, v_left, v_right} in the turned frame."""
    return {'u_rear': b['v_right'], 'u_front': b['v_left'], 'v_left': -b['u_rear'], 'v_right': -b['u_front']}


def region_box(r: dict, box: dict) -> tuple:
    """Region r clipped to the hall box (u0, u1, v0, v1), both in the same frame."""
    u0 = box['u_rear'] if r['u_min'] is None else max(r['u_min'], box['u_rear'])
    u1 = box['u_front'] if r['u_max'] is None else min(r['u_max'], box['u_front'])
    v0, v1 = {'left': (r['v_split'], box['v_left']), 'right': (box['v_right'], r['v_split']),
              'both': (box['v_right'], box['v_left'])}[r['side']]
    return u0, u1, v0, v1


def to_box(u: float, v: float, b: tuple) -> float:
    """Straight-line distance [m] from (u, v) to the box (u0, u1, v0, v1), 0 inside."""
    return math.hypot(max(b[0] - u, 0.0, u - b[1]), max(b[2] - v, 0.0, v - b[3]))


def assign(cost: list) -> list:
    """Robots to regions, one each: cost[robot][region] >= 0, at least as many regions as robots. Returns the region index of every
    robot with the smallest sum of squared costs (squares: one long way is worse than two short ones). Exact, dynamic
    programming over the set of used regions."""
    n, m = len(cost), len(cost[0]) if cost else 0
    if n > m:
        raise ValueError(f'{n} robots but only {m} regions')
    best = {0: (0.0, ())}
    for row in cost:
        nxt = {}
        for used, (c, picks) in best.items():
            for k in range(m):
                if not used >> k & 1:
                    key, val = used | 1 << k, (c + row[k] ** 2, picks + (k,))
                    if key not in nxt or val < nxt[key]:
                        nxt[key] = val
        best = nxt
    return list(min(best.values())[1]) if best else []


def region_time(at: tuple, b: tuple) -> float:
    """Seconds a robot at (u, v) needs for the region b = (u0, u1, v0, v1): the way to it, then passes along its longer side, each
    PASS_WIDTH_M wide, with a turn between two passes."""
    a, c = b[1] - b[0], b[3] - b[2]
    passes = max(1, math.ceil(min(a, c) / PASS_WIDTH_M - 1e-6))
    return (to_box(*at, b) + passes * max(a, c)) / WAY_MPS + (passes - 1) * TURN_S


def estimate(frame, regions: dict, box: dict, poses: dict) -> float:
    """Estimated time [s] of the slowest robot with its own region; regions and box in frame, poses {robot: (x, y, ...)}. Only the
    difference between two divisions of the same hall means something: obstacles, traffic and helping are left out."""
    out = [region_time(frame.uv(*poses[r['owner']][:2]), region_box(r, box)) for r in regions.values() if r['owner'] in poses]
    return round(max(out, default=0.0), 1)


def choose(est: dict) -> str:
    """The direction with the shorter estimate; a tie goes to the lanes, which the robots can enter without turning."""
    return HORIZONTAL if est[HORIZONTAL] <= est[VERTICAL] else VERTICAL
