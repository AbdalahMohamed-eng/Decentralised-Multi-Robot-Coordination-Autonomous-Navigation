"""Paths with a reverse part (legs.py, arrival.py), driven with the steering law of Nav2's Regulated Pure Pursuit with allow_reversing."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import legs  # noqa: E402
from arrival import Arrival, run_out  # noqa: E402

LOOK, R_MIN, DT = 0.6, 0.601, 0.05
STEP = 0.05


def path(*parts, start=(0.0, 0.0, 0.0), r=0.7):
    """[(x, y, yaw)] of parts (metres, side): negative metres = backward; side 1 left, -1 right, 0 straight."""
    out = [start]
    for metres, side in parts:
        for _ in range(int(round(abs(metres) / STEP))):
            x, y, h = out[-1]
            d = math.copysign(STEP, metres)
            out.append((x + d * math.cos(h + d * side / r / 2), y + d * math.sin(h + d * side / r / 2), h + d * side / r))
    return out


def test_forward_path_is_one_leg():
    p = path((2.0, 0), (1.0, 1))
    assert legs.split(p) == [(1, p)]


def test_back_out_and_go():
    p = path((-0.8, 1), (1.5, -1))
    out = legs.split(p)
    assert [w for w, _ in out] == [-1, 1] and out[0][1][-1] == out[1][1][0] and out[1][1][-1] == p[-1]
    assert legs.length(out[0][1]) == pytest.approx(0.8, abs=0.01)


def test_tiny_legs_are_no_legs_and_the_end_stays_the_goal():
    p = path((1.0, 0), (-0.1, 0), (1.0, 1))
    out = legs.split(p)
    assert [w for w, _ in out] == [1] and out[0][1][-1] == p[-1]
    p = path((1.0, 0), (-0.1, 0))
    assert [w for w, _ in legs.split(p)] == [1] and legs.split(p)[0][1][-1] == p[-1]
    p = path((0.05, 0), (-1.0, 0))
    assert [w for w, _ in legs.split(p)] == [-1]


def test_repeated_points_and_short_paths():
    p = path((1.0, 0))
    assert len(legs.split([p[0], *p, p[-1]])) == 1
    assert legs.split([]) == [] and legs.split(p[:1]) == [(1, p[:1])] and legs.split([p[0], p[0]])[0][0] == 1


def drive(route, pose, usable=lambda x, y: True, limit=80.0):
    """Every leg like scripts/explorer.py: finish line, then the next one. (how each ended, pose, farthest from the path)."""
    ends, off, (x, y, h) = [], 0.0, pose
    parts = legs.split(route)
    for k, (way, leg) in enumerate(parts):
        last = k == len(parts) - 1
        beyond = run_out(leg[-1], usable, way=way) if last else []
        pts, arrival, at, t = [p[:2] for p in leg] + beyond, Arrival(leg[-1], [p[:2] for p in leg], bool(beyond) or not last, way), 0, 0.0
        while t < limit:
            at = min(range(at, min(at + 40, len(pts))), key=lambda i: math.dist(pts[i], (x, y)))
            off = max(off, math.dist(pts[at], (x, y)))
            tx, ty = next((p for p in pts[at:] if math.dist(p, (x, y)) >= LOOK), pts[-1])
            lx, ly = (tx - x) * math.cos(h) + (ty - y) * math.sin(h), -(tx - x) * math.sin(h) + (ty - y) * math.cos(h)
            sign = 1.0 if lx >= 0 else -1.0
            v = sign * (0.45 if sign > 0 else 0.25) * min(1.0, max(0.2, math.dist((x, y), pts[-1]) / 0.6))
            c = max(-1 / R_MIN, min(1 / R_MIN, 2 * ly / max(1e-6, lx * lx + ly * ly)))
            x, y, h, t = x + v * DT * math.cos(h), y + v * DT * math.sin(h), h + v * DT * c, t + DT
            how = arrival.step((x, y, h)) if round(t / DT) % 4 == 0 else ''
            if how:
                break
        ends.append(how or 'never')
        if how not in ('line', 'passed'):
            break
    return ends, (x, y, h), off


@pytest.mark.parametrize('parts', [
    [(-0.8, 1), (2.0, -1)],                              # nose at a rack: back out in a curve, then away
    [(-0.6, 0), (2.5, 1), (1.0, 0)],
    [(0.9, 1), (-0.9, -1), (0.9, 1), (1.0, 0)],          # three-point turn
    [(1.5, 0), (-1.2, 1)],                               # arrives backward
    [(-3.0, 0)]])
def test_every_leg_is_driven_and_the_robot_looks_where_it_should(parts):
    route = path(*parts)
    ends, pose, off = drive(route, route[0])
    goal = route[-1]
    assert set(ends) <= {'line', 'passed'} and len(ends) == len(legs.split(route))
    assert math.dist(pose[:2], goal[:2]) < 0.4 and abs(math.degrees(math.remainder(pose[2] - goal[2], 2 * math.pi))) < 25
    assert off < 0.30


def test_finish_line_when_arriving_backward():
    goal, back = (0.0, 0.0, 0.0), [(1.0 - 0.05 * k, 0.0) for k in range(21)]
    a = Arrival(goal, back, True, way=-1)
    assert [a.step((x, 0.0, 0.0)) for x in (1.0, 0.6, 0.3, 0.05)] == ['', '', '', 'line']
    assert run_out(goal, lambda x, y: True, way=-1)[-1][0] == pytest.approx(-0.6)


def room_below(y, res=0.05):
    """Clearance map of 20 x 20 m with origin (10, 10): everything above y is a rack."""
    rows = np.arange(400) * res + res / 2 + 10
    return np.repeat(np.maximum(y - rows, 0)[:, None], 400, 1), res, (10.0, 10.0)


def test_backward_ends_before_the_rack():
    """n7_pictures_real1 2026-12-24, robot1: the positions it believed in while it backed out of an aisle; it came 0.06 m close to a rack."""
    seen = [(20.11, 15.67, -16), (19.88, 15.72, -34), (19.69, 15.84, -55), (19.60, 15.95, -67), (19.54, 16.05, -76), (19.51, 16.14, -84), (19.49, 16.23, -93),
            (19.48, 16.28, -97), (19.48, 16.33, -102), (19.48, 16.38, -106)]
    b = legs.Behind(*room_below(16.62))
    stopped = next(p for p in seen if b.step((p[0], p[1], math.radians(p[2]))))
    gap = 16.62 - stopped[1] - legs.REAR_M * abs(math.sin(math.radians(stopped[2])))
    assert 0.12 < gap < 0.25


def test_a_robot_that_starts_close_may_leave():
    b = legs.Behind(*room_below(15.0))
    assert not any(b.step((15.0, 14.75 - 0.05 * k, math.radians(-90))) for k in range(10))        # its nose looks away from the rack, it drives on
    b = legs.Behind(*room_below(15.0))
    assert [b.step((15.0, 14.75, math.radians(-90))) for _ in range(2)] == [False, True]           # it stays as close: stop


def test_free_floor_behind_does_not_stop_it():
    b = legs.Behind(*room_below(19.0))
    assert not any(b.step((15.0, 12.0 + 0.05 * k, math.radians(-90))) for k in range(100))


def test_the_edge_of_the_map_is_not_free():
    b = legs.Behind(*room_below(50.0))
    assert [b.step((10.2 - 0.05 * k, 15.0, 0.0)) for k in range(3)] == [False, True, True]


def test_a_post_beside_the_rear_corner_ends_the_drive():
    """n7_ware_v2 2026-12-25, robot1, t 269 to 271: a corner came within 0.04 m of a post of 6 cm, on the map for 30 s and seen by no ultrasonic sensor."""
    seen = [(17.477, 0.646, -106.1), (17.53, 0.74, -112.0), (17.58, 0.86, -122.0), (17.64, 0.99, -133.0), (17.685, 1.067, -137.8)]
    rows, cols = np.mgrid[:120, :120]
    x, y = 15.0 + (cols + 0.5) * 0.05, -1.0 + (rows + 0.5) * 0.05
    wall = np.maximum(np.hypot(x - 17.45, y - 1.08) - 0.03, 0.0)
    old, new = legs.Behind(wall, 0.05, (15.0, -1.0)), legs.Behind(wall, 0.05, (15.0, -1.0), wall)
    poses = [(a, b, math.radians(c)) for a, b, c in seen]
    assert not any(old.step(p) for p in poses)
    k = next(k for k, p in enumerate(poses) if new.step(p))
    x, y, yaw = poses[k]
    u, v = (17.45 - x) * math.cos(yaw) + (1.08 - y) * math.sin(yaw), -(17.45 - x) * math.sin(yaw) + (1.08 - y) * math.cos(yaw)
    assert math.hypot(max(abs(u) - legs.REAR_M, 0.0), max(abs(v) - legs.HALF_WIDTH_M, 0.0)) - 0.03 > 0.12
