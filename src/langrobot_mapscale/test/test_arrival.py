"""Finish line behind a goal (arrival.py), driven with the steering law of Nav2's Regulated Pure Pursuit."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
from arrival import RUN_OUT_M, TOO_FAR_M, Arrival, run_out  # noqa: E402

LOOK, R_MIN, V, DT, HALF_VIEW_DEG = 0.6, 0.601, 0.45, 0.05, 43.5


def arc_path(deg, r=0.7, straight=2.0):
    """2 m straight, then a left curve of deg with the planner's radius; (points, goal)."""
    pts = [(k * 0.05, 0.0) for k in range(int(straight / 0.05) + 1)]
    n = int(math.radians(deg) * r / 0.05)
    pts += [(straight + r * math.sin(a), r * (1 - math.cos(a))) for a in (math.radians(deg) * k / n for k in range(1, n + 1))]
    return pts, (*pts[-1], math.radians(deg))


def drive(path, goal, extra, pose=(0.0, 0.0, 0.0), arrival=None, limit=60.0):
    """(how it ended, pose, seconds): pure pursuit of path + extra, one pose of five seen by the arrival check."""
    pts, (x, y, h), at, t = list(path) + list(extra), pose, 0, 0.0
    while t < limit:
        near = min(range(at, min(at + 40, len(pts))), key=lambda i: math.dist(pts[i], (x, y)))
        at = near
        tx, ty = next((p for p in pts[at:] if math.dist(p, (x, y)) >= LOOK), pts[-1])
        lx, ly = (tx - x) * math.cos(h) + (ty - y) * math.sin(h), -(tx - x) * math.sin(h) + (ty - y) * math.cos(h)
        k = max(-1 / R_MIN, min(1 / R_MIN, 2 * ly / max(1e-6, lx * lx + ly * ly)))
        x, y, h, t = x + V * DT * math.cos(h), y + V * DT * math.sin(h), h + V * DT * k, t + DT
        if arrival is None:
            if math.dist((x, y), pts[-1]) < 0.25:
                return 'point', (x, y, h), t
        elif round(t / DT) % 4 == 0:
            how = arrival.step((x, y, h))
            if how:
                return how, (x, y, h), t
    return 'never', (x, y, h), t


@pytest.mark.parametrize('deg', [45, 90, 135, 180, 270])
def test_the_camera_looks_where_it_was_sent_to_look(deg):
    path, goal = arc_path(deg)
    beyond = run_out(goal, lambda x, y: True)
    how, pose, _ = drive(path, goal, [q[:2] for q in beyond], arrival=Arrival(goal, path, True))
    off = abs(math.degrees(math.remainder(pose[2] - goal[2], 2 * math.pi)))
    assert how == 'line' and off < 25 < HALF_VIEW_DEG and math.dist(pose[:2], goal[:2]) < 0.4


@pytest.mark.parametrize('start', [(1.6, 0.5, 30), (2.0, 0.6, 0), (1.8, 0.4, 0), (1.4, 0.5, -150)])
def test_a_missed_goal_is_not_circled(start):
    """n1_rgbd_w1, goal 8: nearest 0.21 to 0.28 m beside the goal, then 153 s of circles."""
    goal, path = (2.0, 0.0, 0.0), [(k * 0.05, 0.0) for k in range(41)]
    pose = (start[0], start[1], math.radians(start[2]))
    assert drive(path[33:], goal, [], pose=pose)[0] == 'never'
    how, _, t = drive(path[33:], goal, [], pose=pose, arrival=Arrival(goal, path[33:], False))
    assert how in ('passed', 'circling') and t < 12


def test_a_goal_that_is_never_near_is_given_up():
    a = Arrival((5.0, 5.0, 0.0), [(0.0, 0.0), (1.0, 0.0)], False)
    s, how = 0.0, ''
    while not how:
        s += 0.05
        how = a.step((math.sin(s), 1 - math.cos(s), s))
        assert s < 1.0 + TOO_FAR_M + 0.2
    assert how == 'circling' and s > 1.0 + TOO_FAR_M - 0.2


def test_a_path_that_crosses_its_own_goal_first_does_not_end_early():
    n = 90
    loop = [(0.7 * math.sin(a), 0.7 * (1 - math.cos(a))) for a in (2 * math.pi * k / n for k in range(n + 1))]
    path = [(-1.0, 0.0), *loop]                                      # through the goal, around, and again to the goal
    a, seen = Arrival((0.0, 0.0, 0.0), path, True), []
    for k in range(21):
        seen.append(a.step((-1.0 + k * 0.05, 0.0, 0.0)))
    assert not any(seen)
    hows = [a.step((x, y, 2 * math.pi * k / n)) for k, (x, y) in enumerate(loop)]
    assert hows[-1] == 'line' and not any(hows[:n - 10])


def test_run_out_stops_at_walls_and_teammates():
    goal = (0.0, 0.0, 0.0)
    assert len(run_out(goal, lambda x, y: True)) == round(RUN_OUT_M / 0.05)
    assert run_out(goal, lambda x, y: x < 0.42)[-1][0] == pytest.approx(0.4)
    assert run_out(goal, lambda x, y: x < 0.2) == []
    assert run_out(goal, lambda x, y: True, [(1.0, 0.0)]) == []
    assert len(run_out(goal, lambda x, y: True, [(0.0, 3.0)])) == 12
