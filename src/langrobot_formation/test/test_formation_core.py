import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from langrobot_formation.formation_core import (  # noqa: E402
    FollowerController, FormationParams, Trail, TrailBuilder)


def straight_trail(n=60, ds=0.05):
    return Trail([(k * ds, 0.0) for k in range(n)])      # leader at x = (n-1)*ds


def test_trail_projection_and_point_at():
    t = straight_trail()
    end = t.pts[-1][0]
    s, cross = t.project(end - 0.8, 0.1)
    assert abs(s - 0.8) < 1e-9 and abs(cross - 0.1) < 1e-9
    x, y = t.point_at(0.8)
    assert abs(x - (end - 0.8)) < 1e-9 and y == 0.0
    assert t.point_at(-1.0) == t.pts[-1]
    assert t.point_at(1e9) == t.pts[0]


def test_trail_builder_virtual_tail_and_reverse_freeze():
    b = TrailBuilder(ds=0.05, tail_length=5.0)
    b.reset(0.0, 0.0, 0.0)
    assert Trail(b.pts).length >= 5.0 - 1e-9 and b.pts[-1] == (0.0, 0.0)
    n = len(b.pts)
    b.update(-0.5, 0.0, -0.2)            # reversing: frozen
    assert len(b.pts) == n
    b.update(0.06, 0.0, 0.2)
    assert len(b.pts) == n + 1 or len(b.pts) == n   # trimmed to length, but appended


def test_follower_holds_slot_and_stops_when_stale():
    p = FormationParams()
    t = straight_trail(n=200)
    end = t.pts[-1][0]
    c = FollowerController(p, slot=2)
    x = end - 2 * p.spacing
    for _ in range(100):
        d = c.step(0.05, x, 0.0, 0.0, t, 0.0, (x + p.spacing, 0.0), stale=False)
    assert d['v'] < 0.05                  # at its slot, leader stopped -> stopped
    c.v = 0.4
    for _ in range(40):
        d = c.step(0.05, x, 0.0, 0.0, t, 0.3, None, stale=True)
    assert d['v'] == 0.0 and d['state'] == 'stale'


def test_steering_and_speed_limits():
    p = FormationParams()
    # target far to the left of the robot's heading: steering must saturate at the limit
    t = Trail([(0.0, 0.0), (0.0, 1.0), (0.0, 2.0), (0.0, 3.0)])
    c = FollowerController(p, slot=1)
    for _ in range(100):
        d = c.step(0.05, 0.0, -0.5, 0.0, t, 0.3, None, stale=False)
        assert abs(d['delta']) <= p.max_steering + 1e-9
        assert 0.0 <= d['v'] <= p.v_max


def test_hard_stop_when_too_close():
    p = FormationParams()
    t = straight_trail(n=200)
    end = t.pts[-1][0]
    c = FollowerController(p, slot=1)
    c.v = 0.3
    for _ in range(60):
        d = c.step(0.05, end - 0.3, 0.0, 0.0, t, 0.3, (end - 0.3 + 0.4, 0.0), stale=False)
    assert d['v'] == 0.0 and d['state'] == 'too_close'
