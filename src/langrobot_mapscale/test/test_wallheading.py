"""Heading from the direction of the walls (langrobot_mapscale/wallheading.py). No ROS."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import deadreckon  # noqa: E402
import wallheading as wh  # noqa: E402

DEG = math.pi / 180


def view(yaw, x, y, hall=(20.0, 12.0), tilt=0.0, rng=None):
    """A 87 degree, 6 m camera in an empty hall whose walls are turned by tilt; robot frame, order of the rays."""
    a = np.linspace(-0.76, 0.76, 160)
    d = np.full(a.size, np.inf)
    g = yaw + a - tilt
    for wall, comp, pos in ((0.0, np.cos(g), x), (hall[0], np.cos(g), x), (0.0, np.sin(g), y), (hall[1], np.sin(g), y)):
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (wall - pos) / comp
        d = np.where((t > 0) & (t < d), t, d)
    ok = d < 6.0
    d = d + (rng.normal(0, 1, a.size) * (0.01 + 0.0025 * np.minimum(d, 6.0) ** 2) if rng is not None else 0.0)
    return np.column_stack([d * np.cos(a), d * np.sin(a)])[ok]


def tour(start_blind=0, tilt=0.0, mate=None, drift=0.02 * DEG):
    """Drives round the hall; the gyro drifts by drift per 0.2 m. Returns (heading error without, with walls at the end) in degrees, filter."""
    rng, w, est, raw, yaw, x, y = np.random.default_rng(1), wh.WallHeading(), 0.0, 0.0, 0.0, 4.0, 3.0
    for k in range(400):
        turn = 90 * DEG / 20 if k % 30 >= 10 else 0.0          # 2 m straight, a quarter circle of 2.5 m: stays inside the hall
        yaw += turn
        x, y = x + 0.2 * math.cos(yaw), y + 0.2 * math.sin(yaw)
        est, raw = est + turn + drift, raw + turn + drift
        w.moved(0.2, turn)
        assert 1 < x < 19 and 1 < y < 11
        if k >= start_blind:
            est += w.look(est, view(yaw, x, y, tilt=tilt, rng=rng))
        if mate is not None:
            w.tell(*mate)
    return math.degrees(raw - yaw), math.degrees(est - yaw), w


@pytest.mark.parametrize('tilt', [0.0, 20 * DEG, -44 * DEG])
def test_walls_bound_the_heading_error(tilt):
    raw, fixed, _ = tour(tilt=tilt)
    assert raw > 7 and abs(fixed) < 1.0, 'also when the walls are not parallel to the map'


def test_a_late_start_learns_its_own_error_and_a_teammate_repairs_it():
    _, alone, _ = tour(start_blind=100)
    _, helped, _ = tour(start_blind=100, mate=(0.0, 0.3 * DEG))
    assert abs(alone) > 1.5 and abs(helped) < 1.0


def measured(w, sd):
    """A robot that has measured the direction of the walls: w +- sd [deg]."""
    r = wh.WallHeading()
    r.own = (w * DEG, sd * DEG)
    r._agree()
    return r


def test_no_robot_uses_what_others_say_before_it_has_measured_itself():
    """n7_fast1 2026-12-24: robot1 saw a wall first, its heading 1 to 2 degrees off already; all took its value over: the whole map turned by 1.1 degrees."""
    w = wh.WallHeading()
    w.tell(1.1 * DEG, 0.9 * DEG, 'robot1')
    assert w.w is None and w.look(0.0, []) == 0.0
    for _ in range(wh.LEARN):
        assert w.look(0.0, view(0.0, 15.0, 6.0)) == 0.0
    assert abs(w.own[0]) < 0.1 * DEG, 'its own measurement, not the one it has heard'
    assert 0.1 * DEG < w.w < 0.6 * DEG, 'and works with the mean of both'


def test_a_robot_that_sees_no_wall_for_long_uses_the_team():
    w = wh.WallHeading()
    w.tell(0.0, 0.5 * DEG, 'robot1')
    w.moved(40.0, 3.0)
    assert w.look(3 * DEG, view(0.0, 15.0, 6.0)) < -2 * DEG and w.own is None


def test_nonsense_from_a_teammate_changes_nothing():
    w = measured(1.0, 0.5)
    for bad in ((float('nan'), 0.01), (0.0, 0.0), (0.0, float('inf')), (0.0, -1.0)):
        w.tell(*bad, 'robot2')
    assert w.w == pytest.approx(1.0 * DEG) and not w.team


def test_a_few_oblique_walls_change_nothing():
    _, _, w = tour()
    before = w.w
    for _ in range(wh.RELEARN // 2):
        assert w.look(0.0, view(0.0, 15.0, 6.0, tilt=30 * DEG)) == 0.0
    assert w.w == before and w.relearned == 0


def test_standing_in_front_of_a_wall_that_is_not_quite_straight():
    """Gazebo run n1_rgbd_w5 2026-12-23: the same surface, 2.7 degrees off, in 40 pictures from one place is one measurement, not 40."""
    w = measured(0.0, 0.3)
    w.moved(5.0, 1.0)
    first = w.look(0.0, view(2.5 * DEG, 15.0, 6.0))
    assert first != 0.0
    assert all(w.look(first, view(2.5 * DEG, 15.0, 6.0)) == 0.0 for _ in range(40))


def test_one_oblique_crate_seen_for_long_is_one_wall():
    """Gazebo run n1_rgbd_w4 2026-12-23: 5 s of standing in front of an oblique crate replaced a well known direction (0.3 by 30 degrees)."""
    w = measured(0.0, 0.5)
    for _ in range(20 * wh.RELEARN):
        w.look(0.0, view(30 * DEG, 15.0, 6.0))
    assert w.w == 0.0 and w.relearned == 0 and w.refused >= 20 * wh.RELEARN


def test_a_wrongly_learned_direction_does_not_lock_the_robot_out():
    """Offline replay 2026-12-23: a direction learned from noise made one robot refuse 2705 good walls."""
    w = measured(30.0, 0.5)
    for _ in range(2 * wh.RELEARN):
        w.moved(wh.RELEARN_STEP_M, 0.0)
        w.look(0.0, view(0.0, 15.0, 6.0))
    assert w.relearned == 1 and abs(w.w) < 1 * DEG and w.used > 0


def test_a_wall_five_metres_away_counts_in_spite_of_the_noise_there():
    got = [wh.walls(view(0.0, 14.8, 6.0, rng=np.random.default_rng(n))) for n in range(20)]
    assert sum(len(g) >= 1 for g in got) >= 15
    assert max(abs(wh.quarter(a)) for g in got for a, _, _, _ in g) < 5 * DEG


def test_corner_and_small_things():
    corner = wh.walls(view(45 * DEG, 17.0, 9.0))
    assert len(corner) == 2 and abs(abs(corner[0][0] - corner[1][0]) - 90 * DEG) < 0.5 * DEG
    pillar = np.column_stack([np.full(20, 2.0), np.linspace(-0.2, 0.2, 20)])
    assert wh.walls(pillar) == [] and wh.walls(np.zeros((0, 2))) == [] and wh.walls(np.ones((50, 2))) == []


def test_the_correction_turns_the_odometry_from_now_on():
    o = deadreckon.WheelGyro(rear_axle=0.0)
    for k in range(3):
        o.on_gyro(0.1 * k, 0.0)
    o.on_wheels(0.0, 0.0, 0.0, 0.4)
    o.on_wheels(0.1, 0.4, 0.0, 0.4)
    o.turn(90 * DEG)
    x, y, yaw = o.on_wheels(0.2, 0.8, 0.0, 0.4)
    assert (x, y, yaw) == pytest.approx((0.4, 0.4, 90 * DEG), abs=1e-6)


def test_the_team_agrees_on_one_direction():
    """n7_pictures_front5 2026-12-23: all robots equally sure, each with its own direction from -0.8 to 1.1 deg, for 700 s: double walls in the merged map."""
    own = [0.07, 0.61, 0.54, 1.13, 0.28, -0.81, 0.62]
    team = [measured(w, 0.7) for w in own]
    for _ in range(3):                                               # hearing the same again changes nothing
        for i, r in enumerate(team):
            for k, other in enumerate(team):
                if k != i:
                    r.tell(*other.own, f'robot{k + 1}')
    got = [math.degrees(r.w) for r in team]
    assert max(got) - min(got) < 1e-6 and got[0] == pytest.approx(sum(own) / 7, abs=1e-6)
    assert all(r.sd == pytest.approx(0.7 * DEG) for r in team), 'nobody tells the others what it has from them'


def test_who_knows_less_counts_less_and_one_far_off_is_left_out():
    a = measured(0.0, 0.5)
    a.tell(2.0 * DEG, 1.5 * DEG, 'robot2')                           # a ninth of the weight
    assert a.w == pytest.approx(0.2 * DEG, abs=1e-6)
    a.tell(0.0, 0.5 * DEG, 'robot3')
    before = a.w
    a.tell(12 * DEG, 0.5 * DEG, 'robot4')                            # has learned an oblique lorry
    assert a.w == pytest.approx(before)


def test_quarter_turns_between_the_robots_do_not_matter():
    a = measured(44.0, 0.5)
    a.tell(-44.0 * DEG, 0.5 * DEG, 'robot2')                         # 46 degrees
    assert abs(wh.quarter(a.w - 45 * DEG)) < 1e-6


def test_a_long_wall_says_more_than_the_end_of_a_rack():
    """Measured with the true headings of five runs, 2026-12-24: 1 m of rack end 5 m away is 1 to 2 degrees off, a wall of 4 m 0.2 degrees."""
    y = np.linspace(-0.5, 0.5, 40)
    short, long = (wh.walls(np.column_stack([np.full(40, 5.0), k * y]))[0][2] for k in (1.0, 4.0))
    assert short > 1.0 * DEG and long < 0.5 * DEG
