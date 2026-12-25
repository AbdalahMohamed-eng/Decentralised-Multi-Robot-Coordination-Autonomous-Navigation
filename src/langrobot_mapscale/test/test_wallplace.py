"""Place from walls seen before (langrobot_mapscale/wallplace.py) and the program that uses it (scripts/wheel_gyro_odometry.py). No ROS, no Gazebo."""
import importlib.util
import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), os.path.join(HERE, '..', 'eval'), HERE]
import wallheading as wh  # noqa: E402
import wallplace as wp  # noqa: E402
from test_wallheading import view  # noqa: E402

DRIFT = np.array([0.0026, 0.0016])       # [m per m] what the wheels add: 0.3 m after 100 m, as in n7_pictures_real1, real2 and ware1 (2026-12-24). Wheels that
#                                          only count too much would be no test: on closed rounds that error goes back to zero by itself


def tour(filters, starts=((4.0, 3.0, 0.0),), steps=500, share=True, w=0.0, tilt=0.0):
    """Robots drive circles and straights in a hall of 20 x 12 m; heading right, the place drifts by DRIFT. Returns the largest error of the last 100 steps,
    without and with the correction. tilt: the hall is turned."""
    rng, bots = np.random.default_rng(1), []
    for f, (x, y, yaw) in zip(filters, starts, strict=True):
        bots.append(dict(f=f, true=[x, y, yaw], raw=np.array([x, y]), est=np.array([x, y])))
    worst = np.zeros(2)
    for k in range(steps):
        turn = math.pi / 40 if k % 30 >= 10 else 0.0
        for i, b in enumerate(bots):
            b['true'][2] += turn
            yaw = b['true'][2]
            step = 0.2 * np.array([math.cos(yaw), math.sin(yaw)])
            b['true'][:2] = np.array(b['true'][:2]) + step
            b['raw'], b['est'] = b['raw'] + step + 0.2 * DRIFT, b['est'] + step + 0.2 * DRIFT
            b['f'].moved(0.2)
            c, s = math.cos(tilt), math.sin(tilt)
            hx, hy = c * b['true'][0] + s * b['true'][1], -s * b['true'][0] + c * b['true'][1]
            pieces = [q[3] for q in wh.walls(view(yaw, hx, hy, tilt=tilt, rng=rng))]
            b['est'] = b['est'] + b['f'].look(b['est'], yaw, w + tilt, pieces)
            if share and k % 10 == 0:
                for j, o in enumerate(bots):
                    if j != i:
                        o['f'].from_rows(f'robot{i}', b['f'].to_rows())
            if k >= steps - 100:
                worst = np.maximum(worst, [np.hypot(*(b['raw'] - b['true'][:2])), np.hypot(*(b['est'] - b['true'][:2]))])
    return worst


def test_the_error_of_the_place_stops_growing():
    raw, fixed = tour([wp.WallPlace()])
    assert raw > 0.25 and fixed < 0.12


@pytest.mark.parametrize('w', [math.pi / 2, -math.pi])
def test_quarter_turns_of_the_wall_direction_do_not_matter(w):
    assert tour([wp.WallPlace()], w=w)[1] < 0.12


def test_a_teammates_walls_are_used():
    """Both see a wall in x now and then. In the middle of the hall, more than 6 m from those walls, nothing corrects x."""
    a, b = wp.WallPlace(), wp.WallPlace()
    assert tour([a, b], starts=((4.0, 3.0, 0.0), (12.5, 3.0, 0.0)))[1] < 0.12
    assert {k.who for k in a.walls} == {'', 'robot1'} and a.own() and not any(k.who for k in a.own())


def test_a_wall_seen_from_its_back_is_another_wall():
    """A thin rack: front and back are 0.3 m apart."""
    f = wp.WallPlace()
    front, back = np.array([[2.0, -1.0], [2.0, 1.0]]), np.array([[-1.7, -1.0], [-1.7, 1.0]])
    f.look((0.0, 0.0), 0.0, 0.0, [front])
    for _ in range(3):
        f.moved(1.0)
        assert f.look((4.0, 0.0), 0.0, 0.0, [back]) == (0.0, 0.0)
    assert len(f.walls) == 2


def test_a_robot_that_stands_still_learns_nothing_new():
    f = wp.WallPlace()
    piece = np.array([[2.0, -1.0], [2.0, 1.0]])
    f.look((0.0, 0.0), 0.0, 0.0, [piece])
    f.moved(5.0)
    moved = sum(abs(f.look((0.1, 0.0), 0.0, 0.0, [piece])[0]) for _ in range(1))
    before = f.p[0, 0]
    for _ in range(50):
        f.look((0.1 - moved, 0.0), 0.0, 0.0, [piece])
    assert moved > 0 and f.p[0, 0] == before


def test_a_correction_is_no_jump():
    f = wp.WallPlace()
    piece = np.array([[2.0, -1.0], [2.0, 1.0]])
    f.look((0.0, 0.0), 0.0, 0.0, [piece])
    f.moved(300.0)
    steps, x = [], 0.4
    for _ in range(20):
        d = f.look((x, 0.0), 0.0, 0.0, [piece])[0]
        steps.append(abs(d))
        x += d
    assert max(steps) <= wp.MAX_STEP_M + 1e-9 and abs(x) < 0.08


@pytest.mark.parametrize('rows', [[[1, 2, 3]], [[0, 0, 1, 0, 0, 1, float('nan')]], [[0, 0, 1, 0, 0, 1, -1]], [[0, 0, 1, 0, 5, 1, 0.1]], [['a'] * 7]])
def test_a_broken_message_changes_nothing(rows):
    f = wp.WallPlace()
    f.look((0.0, 0.0), 0.0, 0.0, [np.array([[2.0, -1.0], [2.0, 1.0]])])
    with pytest.raises(ValueError):
        f.from_rows('robot2', rows)
    assert len(f.walls) == 1


@pytest.fixture
def program():
    """scripts/wheel_gyro_odometry.py on the stand-in for ROS; the real modules come back afterwards."""
    kept = dict(sys.modules)
    import fake_ros
    fake_ros.install()
    spec = importlib.util.spec_from_file_location('wheel_gyro_odometry_test', os.path.join(HERE, '..', 'scripts', 'wheel_gyro_odometry.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    yield m, fake_ros
    for k in set(sys.modules) - set(kept):
        del sys.modules[k]
    sys.modules.update(kept)


@pytest.mark.parametrize('use', [False, True])
def test_the_odometry_program_with_a_start_that_is_turned(program, use):
    m, fake = program
    bus, out = fake.Bus(), []
    start = (4.0, 5.0, math.pi / 2)
    bus.make(m.WheelGyroOdometry, 'robot1', robot_name='robot1', wall_heading=True, wall_place=use, start_x=start[0], start_y=start[1], start_yaw=start[2],
             sensor_in_base=[0.1, 0.0, 0.0], range=[0.35, 6.0])
    said = []
    M, axle, rng = fake.Msg, 0.13, np.random.default_rng(3)
    real = bus.publish

    def spy(topic, msg, *a, **k):
        if topic.endswith('odom_filtered'):
            out.append(msg)
        if topic == '/team/walls':
            said.append(json.loads(msg.data))
        return real(topic, msg, *a, **k)
    bus.publish = spy
    x, y, yaw, wx, t, worst = start[0] - axle * math.cos(start[2]), start[1] - axle * math.sin(start[2]), start[2], 0.0, 0.0, 0.0

    def stamp(t):
        return M(stamp=M(sec=int(t), nanosec=int(round((t - int(t)) * 1e9))))
    for k in range(int(420 / 0.02)):
        t = round(t + 0.02, 4)
        moving = t > 3.0
        rate = -0.45 / 1.2 if moving and (t % 14.0) >= 5.6 else 0.0                 # 2.5 m straight, half a circle of 1.2 m
        v = 0.45 if moving else 0.0
        yaw += rate * 0.02
        x, y, wx = x + v * 0.02 * math.cos(yaw), y + v * 0.02 * math.sin(yaw), wx + v * 0.02 * (1 + 2 * float(DRIFT @ (math.cos(yaw), math.sin(yaw))))
        bx, by = x + axle * math.cos(yaw), y + axle * math.sin(yaw)
        assert 0.4 < bx < 19.6 and 0.4 < by < 11.6
        bus.advance(t)
        real('/robot1/imu', M(header=stamp(t), angular_velocity=M(z=rate)))
        real('imu', M(header=stamp(t), angular_velocity=M(z=rate)))
        if k % 3 == 0:
            w = M(header=stamp(t), pose=M(pose=M(position=M(x=wx, y=0.0))), twist=M(twist=M(linear=M(x=v))))
            real('wheels', w)
        if k % 10 == 0:
            p = view(yaw, bx + 0.1 * math.cos(yaw), by + 0.1 * math.sin(yaw), rng=rng)
            a = np.linspace(-0.76, 0.76, 160)
            r = np.full(160, np.inf)
            r[np.clip(np.rint((np.arctan2(p[:, 1], p[:, 0]) + 0.76) / (a[1] - a[0])).astype(int), 0, 159)] = np.hypot(*p.T)
            real('scan', M(header=stamp(t), ranges=r.tolist(), angle_min=-0.76, angle_increment=a[1] - a[0]))
        if out and t > 300 and k % 3 == 0:
            o = out[-1].pose.pose.position
            ex, ey = start[0] - o.y, start[1] + o.x                                 # odom frame -> map, start turned by 90 degrees
            worst = max(worst, math.hypot(ex - bx, ey - by))
    assert out
    if use:
        assert worst < 0.15 and said and len(said[-1]['walls']) >= 3 and all(len(q) == 7 for q in said[-1]['walls'])
    else:
        assert worst > 0.2 and not said, f'the same drive without it: {worst:.2f} m'
