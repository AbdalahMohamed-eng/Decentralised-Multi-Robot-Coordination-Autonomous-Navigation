"""Depth image -> scan (depthscan.py): synthetic scenes rendered by exact ray casting. No ROS."""
import math
import os
import re
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import depthscan  # noqa: E402
import logic  # noqa: E402
import measure  # noqa: E402

FOV, H, OBST, RNG = math.radians(87.0), 0.1194, (0.04, 0.40), (0.3, 6.0)


def render(wall_x=None, box=None, w=320, h=200, floor=True, pitch=0.0):
    """Depth along the optical axis of a wall plane at x = wall_x, a box (x, y0, y1, z0, z1) and the floor."""
    f = w / 2 / math.tan(FOV / 2)
    right, down = np.meshgrid((np.arange(w) + 0.5 - w / 2) / f, (np.arange(h) + 0.5 - h / 2) / f)
    c, s = math.cos(pitch), math.sin(pitch)
    fx, fz, fy = c - s * down, -(s + c * down), -right          # ray direction per unit depth (x fwd, y left, z up)
    d = np.full((h, w), np.inf)
    if floor:
        with np.errstate(divide='ignore'):
            d = np.where(fz < 0, -H / fz, d)
    if wall_x is not None:
        d = np.minimum(d, wall_x / fx)
    if box is not None:
        x, y0, y1, z0, z1 = box
        t = x / fx
        hit = (t * fy >= y0) & (t * fy <= y1) & (H + t * fz >= z0) & (H + t * fz <= z1)
        d = np.where(hit, np.minimum(d, t), d)
    return np.where(d > 12.0, np.inf, d)


def scan(img, **kw):
    a, _ = depthscan.angles(img.shape[1], FOV)
    return a, depthscan.depth_to_scan(img, FOV, H, OBST, RNG, **kw)


def test_wall_ahead_and_the_floor_is_not_an_obstacle():
    a, r = scan(render(wall_x=3.0))
    assert np.allclose(r * np.cos(a), 3.0, atol=0.03)            # a flat wall, not a curved one, and no floor hits


def test_nothing_in_range_is_free_not_unknown():
    _, r = scan(render())
    assert np.isposinf(r).all()


def test_no_measurement_is_unknown_not_free():
    img = render(wall_x=3.0)
    img[:, :100] = 0.0                                           # RealSense: 0 = no depth
    img[:, 100:140] = np.nan
    a, r = scan(img)
    left = a > math.atan(1.02 * (160 - 140) / (160 / math.tan(FOV / 2)))
    assert np.isnan(r[left]).all() and np.isfinite(r[a < 0]).all()


def test_low_box_is_seen_high_beam_is_not():
    a, r = scan(render(wall_x=5.0, box=(2.0, 0.4, 1.0, 0.0, 0.12)))        # 12 cm high: one-row scans miss it
    on = (a > math.atan2(0.5, 2)) & (a < math.atan2(0.9, 2))
    assert np.allclose(r[on] * np.cos(a[on]), 2.0, atol=0.03)
    _, r = scan(render(wall_x=5.0, box=(2.0, -3.0, 3.0, 0.8, 1.2)))
    assert np.nanmin(r) > 4.9


def test_left_is_positive():
    a, r = scan(render(box=(2.0, 0.5, 1.5, 0.0, 1.0)))
    assert np.isfinite(r[(a > 0.3) & (a < 0.6)]).all() and np.isposinf(r[a < 0]).all()


def test_pitched_camera():
    p = math.radians(10.0)
    a, r = scan(render(wall_x=3.0, pitch=p), pitch=p)
    mid = np.abs(a) < 0.3
    assert np.allclose(r[mid] * np.cos(a[mid]), 3.0, atol=0.05)


def test_unseen_direction_is_never_free():
    """A forward camera shows nothing behind the robot: the reverse start-up creep must not take that as free space."""
    a, inc = depthscan.angles(320, FOV)
    empty = np.full(320, np.inf)
    cam = (0.10, 0.0, 0.0)
    assert logic.free_along(empty, a[0], inc, 1, lidar=cam) == math.inf
    assert logic.free_along(empty, a[0], inc, -1, lidar=cam) == 0.0
    assert logic.free_along(np.full(320, np.nan), a[0], inc, 1, lidar=cam) == 0.0          # nothing measured at all
    ext = measure.extents(empty, a[0], inc, 0.0, 0.0, lidar=cam)
    assert math.isinf(ext['ahead']) and all(math.isnan(ext[k]) for k in ('left', 'right', 'behind'))
    lid = logic.free_along(np.full(360, np.inf), -math.pi, math.radians(1.0), -1)
    assert lid == math.inf                                                                   # the LiDAR is unchanged


def test_profiles_match_the_robot_model():
    with open(os.path.join(HERE, '..', 'config', 'sensors.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    assert cfg['lidar']['pose_in_base'] == pytest.approx(list(logic.LIDAR_IN_BASE))
    urdf = os.path.join(HERE, '..', '..', 'ackermann_description', 'urdf')
    base, sens = (open(os.path.join(urdf, f)).read() for f in ('base.xacro', 'sensors.xacro'))
    prop = {k: float(re.search(rf'name="{k}" value="([-\d.]+)"', base).group(1)) for k in ('wheel_radius', 'wheel_offset_z')}
    cam = [float(v) for v in re.search(r'camera_joint.*?xyz="([^"]+)"', sens, re.S).group(1).split()]
    assert cfg['rgbd']['height'] == pytest.approx(prop['wheel_radius'] - prop['wheel_offset_z'] + cam[2], abs=1e-3)
    assert cfg['rgbd']['pose_in_base'][0] == pytest.approx(-0.13 + cam[0])
    for p in cfg.values():
        assert 0 < p['range'][0] < p['range'][1] and 0 < p['fov'] <= 2 * math.pi + 1e-9
