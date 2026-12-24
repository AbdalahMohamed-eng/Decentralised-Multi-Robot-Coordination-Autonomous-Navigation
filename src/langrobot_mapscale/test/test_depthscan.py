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


def render(wall_x=None, box=None, w=320, h=200, floor=True, pitch=0.0, height=H):
    """Depth along the optical axis of a wall plane at x = wall_x, a box (x, y0, y1, z0, z1) and the floor."""
    f = w / 2 / math.tan(FOV / 2)
    right, down = np.meshgrid((np.arange(w) + 0.5 - w / 2) / f, (np.arange(h) + 0.5 - h / 2) / f)
    c, s = math.cos(pitch), math.sin(pitch)
    fx, fz, fy = c - s * down, -(s + c * down), -right          # ray direction per unit depth (x fwd, y left, z up)
    d = np.full((h, w), np.inf)
    if floor:
        with np.errstate(divide='ignore'):
            d = np.where(fz < 0, -height / fz, d)
    if wall_x is not None:
        d = np.minimum(d, wall_x / fx)
    if box is not None:
        x, y0, y1, z0, z1 = box
        t = x / fx
        hit = (t * fy >= y0) & (t * fy <= y1) & (height + t * fz >= z0) & (height + t * fz <= z1)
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


MAST = dict(pitch=-math.radians(15.0), height=0.35)            # config/sensors.yaml rgbd_mast


def mast(**kw):
    a, _ = depthscan.angles(320, FOV)
    return a, depthscan.depth_to_scan(render(**kw, **MAST), FOV, 0.35, OBST, RNG, MAST['pitch'])


def test_camera_on_a_mast_measures_like_the_low_one():
    """Looking 15 deg up, a column of the picture is no single direction any more: a wall must stay straight up to the edges."""
    a, r = mast(wall_x=3.0)
    seen = np.isfinite(r)
    assert seen[np.abs(a) < math.radians(42)].all() and np.allclose(r[seen] * np.cos(a[seen]), 3.0, atol=0.03)
    a, r = mast(box=(2.0, 0.5, 1.0, 0.0, 1.0))
    hit = np.degrees(a[np.isfinite(r)])
    assert hit.min() == pytest.approx(math.degrees(math.atan2(0.5, 2)), abs=0.6) and hit.max() == pytest.approx(math.degrees(math.atan2(1.0, 2)), abs=0.6)


@pytest.mark.parametrize('kw', [{}, MAST])
def test_a_wall_that_is_too_near_is_not_free_floor(kw):
    """n7_pictures_front3 2026-12-23: 10 to 29 cm in front of a wall every ray said 'free', 18 m2 behind the walls of the hall became floor."""
    cam = dict(dict(pitch=0.0, height=H), **kw)
    a, inc = depthscan.angles(320, FOV)
    for wall in (0.10, 0.20, 0.29):
        r = depthscan.depth_to_scan(render(wall_x=wall, **cam), FOV, cam['height'], OBST, RNG, cam['pitch'])
        assert not np.isposinf(r).any() and np.isnan(r[np.abs(a) < 0.1]).all()
        assert logic.free_along(r, a[0], inc, 1, lidar=(0.10, 0.0, 0.0)) == 0.0          # and no creep ahead
    near_box = render(box=(0.2, -0.03, 0.03, 0.0, 0.3), wall_x=3.0, **cam)               # a post in front of a wall that is measured
    r = depthscan.depth_to_scan(near_box, FOV, cam['height'], OBST, RNG, cam['pitch'])
    assert np.isnan(r[np.abs(a) < 0.1]).all() and np.isfinite(r[(np.abs(a) > 0.3) & (np.abs(a) < 0.7)]).all()


def test_a_tilt_of_nearly_zero_changes_nothing():
    for kw in (dict(wall_x=2.5), dict(box=(2.0, 0.5, 1.0, 0.0, 1.0)), {}):
        d = render(**kw)
        flat, tilted = (depthscan.depth_to_scan(d, FOV, H, OBST, RNG, p) for p in (0.0, 1e-7))
        assert np.allclose(np.nan_to_num(flat, posinf=99, nan=-1), np.nan_to_num(tilted, posinf=99, nan=-1), atol=0.03)      # half a pixel


def test_mast_nothing_in_sight_is_free_and_the_edge_it_cannot_reach_is_unknown():
    a, r = mast()
    assert np.isposinf(r[np.abs(a) < math.radians(42)]).all()              # the floor is no obstacle
    assert np.isnan(r[[0, -1]]).all()                                      # at the horizon the tilted picture is 85 deg wide, not 87
    r = depthscan.depth_to_scan(np.full((200, 320), np.nan), FOV, 0.35, OBST, RNG, MAST['pitch'])
    assert np.isnan(r).all()


@pytest.mark.parametrize('wall', [0.5, 1.0, 2.0, 3.6, 5.0, 5.8])
def test_mast_no_ray_looks_over_a_wall(wall):
    """n7_pictures_front5 2026-12-23: the outermost ray of nearly every scan said 'free' with a wall 1 to 5 m away."""
    a, r = mast(wall_x=wall)
    assert not np.isposinf(r[wall / np.cos(a) < RNG[1]]).any()
    assert np.isfinite(r).sum() + np.isposinf(r).sum() >= 300              # and only the few at the edge are given up


def test_mast_sees_low_things_from_a_distance_only():
    """The price of the tilt, as written in config/sensors.yaml."""
    far, near = mast(box=(1.5, -0.5, 0.5, 0.0, 0.10))[1], mast(box=(0.7, -0.3, 0.3, 0.0, 0.10))[1]
    assert np.isfinite(far[150:170]).all() and np.isposinf(near[150:170]).all()
    assert np.isfinite(mast(box=(0.5, -0.3, 0.3, 0.0, 0.9))[1][150:170]).all()        # a rack is seen from close by too


def d455():
    with open(os.path.join(HERE, '..', 'config', 'sensors.yaml')) as fh:
        return yaml.safe_load(fh)['d455_mast']


def d455_scan(noise=False, **scene):
    """What the D455 of sensors.yaml makes of a scene."""
    import camera_noise
    p = d455()
    w, h = p['image']
    pitch = -math.radians(p['up'])
    img = render(w=w, h=h, pitch=pitch, height=p['height'], **scene)
    if noise:
        img = camera_noise.disturb(img, p['fov'], camera_noise.Noise(**p['noise']), 1, 1)
    return depthscan.angles(w, p['fov'])[0], depthscan.depth_to_scan(img, p['fov'], p['height'], p['obstacle_height'], p['range'], pitch, p['min_pixels'],
                                                                     math.tan(math.radians(p['floor_slack_deg'])))


def test_the_d455_has_a_lower_picture_and_still_sees_walls_and_free_floor():
    a, r = d455_scan(wall_x=3.0)
    seen = np.abs(a) < math.radians(42)
    assert np.allclose(r[seen] * np.cos(a[seen]), 3.0, atol=0.03)
    assert np.isposinf(d455_scan()[1][seen]).all()
    a, r = d455_scan(wall_x=3.0, noise=True)
    assert np.isfinite(r[seen]).mean() > 0.95 and np.nanmax(np.abs(r[seen] * np.cos(a[seen]) - 3.0)) < 0.2
    assert np.isfinite(d455_scan(box=(1.7, -0.5, 0.5, 0.0, 0.10))[1][150:170]).all()


def test_the_d455_with_the_nose_at_a_wall_calls_nothing_free():
    """Nearer than 0.35 m it measures nothing. That must never read as 'nothing there' (n7_pictures_front3: floor cleared behind walls)."""
    for x in (0.2, 0.3, 0.34):
        assert not np.isposinf(d455_scan(wall_x=x, noise=True)[1]).any()


def tilted_wrongly(wrong_deg, noise=True, **scene):
    """The camera sits wrong_deg further down than the software believes and measures with errors."""
    import camera_noise
    img = render(pitch=MAST['pitch'] + math.radians(wrong_deg), height=0.35, **scene)
    img = camera_noise.disturb(img, FOV, camera_noise.Noise(), 1, 1) if noise else img
    kw = dict(min_pixels=2, floor_slack=math.tan(math.radians(1.0)))
    plain, robust = (depthscan.depth_to_scan(img, FOV, 0.35, OBST, RNG, MAST['pitch'], **k) for k in ({}, kw))
    return plain, robust


@pytest.mark.parametrize('wrong', [-1.0, -0.5, 0.0, 0.5, 1.0])
def test_a_camera_that_sits_one_degree_wrong_does_not_take_the_floor_for_a_wall(wrong):
    """Recorded factory pictures 2026-12-24: 1 deg too far down made 75 % of all directions an obstacle."""
    plain, robust = tilted_wrongly(wrong)
    assert not np.isfinite(robust).any()
    if wrong == 1.0:
        assert np.isfinite(plain).mean() > 0.5                              # what the margin is for


def test_the_margin_hides_nothing_that_is_close():
    for wrong in (-1.0, 0.0, 1.0):
        a = depthscan.angles(320, FOV)[0]
        _, r = tilted_wrongly(wrong, box=(1.2, -0.3, 0.3, 0.0, 0.12))
        assert np.isfinite(r[np.abs(a) < 0.15]).mean() > 0.8
        _, r = tilted_wrongly(wrong, wall_x=2.0)
        ok = np.isfinite(r)
        assert ok[np.abs(a) < 0.7].mean() > 0.95 and np.abs(r * np.cos(a) - 2.0)[ok].max() < 0.1


def test_single_wrong_pixels_are_no_obstacle():
    img = render(wall_x=4.0)
    img[95, ::7] = 1.0
    one, two = (depthscan.depth_to_scan(img, FOV, H, OBST, RNG, 0.0, k) for k in (1, 2))
    assert np.nanmin(one) < 1.5 and np.nanmin(two) > 3.9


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
    for name in ('rgbd', 'rgbd_mast'):                          # one camera: the pictures come from where the depth is measured
        p, m = cfg[name], cfg[name]['color']['cameras']['front']
        assert [m['x'], m['y'], m['z'], m['yaw'], m['up']] == pytest.approx([*p['pose_in_base'][:2], p['height'], 0.0, p.get('up', 0.0)])
        assert p['color']['fov'] == p['fov']
    # the D455 has its lenses beside each other: 47.5 mm to the left of the screw, the colour lens 59 mm further right (data sheet, realsense2_description)
    p = cfg['d455_mast']
    m = p['color']['cameras']['front']
    assert p['scan_frame'] and p['pose_in_base'][1] == 0.0475 and m['y'] == pytest.approx(0.0475 - 0.059) and (m['z'], m['up']) == (p['height'], p['up'])
    assert p['image'][0] / p['image'][1] == pytest.approx(848 / 480, rel=0.01) and p['range'][0] >= 0.35
