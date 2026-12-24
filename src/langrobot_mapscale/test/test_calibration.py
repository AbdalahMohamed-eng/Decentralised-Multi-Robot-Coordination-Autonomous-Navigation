"""Lens data of a real camera: the picture is brought into the shape the software expects."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import calibration as cal  # noqa: E402

FOV = 1.5184
WANT = cal.ideal(320, 200, FOV)
REAL = cal.from_info(640, 400, [345.0, 0, 316.2, 0, 344.1, 205.7, 0, 0, 1], [-0.055, 0.066, -0.0004, 0.0007, -0.021])


def test_the_ideal_camera_changes_nothing():
    img = np.random.default_rng(0).random((200, 320))
    t = cal.lookup(WANT, WANT)
    assert cal.covered(t) == 1.0
    assert (cal.nearest(img, t) == img).all()
    assert cal.fov(WANT) == pytest.approx(FOV)


@pytest.mark.parametrize('d', [(), (-0.055, 0.066, -0.0004, 0.0007, -0.021), (0.3, 0.02, 0.001, -0.001, 0.0, 0.62, 0.05, 0.001)])
def test_the_table_is_the_one_of_opencv(d):
    cv2 = pytest.importorskip('cv2')
    real = cal.from_info(640, 400, [345.0, 0, 316.2, 0, 344.1, 205.7, 0, 0, 1], d, 'rational_polynomial' if len(d) == 8 else 'plumb_bob')
    u, v = cal.lookup(real, WANT)
    k = np.array([[345.0, 0, 316.2], [0, 344.1, 205.7], [0, 0, 1]])
    n = np.array([[WANT.fx, 0, WANT.cx - 0.5], [0, WANT.fy, WANT.cy - 0.5], [0, 0, 1]])
    a, b = cv2.initUndistortRectifyMap(k, np.array(d) if d else None, None, n, (320, 200), cv2.CV_32FC1)
    ok = u > -1
    assert ok.mean() > 0.9
    assert np.abs(u - a)[ok].max() < 0.01 and np.abs(v - b)[ok].max() < 0.01


def test_a_wall_seen_through_a_real_lens_stands_where_it_is():
    """Depth of a slanted wall through the real lens; after the table every pixel must have the depth of the ideal camera. Without it 3 cm off."""
    def wall(cam, c, r):
        x, y = (c + 0.5 - cam.cx) / cam.fx, (r + 0.5 - cam.cy) / cam.fy
        for _ in range(20):                                 # the ray behind a pixel of the distorted picture, by iteration
            a, b = cal.distort(x, y, cam.d)
            x, y = x + (c + 0.5 - cam.cx) / cam.fx - a, y + (r + 0.5 - cam.cy) / cam.fy - b
        return 2.0 / (1 - 0.5 * x)                          # the plane z = 2 + 0.5 x
    seen = wall(REAL, *np.meshgrid(np.arange(640.0), np.arange(400.0)))
    true = wall(WANT, *np.meshgrid(np.arange(320.0), np.arange(200.0)))
    t = cal.lookup(REAL, WANT)
    got, ok = cal.nearest(seen, t), t[0] > -1
    left = np.abs(got - true)[ok].max()
    assert left < 0.01
    assert np.abs(seen[::2, ::2] - true).max() > 3 * left


def test_what_the_real_camera_does_not_see_is_no_measurement():
    narrow = cal.ideal(640, 400, math.radians(69))
    t = cal.lookup(narrow, WANT)
    d = cal.nearest(np.full((400, 640), 3.0, np.float32), t)
    assert 0.4 < cal.covered(t) < 0.75
    assert (d[:, 0] == 0).all() and (d[:, 160] == 3.0).any() and d.dtype == np.float32


def test_strong_distortion_does_not_fold_far_rays_back_into_the_picture():
    barrel = cal.Camera(640, 400, 700.0, 700.0, 320.0, 200.0, (-0.35, 0.0, 0.0, 0.0, 0.0))
    u, _ = cal.lookup(barrel, cal.ideal(320, 200, math.radians(150)))
    row = u[100]
    seen = np.flatnonzero(row > -1)
    assert len(seen) and (np.diff(seen) == 1).all() and (np.diff(row[seen]) > 0).all()


@pytest.mark.parametrize('k,d,model', [([0.0] * 9, [], 'plumb_bob'), ([300, 0, 320, 0, 300, 200, 0, 0, 1], [0.1] * 4, 'equidistant'),
                                       ([300, 0, 320, 0, 300, 200, 0, 0, 1], [0.1] * 3, 'plumb_bob'),
                                       ([300, 0, math.nan, 0, 300, 200, 0, 0, 1], [], 'plumb_bob')])
def test_an_unusable_calibration_is_refused(k, d, model):
    with pytest.raises(ValueError):
        cal.from_info(640, 400, k, d, model)


def floor_picture(height, up, roll, wall=None):
    """Exact depth of a flat floor (and a wall in front) for a camera that sits like this."""
    c, r = np.meshgrid((np.arange(320) + 0.5 - WANT.cx) / WANT.fx, (np.arange(200) + 0.5 - WANT.cy) / WANT.fy)
    n = np.array([-math.sin(roll) * math.cos(up), math.cos(roll) * math.cos(up), -math.sin(up)])      # down, in the camera's axes
    drop = c * n[0] + r * n[1] + n[2]
    d = np.where(drop > 1e-6, height / np.where(drop > 1e-6, drop, 1.0), np.inf)
    return d if wall is None else np.minimum(d, wall)


@pytest.mark.parametrize('height,up,roll', [(0.35, 15.0, 0.0), (0.35, 14.0, 0.0), (0.33, 17.0, 1.5), (0.38, 12.0, -2.0)])
def test_the_floor_tells_how_the_camera_sits(height, up, roll):
    import camera_noise
    exact = floor_picture(height, math.radians(up), math.radians(roll), wall=3.5)
    for d, tol in ((exact, 0.05), (camera_noise.disturb(exact, FOV, camera_noise.Noise(bias=0.0), 3, 1), 0.3)):
        q = cal.floor(d, WANT, 0.35, math.radians(15.0))
        assert q['height'] == pytest.approx(height, abs=0.01)
        assert math.degrees(q['up']) == pytest.approx(up, abs=tol) and math.degrees(q['roll']) == pytest.approx(roll, abs=tol)
        assert q['share'] > 0.5                              # the foot of the wall could be floor as well


def test_without_floor_there_is_no_answer():
    assert cal.floor(np.full((200, 320), 1.0), WANT, 0.35, math.radians(15.0)) is None
    assert cal.floor(np.zeros((200, 320)), WANT, 0.35, math.radians(15.0)) is None
