"""worlds/factory_real.sdf: same contact outlines as factory.sdf, and what a robot can hit is drawn where it can be seen (n7_rel_r11
2026-12-22: a contact block of the depot reached 0.28 m beyond the drawn stairs)."""
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.environ.get('FACTORY_REAL_DIR', os.path.join(HERE, '..', 'worlds'))
REAL = os.path.join(WORLDS, 'factory_real.sdf')
REPO = os.environ.get('REPO', os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'eval'))
import worldmap  # noqa: E402

HEIGHTS = (0.07, 0.10, 0.214, 0.30, 0.42)       # [m] ultrasonic sensors, LiDAR, top of the robot and above
TOLERANCE = 0.03


def triangles():
    """{model: (k, 3, 3) world coordinates} of every mesh visual."""
    out = {}
    for m in ET.parse(REAL).getroot().iter('model'):
        p = [float(v) for v in (m.findtext('pose') or '0 0 0 0 0 0').split()]
        assert p[3:] == [0.0, 0.0, 0.0]
        for uri in m.iter('uri'):
            v, f = [], []
            with open(os.path.join(WORLDS, uri.text)) as fh:
                for line in fh:
                    if line.startswith('v '):
                        v.append([float(x) for x in line.split()[1:]])
                    elif line.startswith('f '):
                        f.append([int(x.split('/')[0]) - 1 for x in line.split()[1:]])
            out.setdefault(m.get('name'), []).append(np.array(v)[np.array(f)] + p[:3])
    return {k: np.concatenate(v) for k, v in out.items()}


def cut(tri, z):
    """Points every 5 mm or less on the lines in which the plane z cuts the triangles."""
    t = tri[(tri[:, :, 2].min(1) < z) & (tri[:, :, 2].max(1) > z)]
    pts = []
    for q in t:
        e = []
        for a, b in ((q[0], q[1]), (q[1], q[2]), (q[2], q[0])):
            if (a[2] - z) * (b[2] - z) < 0:
                e.append((a + (z - a[2]) / (b[2] - a[2]) * (b - a))[:2])
        if len(e) == 2:
            n = max(2, int(math.dist(*e) / 0.005) + 1)
            pts.append(e[0] + np.linspace(0, 1, n)[:, None] * (e[1] - e[0]))
    return np.concatenate(pts) if pts else np.empty((0, 2))


def outline(shape):
    """Points every cm on the contact outline."""
    if shape[0] == 'cyl':
        a = np.arange(0, 2 * math.pi, 0.01 / shape[3])
        return np.stack([shape[1] + shape[3] * np.cos(a), shape[2] + shape[3] * np.sin(a)], 1)
    _, x, y, _, sx, sy = shape
    u, v = np.arange(-sx / 2, sx / 2 + 1e-9, 0.01), np.arange(-sy / 2, sy / 2 + 1e-9, 0.01)
    return np.concatenate([np.stack([x + u, np.full_like(u, y + s * sy / 2)], 1) for s in (-1, 1)]
                          + [np.stack([np.full_like(v, x + s * sx / 2), y + v], 1) for s in (-1, 1)])


def beyond(shape, p):
    """How far the points lie outside the contact outline [m]."""
    if shape[0] == 'cyl':
        return np.hypot(p[:, 0] - shape[1], p[:, 1] - shape[2]) - shape[3]
    return np.maximum(np.abs(p[:, 0] - shape[1]) - shape[4] / 2, np.abs(p[:, 1] - shape[2]) - shape[5] / 2)


def test_contact_outlines_are_those_of_the_factory():
    old = worldmap.shapes(os.path.join(REPO, 'langrobot_bringup', 'worlds', 'factory.sdf'))
    assert worldmap.shapes(REAL) == old and len(old) == 17
    assert worldmap.shapes(REAL, z=0.07) == old


@pytest.mark.parametrize('z', HEIGHTS)
def test_everything_a_robot_can_hit_is_drawn_at_its_place(z):
    from scipy.spatial import cKDTree
    tri, shapes = triangles(), worldmap.shapes(REAL)
    names = [m.get('name') for m in ET.parse(REAL).getroot().iter('model') if m.find('link/collision') is not None and m.get('name') != 'ground_plane']
    for name, shape in zip(names, shapes, strict=True):
        p, o = cut(tri[name], z), outline(shape)
        gap = cKDTree(p).query(o)[0]
        assert gap.max() <= TOLERANCE, f'{name} at {z} m: contact {gap.max():.3f} m from anything drawn'
        assert beyond(shape, p).max() <= 0.002, f'{name} at {z} m: drawn {beyond(shape, p).max():.3f} m outside its contact outline'


def test_steel_is_worn():
    """A 2D-to-3D model needs something to hold on to. The pictures of n7_pictures_front1 (2026-12-23) showed brand-new steel: git had put the new
    surfaces into factory_plant, whose old files were the same."""
    import cv2
    for name in ('yellowsteel', 'bluesteel', 'orangesteel', 'greysteel', 'greymachine'):
        img = cv2.imread(os.path.join(WORLDS, 'factory_real', 'textures', f'{name}.jpg'), cv2.IMREAD_GRAYSCALE)
        assert img.shape == (1024, 1024), name                             # 1 m of steel, 1 mm per pixel
        half = cv2.resize(img, (512, 512), interpolation=cv2.INTER_AREA)
        strong = cv2.cornerMinEigenVal(half, 5) > 4e-4
        tiles = [strong[r:r + 64, c:c + 64].any() for r in range(0, 512, 64) for c in range(0, 512, 64)]
        assert np.mean(tiles) > 0.8, f'{name}: only {np.mean(tiles):.0%} of the surface has marks'


def test_no_light_marker_in_the_pictures():
    """Gazebo draws a green marker at every light, also into camera and depth pictures (n7_pictures_check2 2026-12-23)."""
    lights = list(ET.parse(REAL).getroot().iter('light'))
    assert len(lights) == 6 and all(li.findtext('visualize') == 'false' for li in lights)


def test_nothing_without_contact_hangs_low():
    tri = triangles()
    assert tri['roof'][:, :, 2].min() > 2.5
    assert np.abs(tri['ground_plane'][:, :, 2]).max() <= 0.001
