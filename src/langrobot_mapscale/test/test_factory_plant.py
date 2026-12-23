"""worlds/factory_plant.sdf: what a robot can hit is drawn where its sensors can see it, and every free part of the hall can be reached."""
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_factory_real as tr  # noqa: E402
import worldmap  # noqa: E402

PLANT = os.path.join(tr.WORLDS, 'factory_plant.sdf')


@pytest.fixture(scope='module')
def drawn():
    old, tr.REAL = tr.REAL, PLANT
    try:
        return tr.triangles()['plant_looks']
    finally:
        tr.REAL = old


def inside(shape, p, by):
    return tr.beyond(shape, p) < -by


@pytest.mark.parametrize('z', tr.HEIGHTS)
def test_contact_and_drawing_agree(drawn, z):
    from scipy.spatial import cKDTree
    shapes, pts = worldmap.shapes(PLANT, z=z), tr.cut(drawn, z)
    tree = cKDTree(pts)
    for s in shapes:
        o = tr.outline(s)
        o = o[~np.any([inside(q, o, 0.001) for q in shapes if q is not s], axis=0)]      # the part that can be touched
        gap = tree.query(o)[0]
        assert gap.max() <= tr.TOLERANCE, f'{s} at {z} m: contact {gap.max():.3f} m from anything drawn'
    out = np.min([tr.beyond(s, pts) for s in shapes], axis=0)
    assert out.max() <= 0.004, f'drawn {out.max():.3f} m outside every contact outline at {z} m, near {pts[out.argmax()].round(2)}'


def test_nothing_hangs_low_without_contact(drawn):
    """Between 0.45 m and the height of a robot with room to spare (0.8 m) nothing may stick out either."""
    for z in (0.5, 0.6, 0.7):
        pts, shapes = tr.cut(drawn, z), worldmap.shapes(PLANT, z=z)
        assert np.min([tr.beyond(s, pts) for s in shapes], axis=0).max() <= 0.004


def test_whole_hall_is_connected_and_the_starts_are_free():
    import yaml
    from scipy import ndimage
    t = worldmap.true_map(PLANT)
    d = ndimage.distance_transform_edt(t.data <= 0) * t.res
    hall = np.zeros(d.shape, bool)
    a, b = t.cell(0.0, 0.0), t.cell(60.0, 40.0)
    hall[a[0]:b[0], a[1]:b[1]] = True
    label, n = ndimage.label((d > 0.45) & hall)
    size = ndimage.sum(np.ones_like(label), label, range(1, n + 1)) * t.res ** 2
    assert max(size) / sum(size) > 0.999 and max(size) > 1500
    with open(os.path.join(HERE, '..', 'config', 'start_layouts.yaml')) as fh:
        starts = yaml.safe_load(fh).get('factory_plant', {})
    for name, poses in starts.items():
        assert all(d[t.cell(x, y)] >= 0.6 for x, y, _ in poses), name


def test_names_are_unique():
    names = [m.get('name') for m in ET.parse(PLANT).getroot().iter('model')]
    assert len(names) == len(set(names)) > 70
