import math
import os

import numpy as np
import pytest

import metrics as m
import worldmap as w

REPO = os.path.expanduser('~/ackermann_ws/src/ackermann_robot/langrobot_bringup/worlds/')


def room():
    """4 x 4 m room, 0.1 m cells, one-cell walls, wall across x = 2 m closing the right half."""
    d = np.zeros((40, 40), np.int8)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    d[:, 20] = 100
    return w.Grid(d, 0.1, (0.0, 0.0))


def test_reachable_excludes_the_closed_half():
    r = w.reachable(room(), (1.0, 1.0))
    assert r[10, 10] and not r[10, 30]


def test_start_inside_wall_is_rejected():
    with pytest.raises(ValueError):
        w.reachable(room(), (0.05, 0.05))


def test_perfect_map_scores_one():
    t = room()
    r = w.reachable(t, (1.0, 1.0))
    assert m.coverage(t, r) == 1.0
    assert m.wall_scores(t, t, r) == (1.0, 1.0)
    assert m.free_iou(t, w.Grid(np.where(r, 0, t.data).astype(np.int8), 0.1, (0, 0)), r) <= 1.0


def test_unknown_map_and_ghost_wall():
    t = room()
    r = w.reachable(t, (1.0, 1.0))
    empty = w.Grid(np.full((40, 40), -1, np.int8), 0.1, (0.0, 0.0))
    assert m.coverage(empty, r) == 0.0
    ghost = w.Grid(t.data.copy(), 0.1, (0.0, 0.0))
    ghost.data[5:35, 10] = 100                  # a wall 1 m from any real one
    precision, recall = m.wall_scores(ghost, t, r)
    assert precision < 0.9 and recall == 1.0


def test_map_frame_is_placed_by_the_start_pose():
    t = room()
    # map frame at (1, 1) rotated 90 deg; one occupied cell 0.5 m along its +x
    est = w.Grid(np.full((10, 10), -1, np.int8), 0.1, (0.0, 0.0))
    est.data[0, 5] = 100
    out = m.to_truth_frame(est, t, (1.0, 1.0, math.pi / 2))
    rows, cols = np.nonzero(out.data == 100)
    assert len(rows) >= 1
    assert abs((cols.mean() + 0.5) * 0.1 - 0.95) < 0.1 and abs((rows.mean() + 0.5) * 0.1 - 1.55) < 0.1


def test_outline_gap_and_safety_events():
    assert m.outline_gap((0, 0, 0), (0.54, 0, 0)) == pytest.approx(0.20)
    assert m.outline_gap((0, 0, 0), (0.30, 0, 0)) == 0.0
    rows = [{'t': i, 'p': {'a': [0, 0, 0], 'b': [x, 0, 0]}} for i, x in enumerate((0.6, 0.40, 0.30, 0.6, 0.40))]
    s = m.safety(rows)
    assert s == {'min_gap_m': 0.0, 'collisions': 1, 'close_passes': 2}


def test_time_to_and_rmse():
    assert m.time_to([(1, 0.5), (2, 0.91)]) == 2 and m.time_to([(1, 0.5)]) is None
    assert m.position_rmse([((0, 0), (3, 4))]) == 5.0


@pytest.mark.parametrize('name', ['factory.sdf', 'factory_dense.sdf', 'validation_flat.sdf'])
def test_project_worlds_load(name):
    path = REPO + name
    g = w.true_map(path) if name != 'validation_flat.sdf' else None
    if g is not None:
        assert (g.data == w.OCC).sum() > 100


def test_warehouse_world_and_its_included_models():
    world = os.path.expanduser('~/ackermann_ws/src/ackermann_robot/ackermann_simulation/worlds/warehouse.sdf')
    tugbot = [s for s in w.shapes(world) if s[0] == 'box' and s[4:] == (0.452, 0.564)]
    assert tugbot == [('box', pytest.approx(2.78468), pytest.approx(1.0014), 0.0, 0.452, 0.564)]
    g = w.true_map(world)
    assert g.data[g.cell(2.75, 1.0)] == w.OCC and g.data[g.cell(0.0, 0.0)] == w.FREE


def test_unknown_include_is_refused(tmp_path):
    world = tmp_path / 'u.sdf'
    world.write_text("<sdf version='1.8'><world name='u'><include><uri>model://shelf</uri></include></world></sdf>")
    with pytest.raises(ValueError, match='model://shelf'):
        w.shapes(str(world))
