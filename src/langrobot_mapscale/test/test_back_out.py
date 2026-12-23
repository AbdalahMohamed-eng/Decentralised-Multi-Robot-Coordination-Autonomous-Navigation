"""A robot that creeps to and fro without finding a plan leaves the place (explorer.back_out, logic.free_in_map).
Gazebo run n1_rgbd_w2 2026-12-23: 0.7 m ahead, 0.5 m back, 200 s long, in a 1.5 m aisle; the way out began 3 m farther back."""
import importlib.util
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import logic  # noqa: E402

RES, UP = 0.05, math.pi / 2


def aisle():
    """Clearance of a 1.5 m wide, 6 m long aisle along y, closed at the upper end."""
    from scipy import ndimage
    free = np.zeros((140, 60), bool)
    free[0:120, 15:45] = True
    return ndimage.distance_transform_edt(free) * RES


def test_free_way_in_the_map():
    c = aisle()
    assert logic.free_in_map(c, RES, (0.0, 0.0), (1.5, 5.4, UP), 1) == pytest.approx(0.3, abs=0.1)
    assert logic.free_in_map(c, RES, (0.0, 0.0), (1.5, 5.4, UP), -1) == logic.BACK_OUT_M
    assert logic.free_in_map(c, RES, (0.0, 0.0), (1.5, 1.4, UP), -1) < 1.4             # the map ends there
    assert logic.free_in_map(c, RES, (0.0, 0.0), (1.5, 5.4, 0.0), 1) < 0.55            # across: a wall


def test_the_third_creep_leaves_the_aisle():
    rclpy = pytest.importorskip('rclpy')
    assert rclpy
    spec = importlib.util.spec_from_file_location('explorer_node', os.path.join(HERE, '..', 'scripts', 'explorer.py'))
    ex = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ex)
    r = SimpleNamespace(vain=0, far_nudge=None, nudge_dir=1, clearance=aisle(), path_clearance=0.28,
                        grid=SimpleNamespace(res=RES, ox=0.0, oy=0.0), get_logger=lambda: SimpleNamespace(info=lambda t: None))
    for _ in range(ex.VAIN_NUDGES):
        ex.Explorer.back_out(r, (1.5, 5.0, UP))
        assert r.far_nudge is None and r.nudge_dir == 1
    ex.Explorer.back_out(r, (1.5, 5.0, UP))
    assert r.far_nudge == logic.BACK_OUT_M and r.nudge_dir == -1
