"""Errors of a stereo depth camera (camera_noise.py)."""
import dataclasses
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import camera_noise as cn  # noqa: E402

FOV = 1.5184


def spread(z, n):
    d = cn.disturb(np.full((200, 320), z), FOV, n, 1, 1)
    return (d[d > 0] - z).std()


def test_the_error_grows_with_the_square_of_the_distance():
    n = cn.Noise(bias=0.0, holes=0.0)
    assert spread(4.0, n) == pytest.approx(4 * spread(2.0, n), rel=0.02)
    assert spread(4.0, n) == pytest.approx(16 * 0.1 / (848 / 2 / np.tan(FOV / 2) * 0.095), rel=0.05)       # 3.8 cm


def test_the_same_seed_and_number_give_the_same_picture():
    d = np.full((200, 320), 3.0)
    a, b, c, e = (cn.disturb(d, FOV, cn.Noise(), s, i) for s, i in ((1, 5), (1, 5), (1, 6), (2, 5)))
    assert (a == b).all() and not (a == c).all() and not (a == e).all()


def test_nearer_than_the_camera_can_measure_there_is_nothing():
    d = np.full((180, 320), 0.34)
    assert (cn.disturb(d, FOV, cn.Noise(near_m=0.35), 1, 1) == 0).all() and (cn.disturb(d, FOV, cn.Noise(holes=0.0), 1, 1) > 0).all()


def test_the_left_edge_is_seen_by_one_lens_only():
    """Data sheet 337029-013, 4.5: the band is baseline / (2 * distance * tan(half the field of view)) of the picture: 5 % at 1 m."""
    for z in (0.5, 1.0, 4.0):
        q = cn.disturb(np.full((180, 320), z), FOV, cn.Noise(holes=0.0, left_band=True), 1, 1) == 0
        assert q[:, :160].all(axis=0).sum() == pytest.approx(320 * 0.095 / (2 * z * np.tan(FOV / 2)), abs=1) and not q[:, 160:].any()


def test_bias_is_one_number_for_the_whole_run():
    n = dataclasses.replace(cn.Noise(), shift_px=0.0, holes=0.0)
    q = [np.unique(np.round(cn.disturb(np.full((20, 20), 2.0), FOV, n, 7, i), 9)) for i in range(3)]
    assert all(len(v) == 1 for v in q) and len({float(v[0]) for v in q}) == 1 and 0 < abs(q[0][0] - 2.0) <= 0.02


def test_edges_and_holes_have_no_measurement_and_far_stays_far():
    d = np.full((200, 320), 1.0)
    d[:, 160:] = np.inf
    q = cn.disturb(d, FOV, cn.Noise(), 1, 1)
    assert 0.005 < (q[:, 20:140] == 0).mean() < 0.05
    d[:, 160:] = 3.0
    q = cn.disturb(d, FOV, cn.Noise(holes=0.0), 1, 1)
    assert 0.3 < (q[:, 159:161] == 0).mean() < 0.7 and (q[:, 20:140] > 0).all()
    assert np.isposinf(cn.disturb(np.full((20, 20), np.inf), FOV, cn.Noise(holes=0.0), 1, 1)).all()
    assert (cn.disturb(np.zeros((20, 20)), FOV, cn.Noise(), 1, 1) == 0).all()
