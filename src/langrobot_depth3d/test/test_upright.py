"""Distances of the network corrected with the 2D map (upright.py): a made-up hall with a wall and a box."""
import cv2
import numpy as np
import pytest
from langrobot_depth3d import upright
from langrobot_mapscale import pictures
from test_cloud import CAM

WIDE = 0.9                           # share of the pixels nearer than 5 m that must keep a distance
POSE = pictures.planar_matrix(1.0, 3.0, 0.0, pictures.mount(0.0, 0.0, 0.35, 0.0, 15.0))
WALL_X, BOX_X = 5.0, 3.5


def hall():
    """6 m along x, 12 m along y: a wall at x = 5, a box from x = 3.5 on, y 2.7 to 3.3 (0.8 m high in the pictures)."""
    m = np.zeros((240, 120), bool)
    m[:, 100:102] = True
    m[114:126, 70:80] = True
    return upright.Map(m, 0.05, 0.0, -3.0)


def exact(box=True):
    """Depth of the picture, and what every pixel shows."""
    ray, eye = upright.rays(CAM, POSE), POSE[:3, 3]
    floor = upright.floor_of(ray, eye[2])
    with np.errstate(divide='ignore'):
        wall, front = ((x - eye[0]) / ray[..., 0] for x in (WALL_X, BOX_X))
    hit = eye + front[..., None] * ray
    on_box = box & (np.abs(hit[..., 1] - 3.0) < 0.3) & (hit[..., 2] < 0.8)
    d = np.where(on_box, front, wall)
    is_floor = (floor > 0) & (floor < d)
    return np.where(is_floor, floor, d), is_floor


def test_things_that_were_guessed_too_far_come_to_their_place_on_the_map():
    true, is_floor = exact()
    guess = np.where(is_floor, 1.03 * true, 1.03 * 1.15 * true)                          # as the network does: the floor well, things 15 % too far
    got = upright.correct(guess, CAM, POSE, hall())
    near = (true < 5.0) & (got > 0)
    assert near[true < 5.0].mean() > WIDE
    assert np.median(np.abs(got / true - 1)[near & ~is_floor]) < 0.02 and np.median(np.abs(got / true - 1)[near & is_floor]) < 0.01
    assert np.median(np.abs(guess / true - 1)[near & ~is_floor]) > 0.15


def test_what_is_not_on_the_map_gets_no_distance():
    true, is_floor = exact()
    empty = upright.Map(np.zeros((120, 120), bool), 0.05, 0.0, 0.0)
    got = upright.correct(true, CAM, POSE, empty)
    high = POSE[2, 3] + upright.rays(CAM, POSE)[..., 2] * true > 0.1                     # the lowest 6 cm count as floor
    assert not got[high].any() and got[is_floor].all()


def test_the_map_is_read_with_its_lowest_row_last(tmp_path):
    img = np.full((4, 6), 254, np.uint8)
    img[3, 1], img[0, 0] = 0, 205                                                        # occupied at the bottom left; unknown is not occupied
    cv2.imwrite(str(tmp_path / 'm.pgm'), img)
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [-9, -8, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    m = upright.read(str(tmp_path / 'm.yaml'))
    assert (m.res, m.x0, m.y0) == (0.05, -9.0, -8.0) and np.argwhere(m.occupied).tolist() == [[0, 1]]
    (tmp_path / 'm.pgm').unlink()
    with pytest.raises(FileNotFoundError):
        upright.read(str(tmp_path / 'm.yaml'))
