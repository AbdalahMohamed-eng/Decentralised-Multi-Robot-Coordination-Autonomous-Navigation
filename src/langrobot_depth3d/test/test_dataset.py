"""Pictures with known depth for training and judging. No PyTorch: the training itself is only tried by hand (README)."""
import json
import random

import cv2
import numpy as np
import pytest
from langrobot_depth3d import dataset, train
from test_cloud import CAM, PLACES, view
from test_convert import run  # noqa: F401  (a made-up run with 8 pictures)


def names(examples):
    return [e.name for e in examples]


def test_the_lists_of_the_data_set_are_kept_apart(run):  # noqa: F811
    top = run / 'pictures'
    every = [f'robot1/front/color/{i + 1:06d}.jpg' for i in range(len(PLACES))]      # as pictures_dataset.py writes them
    lists = {'train': every[:4], 'val': every[4:5], 'test': every[6:]}          # the sixth is in no list
    (top / 'split.json').write_text(json.dumps(dict(lists, not_used=every[5:6])))
    got = dataset.read(str(top))
    assert {k: names(v) for k, v in got.items()} == {k: [n.replace('color/', '')[:-4] for n in v] for k, v in lists.items()}


def test_other_robots_and_far_pixels_do_not_count(run):  # noqa: F811
    top = run / 'pictures'
    t = json.loads((top / 'transforms.json').read_text())
    mask = np.full((CAM['h'], CAM['w']), 255, np.uint8)
    mask[:, :60] = 0
    cv2.imwrite(str(top / 'mask.png'), mask)
    for f in t['frames']:
        f['mask_path'] = 'mask.png'
    (top / 'transforms.json').write_text(json.dumps(t))
    (top / 'split.json').write_text(json.dumps({'train': ['robot1/front/color/000001.jpg'], 'val': [], 'test': []}))
    d = dataset.read(str(top))['train'][0].depth(3.0)
    whole = view(PLACES[0])
    assert (d[:, :60] == 0).all() and d.max() <= 3.0
    assert ((d[:, 60:] > 0) == ((whole[:, 60:] > 0.05) & (whole[:, 60:] <= 3.0))).mean() > 0.99


def test_a_real_robot_has_no_lists_and_gets_no_test(run):  # noqa: F811
    got = dataset.read(str(run / 'pictures'))
    assert got['test'] == [] and len(got['val']) == 1 and len(got['train']) == len(PLACES) - 1
    assert not set(names(got['val'])) & set(names(got['train']))


def test_changed_pictures_keep_their_shape_and_repeat_with_the_seed():
    rgb = np.random.default_rng(0).integers(0, 255, (40, 60, 3), np.uint8)
    a, b = (dataset.vary(rgb, random.Random(3)) for _ in range(2))
    assert a.shape == rgb.shape and a.dtype == np.uint8 and (a == b).all() and (a != dataset.vary(rgb, random.Random(4))).any()


def test_errors_of_a_guess_ten_percent_too_far():
    d = np.full((40, 40), 2.0, np.float32)
    d[0] = 0                                                     # not measured: must not count
    e = dataset.errors(d * 1.1 + (d == 0) * 50, d)
    assert e['abs_rel'] == pytest.approx(0.1, abs=1e-4) and e['rmse_m'] == pytest.approx(0.2, abs=1e-3)
    assert e['within_25_pct'] == 1 and e['scale'] == pytest.approx(1.1, abs=1e-4)
    assert dataset.errors(d[:5], d[:5]) is None                  # too few pixels to say anything
    with pytest.raises(ValueError):
        dataset.mean([None])


def test_picture_and_depth_are_mirrored_together(run):  # noqa: F811
    e = dataset.read(str(run / 'pictures'))['train'][0]
    size = (112, 70)
    plain = train.sample(e, size, 10.0, None)[1]
    seen = {bool((train.sample(e, size, 10.0, random.Random(i))[1] == plain).all()) for i in range(12)}
    assert seen == {True, False}
    x, d = train.sample(e, size, 10.0, random.Random(0))
    assert x.shape == (3, 70, 112) and d.shape == (70, 112) and d.flags['C_CONTIGUOUS']


def test_learning_rate_rises_then_falls():
    assert train.plan(0, 2, 0) == pytest.approx(0.01) and train.plan(0, 2, 200) == pytest.approx(1)
    assert train.plan(1, 2, 200) == pytest.approx(0.525) and train.plan(5, 2, 200) == pytest.approx(0.05)


def test_nothing_is_overwritten(tmp_path, run):  # noqa: F811
    old = tmp_path / 'weights.pt'
    old.write_bytes(b'x')
    with pytest.raises(SystemExit):
        train.main([str(run), '--hours', '1', '--out', str(old)])
    assert old.read_bytes() == b'x'
