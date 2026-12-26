"""Which photos are enough (choose.py), without a run: a wall 4 m high and 12 m long, photographed in passing."""
import json
import math

import numpy as np
import pytest
import yaml
from langrobot_depth3d import choose, cloud, convert, recording
from langrobot_mapscale import pictures
from test_convert import fine, reports, run  # noqa: F401 (run is a fixture)

CAM = pictures.intrinsics(160, 100, 1.5184)
FAR = cloud.Settings(far_m=7.0, low_far_m=5.0, high_m=2.0)
S = choose.Settings(step_px=1, min_points=3)
UP15 = pictures.mount(0.0, 0.0, 0.35, 0.0, 15.0)


def wall(x, away, high=4.0):
    """Photo of the wall y = 0 .. 12 at x = 0, from the place (away, x), looking at it with the camera of the robots (0.35 m high, 15 deg up)."""
    m = pictures.planar_matrix(away, x, math.pi, UP15)
    v, u = np.mgrid[0:CAM['h'], 0:CAM['w']]
    ray = np.stack([(u + 0.5 - CAM['cx']) / CAM['fl_x'], (v + 0.5 - CAM['cy']) / CAM['fl_y'], np.ones(u.shape)], -1) @ m[:3, :3].T
    with np.errstate(divide='ignore', invalid='ignore'):
        d = np.where(ray[..., 0] < 0, -away / ray[..., 0], 0.0)
    y, z = x + d * ray[..., 1], 0.35 + d * ray[..., 2]
    return cloud.View(lambda: np.where((y > 0) & (y < 12) & (z > 0) & (z < high), d, 0.0), None, m, 'robot1')


def shown(views):
    return [choose.surfaces(v, CAM, S, FAR) for v in views]


def test_a_few_photos_show_what_all_showed():
    every = shown([wall(x, 2.5) for x in np.arange(1.0, 11.0, 0.3)])
    kept = choose.smallest(every, S)
    n = np.unique(np.concatenate(every), return_counts=True)
    lost = np.setdiff1d(n[0][n[1] >= S.min_photos], np.concatenate([every[i] for i in kept]))
    assert len(kept) <= len(every) / 3 and len(lost) < 0.03 * len(n[0])
    assert max(len(np.intersect1d(q, lost)) for q in every) < S.min_gain, 'no photo is left that would add a surface of that size'


def test_the_upper_part_of_a_wall_brings_photos_from_farther_away():
    """n7_fact_dc3 (Gazebo 2026-12-26): 85 % of the walls between 3.5 and 5 m were found. The 2D map said that they had their photos, from too near."""
    near, far = [wall(x, 1.5) for x in np.arange(1.0, 11.0, 0.3)], [wall(x, 5.0) for x in np.arange(1.0, 11.0, 0.3)]
    kept = choose.smallest(shown(near + far), S)
    top = np.floor(3.6 / S.cube_m) + choose.OFFSET
    assert any(i >= len(near) for i in kept)
    have = np.unique(np.concatenate([shown(near + far)[i] for i in kept])) % choose.BASE
    assert (have >= top).sum() >= 0.9 * 12 / S.cube_m


def test_a_piece_of_floor_that_robots_saw_in_passing_is_not_lost():
    """n7_fact_dc3: about 1 m2 of floor had no photo; robot7 had shown 70 % of it at 34 s and its photo was not kept."""
    wide, small = np.arange(100), np.arange(200, 216)
    assert 3 in choose.smallest([wide, wide, wide, np.append(small, 0), small[:9], small], S)


def test_what_only_one_photo_shows_may_be_an_error_of_the_depth():
    good, wrong = np.arange(50), np.arange(500, 550)
    assert choose.smallest([good, good, wrong], S) == [0]
    assert choose.smallest([], S) == choose.smallest([wrong], S) == []


def test_far_floor_does_not_count():
    """The cloud does not use it either (cloud.without_far_floor)."""
    low = np.concatenate(shown([wall(6.0, 6.0)])) % choose.BASE - choose.OFFSET
    assert len(low) and low.min() * S.cube_m >= FAR.high_m - S.cube_m


def test_the_converter_chooses_when_every_photo_was_kept(run, tmp_path):  # noqa: F811
    config, _ = fine(tmp_path)
    values = yaml.safe_load(config.read_text())
    values['choose']['step_px'] = 1
    config.write_text(yaml.safe_dump(values))
    camera = run / 'pictures' / 'camera.json'
    assert not recording.kept_all(str(run / 'pictures')), 'a run before the choice existed: nothing says that every photo was kept'
    assert convert.main([str(run), '--source', 'sensor', '--config', str(config), '--places', 'believed']) == 0
    camera.write_text(json.dumps(dict(json.loads(camera.read_text()), save_rule='all')))
    assert convert.main([str(run), '--source', 'sensor', '--config', str(config), '--places', 'true']) == 0
    old, new = sorted(reports(run), key=lambda r: r['choice'] is not None)
    assert old['pictures'] == old['pictures_taken'] == 8 and old['choice'] is None
    assert 0 < new['pictures'] < new['pictures_taken'] == 8 and new['left_out_without_depth'] == 0 and new['choice']['min_photos'] == 2
    names = next(d / 'photos.txt' for d in (run / 'hall_3d').iterdir() if 'true' in d.name).read_text().split()
    assert len(names) == new['pictures'] and set(names) < {f'robot1/front/{i:06d}' for i in range(1, 9)}
    assert new['compared_with_the_true_hall'], 'measured against what all photos show'


def test_a_choice_needs_the_measured_depth(run, capsys):  # noqa: F811
    (run / 'pictures' / 'robot1' / 'front' / 'depth' / '000003.png').unlink()
    assert convert.main([str(run), '--photos', 'chosen', '--places', 'believed']) == 2 and 'measured depth' in capsys.readouterr().err


@pytest.mark.parametrize('name', ['cube_m', 'step_px', 'min_points', 'min_photos', 'min_gain'])
def test_every_value_of_the_choice_is_in_the_config(name):
    with open(convert.CONFIG) as fh:
        assert name in yaml.safe_load(fh)['choose']
