"""Joining depth pictures into a cloud: a made-up hall with a wall and a box, seen from known places."""
import dataclasses

import numpy as np
import pytest
from langrobot_depth3d import cloud
from langrobot_mapscale import pictures

CAM = {'w': 160, 'h': 100, 'fl_x': 84.3, 'fl_y': 84.3, 'cx': 80.0, 'cy': 50.0}
S = cloud.Settings(step_px=1, min_points=1)


def camera(x, y, yaw=0.0):
    """Camera 0.35 m above the floor, looking along yaw."""
    return pictures.planar_matrix(x, y, yaw, pictures.mount(0.0, 0.0, 0.35, 0.0, 0.0))


def view(pose, wall=4.0, box=2.0):
    """Exact depth of a wall at x = wall and of a box in front of it at x = box, 0.6 m wide round y = 0, 0.6 m high; no floor."""
    c, r = np.meshgrid(np.arange(CAM['w']) + 0.5, np.arange(CAM['h']) + 0.5)
    ray = np.stack([(c - CAM['cx']) / CAM['fl_x'], (r - CAM['cy']) / CAM['fl_y'], np.ones_like(c)], -1) @ pose[:3, :3].T
    with np.errstate(divide='ignore', invalid='ignore'):
        far, near = (np.where(ray[..., 0] > 1e-6, (x - pose[0, 3]) / ray[..., 0], np.inf) for x in (wall, box))
        hit = pose[:3, 3] + near[..., None] * ray
    on_box = (np.abs(hit[..., 1]) < 0.3) & (hit[..., 2] > 0) & (hit[..., 2] < 0.6) & (near > 0)
    d = np.where(on_box, near, far)
    return np.where(np.isfinite(d), d, 0.0)


PLACES = [camera(x, y) for x in (0.0, 0.3) for y in (-0.6, -0.2, 0.2, 0.6)]
GREY = np.full((CAM['h'], CAM['w'], 3), 120, np.uint8)


def fused(depths, s=S):
    return cloud.fuse(views(depths), np.ones(len(depths)), CAM, s)


def views(depths):
    return [cloud.View(lambda d=d: d, lambda: GREY, m) for d, m in zip(depths, PLACES, strict=True)]


def test_exact_pictures_give_the_wall_and_the_box():
    p, c = fused([view(m) for m in PLACES])
    assert np.minimum(np.abs(p[:, 0] - 4.0), np.abs(p[:, 0] - 2.0)).max() < 0.03
    assert (np.abs(p[:, 0] - 2.0) < 0.03).sum() > 50 and (np.abs(p[:, 0] - 4.0) < 0.03).sum() > 500
    assert (c == 120).all()


def test_adding_one_by_one_is_the_same_as_the_mean_of_all_points():
    d = [view(m) for m in PLACES[:3]]
    f = cloud.Fusion(S)
    every = []
    for q, m in zip(d, PLACES[:3], strict=True):
        f.add(q, GREY, CAM, m)
        every.append(pictures.back_project(cloud.clean(q, S), CAM, m, S.step_px)[0])
    every = np.concatenate(every)
    key = np.floor(every / S.cube_m).astype(int)
    k = key[0]
    mean = every[(key == k).all(1)].mean(0)
    assert np.abs(f.cloud()[0] - mean).sum(1).min() < 1e-6
    assert f.sums[:, 6].sum() == len(every)


def test_negative_places_do_not_share_a_cube():
    f = cloud.Fusion(S)
    k = f._key(np.array([[-0.01, 0.0, 0.0], [0.01, 0.0, 0.0], [0.0, -0.01, 0.0], [0.0, 0.0, -0.01], [30.0, 20.0, 5.0], [-30.0, -20.0, -5.0]]))
    assert len(set(k.tolist())) == 6


def test_an_object_that_other_pictures_look_through_is_removed():
    good = [view(m) for m in PLACES]
    wrong = good[0].copy()
    wrong[40:60, 100:120] = 1.5                       # one picture claims something in the air
    p, c = fused([wrong] + good[1:])
    ghost = np.abs(p[:, 0] - 1.5) < 0.1
    assert ghost.sum() > 5
    q, _ = cloud.check(p, c, views([wrong] + good[1:]), np.ones(8), CAM, dataclasses.replace(S, min_agree=2))
    assert not (np.abs(q[:, 0] - 1.5) < 0.1).any()
    assert len(q) > 0.9 * (~ghost).sum()


def test_what_is_hidden_behind_the_box_does_not_count_as_looked_through():
    p = np.array([[4.0, 0.0, 0.35], [2.0, 0.0, 0.35], [1.0, 0.0, 0.35]])      # wall behind the box, front of the box, air
    agree, through = cloud.votes(p, [cloud.View(lambda: view(camera(0.0, 0.0)), lambda: GREY, camera(0.0, 0.0))], [1.0], CAM, S)
    assert agree.tolist() == [0, 1, 0] and through.tolist() == [0, 0, 1]


def test_what_only_one_picture_sees_is_kept_unless_another_looks_through_it():
    """Robots are not sent for a second picture of a wall any more (2026-12-25): with min_agree 2 alone such a wall would be missing in the model."""
    p, colour = np.array([[2.0, 0.0, 0.35], [1.0, 0.0, 0.35]]), np.zeros((2, 3), np.uint8)               # front of the box; air in front of it
    one = [cloud.View(lambda: view(camera(0.0, 0.0)), lambda: GREY, camera(0.0, 0.0))]
    s = dataclasses.replace(S, min_agree=2, max_through=0.5)
    assert len(cloud.check(p, colour, one, [1.0], CAM, s)[0]) == 0
    assert cloud.check(p, colour, one, [1.0], CAM, dataclasses.replace(s, lone=True))[0].tolist() == [p[0].tolist()]
    ghost = cloud.View(lambda: np.full((CAM['h'], CAM['w']), 1.0), lambda: GREY, camera(0.0, 0.0))        # one wrong picture sees something at 1 m
    kept = cloud.check(p, colour, [*one, ghost], [1.0, 1.0], CAM, dataclasses.replace(s, lone=True))[0]
    assert p[1].tolist() not in kept.tolist(), 'the other picture looks through it'


@pytest.mark.parametrize('bad', [np.nan, np.inf, 0.0, 0.1, 9.0])
def test_pixels_without_a_usable_distance_are_left_out(bad):
    d = np.full((CAM['h'], CAM['w']), bad)
    assert not cloud.clean(d, S).any()
    f = cloud.Fusion(S)
    f.add(d, GREY, CAM, PLACES[0])
    assert len(f.cloud()[0]) == 0


def test_compare_tells_correct_from_complete():
    truth = np.stack(np.meshgrid(np.arange(0, 2, 0.05), np.arange(0, 1, 0.05), [0.0]), -1).reshape(-1, 3)
    half = cloud.compare(truth[truth[:, 0] < 1.0], truth)
    assert half['right_within_5_cm_pct'] == 100.0 and 45 < half['found_within_5_cm_pct'] < 60
    assert cloud.compare(np.empty((0, 3)), truth) == {'points': 0}


def test_ply_comes_back_unchanged(tmp_path):
    p, c = np.random.default_rng(1).normal(size=(50, 3)).astype(np.float32), np.random.default_rng(2).integers(0, 256, (50, 3)).astype(np.uint8)
    cloud.write_ply(str(tmp_path / 'a.ply'), p, c)
    q, d = cloud.read_ply(str(tmp_path / 'a.ply'))
    assert np.allclose(p, q) and (c == d).all()


WRONG = np.array([1.06, 0.95, 1.0, 1.08, 0.93, 1.0, 1.04, 0.97])      # what a network does: every picture a few percent off


def test_pictures_that_disagree_are_brought_together():
    exact = [view(m) for m in PLACES]
    off = [d * k for d, k in zip(exact, WRONG, strict=True)]
    s = dataclasses.replace(S, align_rounds=4)
    k = cloud.align(views(off), CAM, s)
    left = WRONG * k
    assert np.ptp(np.log(left)) < 0.35 * np.ptp(np.log(WRONG))
    truth, _ = fused(exact)
    plain, better = cloud.compare(fused(off)[0], truth), cloud.compare(cloud.hall(views(off), CAM, s)[0] / np.median(left), truth)
    assert better['f_score_10_cm_pct'] > plain['f_score_10_cm_pct'] + 5


def test_a_picture_that_shares_nothing_with_the_others_keeps_its_factor():
    v = views([view(m) for m in PLACES])
    alone = cloud.View(lambda: np.full((CAM['h'], CAM['w']), 1.0), lambda: GREY, camera(50.0, 50.0))
    k = cloud.align([*v, alone], CAM, dataclasses.replace(S, align_rounds=2, align_points=10 ** 6))
    assert (k == 1.0).all()


def test_the_result_does_not_depend_on_how_many_points_wait(monkeypatch):
    whole = fused([view(m) for m in PLACES])
    monkeypatch.setattr(cloud, 'TOGETHER', 1)
    single = fused([view(m) for m in PLACES])
    assert np.allclose(whole[0], single[0]) and (whole[1] == single[1]).all()


def floor(step_at=None, step_m=0.0, noise=0.0):
    """What a camera 0.35 m above it, 15 degrees up, sees of the floor; from step_at [m] on the floor is step_m higher."""
    pose = pictures.planar_matrix(0.0, 0.0, 0.0, pictures.mount(0.0, 0.0, 0.35, 0.0, -np.radians(15.0)))
    c, r = np.meshgrid(np.arange(CAM_BIG['w']) + 0.5, np.arange(CAM_BIG['h']) + 0.5)
    ray = np.stack([(c - CAM_BIG['cx']) / CAM_BIG['fl_x'], (r - CAM_BIG['cy']) / CAM_BIG['fl_y'], np.ones_like(c)], -1) @ pose[:3, :3].T
    down = np.where(ray[..., 2] < -1e-3, -ray[..., 2], np.nan)
    d = 0.35 / down
    if step_at is not None:
        high = (0.35 - step_m) / down
        front = step_at / ray[..., 0]
        d = np.where(high * ray[..., 0] >= step_at, high, np.where(d * ray[..., 0] >= step_at, front, d))
    d = np.where(d < 20.0, d, 0.0)
    return np.nan_to_num(d) * (1 + noise * np.random.default_rng(1).standard_normal(d.shape)), pose


CAM_BIG = {'w': 640, 'h': 400, 'fl_x': 337.2, 'fl_y': 337.2, 'cx': 320.0, 'cy': 200.0}
FEW = cloud.Settings(step_px=2, min_points=1, fill_m=0.5)


def holes(p, x0=3.0, x1=4.4):
    """Share of the 5 cm squares of the floor straight ahead without a point."""
    k = p[(p[:, 0] > x0) & (p[:, 0] < x1) & (np.abs(p[:, 1]) < 1.0) & (np.abs(p[:, 2]) < 0.05)]
    full = {(int(a), int(b)) for a, b in np.floor(k[:, :2] / 0.05)}
    return 1 - len(full) / (round((x1 - x0) / 0.05) * 40)


def test_no_gaps_between_the_rows_of_a_picture_that_looks_along_the_floor():
    """n7_fast3 2026-12-25: 51 cells of floor, seen from 3.5 to 5 m only, had 6 points instead of 25."""
    d, pose = floor()
    f = {m: cloud.Fusion(dataclasses.replace(FEW, fill_m=m)) for m in (0.0, 0.5)}
    for q in f.values():
        q.add(d, np.zeros((400, 640, 3), np.uint8), CAM_BIG, pose)
    assert holes(f[0.0].cloud()[0]) > 0.6 and holes(f[0.5].cloud()[0]) < 0.05
    assert np.abs(f[0.5].cloud()[0][:, 2]).max() < 1e-6


def test_nothing_is_filled_in_across_an_edge():
    """A box 0.2 m high from 2.5 m on: points lie on the floor, on its front or on its top, never in the air."""
    d, pose = floor(step_at=2.5, step_m=0.2)
    p, r, c = cloud.between_rows(d, CAM_BIG, pose, FEW)
    assert len(p) > 1000 and (r < 400).all() and (c < 640).all()
    off = np.where(p[:, 0] < 2.5, np.abs(p[:, 2]), np.abs(p[:, 2] - 0.2))
    assert (np.minimum(off, np.abs(p[:, 0] - 2.5)) < 0.02).all()


def test_a_measured_middle_row_must_confirm_the_surface():
    d, pose = floor()
    d[1::2] *= 1.3
    assert len(cloud.between_rows(d, CAM_BIG, pose, FEW)[0]) == 0


def test_a_high_wall_is_taken_from_farther_away_than_the_floor():
    """n7_ware2 2026-12-25: 99 % of the walls up to 3 m were in the model and 33 % above 3.5 m, although the pictures show them: all beyond 5 m was dropped."""
    s = dataclasses.replace(S, far_m=7.0, low_far_m=5.0, high_m=2.0)
    seen = [cloud.View(lambda m=m: view(m, wall=6.0, box=6.0), lambda: GREY, m) for m in PLACES[:4]]
    heights = [cloud.hall(seen, CAM, q)[0] for q in (dataclasses.replace(s, far_m=5.0), s, dataclasses.replace(s, low_far_m=0.0))]
    assert len(heights[0]) == 0
    assert heights[1][:, 2].min() > 1.9 and heights[1][:, 2].max() > 3.0
    assert heights[2][:, 2].min() < 0.5, 'without the limit everything up to far_m'
