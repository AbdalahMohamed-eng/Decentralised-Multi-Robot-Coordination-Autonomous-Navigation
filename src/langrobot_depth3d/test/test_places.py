"""Robots that believe in slightly wrong positions: what they saw is laid on top of each other again."""
import numpy as np
import pytest
from langrobot_depth3d import places
from langrobot_depth3d.places import Settings

S = Settings(rounds=8, start_m=0.3, start_deg=1.5)         # nobody is trusted more than the others
RNG = np.random.default_rng(5)


def wall(x0, y0, x1, y1, n=900):
    t, z = RNG.random(n), RNG.random(n) * 2
    return np.column_stack([x0 + t * (x1 - x0), y0 + t * (y1 - y0), z]) + RNG.normal(0, 0.01, (n, 3))


def room():
    """8 x 6 m with a block in it"""
    return np.concatenate([wall(0, 0, 8, 0), wall(8, 0, 8, 6), wall(8, 6, 0, 6), wall(0, 6, 0, 0), wall(3, 2, 5, 2), wall(5, 2, 5, 4), wall(5, 4, 3, 4),
                           wall(3, 4, 3, 2)])


def off_by(p, c):
    return places.move(np.array([c[0], c[1], np.radians(c[2])]), p[:, :2].mean(0), p)


def width(clouds):
    """How far the pieces lie apart: mean distance of their middle points, which are the same in truth."""
    m = np.array([c[:, :2].mean(0) for c in clouds])
    return float(np.linalg.norm(m - m.mean(0), axis=1).mean())


def settled(clouds, robots, s=S):
    fix, centre, used, _ = places.settle([c if isinstance(c, tuple) else (c, np.tile([4.0, 1.0, 0.35], (len(c), 1))) for c in clouds], robots, s)
    clouds = [c[0] if isinstance(c, tuple) else c for c in clouds]
    return [places.move(f, c, p) for f, c, p in zip(fix, centre, clouds, strict=True)], fix, used


def test_pieces_follow_one_robot_and_have_a_limited_length():
    at = [(0.3 * (i // 2), i % 2, 0.35) for i in range(60)]                  # two robots in turn, 9 m each
    got = places.pieces(at, ['ab'[i % 2] for i in range(60)], S)
    assert sorted(i for p in got for i in p) == list(range(60))
    for p in got:
        assert len({i % 2 for i in p}) == 1 and p == sorted(p) and at[p[-1]][0] - at[p[0]][0] <= S.piece_m + 1e-9 and len(p) <= S.piece_pictures


def test_three_robots_that_saw_the_same_room_agree_again():
    clouds = [off_by(room(), c) for c in ((0.0, 0.0, 0.0), (0.25, -0.15, 1.0), (-0.2, 0.2, -1.5))]
    before = width(clouds)
    after, fix, used = settled(clouds, ['a', 'b', 'c'])
    assert used > 0 and before > 0.15 and width(after) < 0.015
    assert np.degrees(np.ptp(fix[:, 2] + np.radians([0.0, 1.0, -1.5]))) < 0.1


def test_nothing_pulls_along_a_plain_wall():
    a, b = wall(0, 0, 6, 0), wall(0, 0, 6, 0) + (0.3, 0.2, 0)
    _, fix, _ = settled([a, b], ['a', 'b'])
    assert abs((fix[1, 1] - fix[0, 1]) + 0.2) < 0.02                       # across the wall: together
    assert np.abs(fix[:, 0]).max() < 0.02                                  # along it: nobody knows, so nothing is changed


def test_the_back_of_a_thin_rack_is_not_its_front():
    """n7_pictures_front5 2026-12-24: front and back of a rack were laid on top of each other, and the two halves of the hall came 0.4 m too close."""
    south = np.concatenate([wall(0, 5.0, 8, 5.0), wall(0, 0, 0, 5)]), np.tile([4.0, 2.0, 0.35], (1800, 1))
    north = np.concatenate([wall(0, 5.4, 8, 5.4), wall(0, 5.4, 0, 10)]), np.tile([4.0, 8.0, 0.35], (1800, 1))
    _, fix, _ = settled([south, north], ['a', 'b'])
    assert np.abs(fix[:, 1]).max() < 0.02


def test_pieces_that_share_nothing_stay_where_they_are():
    _, fix, used = settled([room(), room() + (50, 0, 0)], ['a', 'b'])
    assert used == 0 and np.abs(fix).max() < 1e-9


def test_the_next_piece_of_the_same_robot_comes_along():
    """Piece 2 of robot b saw only a floor: it moves with piece 1."""
    floor = np.column_stack([RNG.random((500, 2)) * 2 + (3, 7), np.zeros(500)])
    clouds = [room(), off_by(room(), (0.3, 0.0, 0.0)), floor]
    _, fix, _ = settled(clouds, ['a', 'b', 'b'])
    assert fix[2, 0] == pytest.approx(fix[1, 0], abs=0.03) and fix[1, 0] - fix[0, 0] == pytest.approx(-0.3, abs=0.02)


def test_the_place_at_the_start_is_trusted_most():
    """Robot a drove and drifted by 0.3 m; robot b stands where it was put. a comes to b."""
    clouds = [room() + (40, 0, 0), off_by(room(), (0.3, 0, 0)), room()]
    s = Settings(rounds=8, step_m=1.0, step_deg=5.0)
    _, fix, _ = settled(clouds, ['a', 'a', 'b'], s)
    assert fix[1, 0] == pytest.approx(-0.3, abs=0.03) and abs(fix[2, 0]) < 0.02


def test_shift_and_turn_of_a_whole_hall_are_told_apart_from_its_shape():
    true = [np.eye(4) for _ in range(6)]
    for i, p in enumerate(true):
        p[:3, 3] = (i, (i % 2) * 3, 0.35)
    moved = [places.move_pose(np.array([0.5, -0.2, 0.1]), np.array([2.0, 1.0]), p) for p in true]
    fix, centre = places.common(moved, true)
    assert places.error(moved, true)['position_m'] > 0.4
    assert places.error([places.move_pose(fix, centre, p) for p in moved], true) == {'position_m': 0.0, 'heading_deg': 0.0}


def test_an_empty_piece_does_no_harm():
    after, fix, _ = settled([room(), np.empty((0, 3)), off_by(room(), (0.2, 0, 0))], ['a', 'b', 'c'])
    assert np.isfinite(fix).all() and len(after[1]) == 0


def test_a_pose_moves_like_the_points_seen_from_it():
    pose = np.eye(4)
    pose[:3, 3] = (1.0, 2.0, 0.35)
    c, centre = np.array([0.2, -0.1, 0.3]), np.array([4.0, 4.0])
    seen = np.array([[0.5, 0.2, 2.0], [0.0, 0.0, 1.0]])
    world = seen @ pose[:3, :3].T + pose[:3, 3]
    new = places.move_pose(c, centre, pose)
    assert np.allclose(seen @ new[:3, :3].T + new[:3, 3], places.move(c, centre, world))


def seen_with(error, eye, place=(0.0, 0.0, 0.0), n=700):
    """The outer walls of the room as a camera at eye measures them that sees every distance wrong by the share error; the robot believes to be off by place."""
    p = np.concatenate([wall(0, 0, 8, 0, n), wall(8, 0, 8, 6, n), wall(8, 6, 0, 6, n), wall(0, 6, 0, 0, n)])
    e = np.array([*eye, 0.35])
    p, e = e + (p - e) * (1 + error), np.tile(e, (len(p), 1))
    c = np.array([place[0], place[1], np.radians(place[2])])
    middle = p[:, :2].mean(0)
    return places.move(c, middle, p), places.move(c, middle, e)


ERRORS = {'a': 0.01, 'b': -0.008, 'c': 0.001}
EYES = [(1.5, 1.5), (6.0, 1.5), (6.5, 4.5), (2.0, 4.0)]


@pytest.mark.parametrize('share, finds', [(0.01, True), (0.0, False)])
def test_a_camera_that_measures_too_long_is_found_and_does_not_move_its_robot(share, finds):
    """n7_pictures_real2, 2026-12-24: with the errors of a real camera (at most 1 %) the places of a whole hall became worse, 0.09 to 0.14 m."""
    robots = [r for r in ERRORS for _ in EYES]
    clouds = [seen_with(ERRORS[r], EYES[i]) for r in ERRORS for i in range(len(EYES))]              # the robots stand where they believe
    fix, _, _, factor = places.settle(clouds, robots, Settings(rounds=8, pair_weight=10.0, camera_share=share))
    mean = np.mean(list(ERRORS.values()))
    if finds:
        for r, k in zip(robots, factor, strict=True):
            assert k - 1 == pytest.approx(mean - ERRORS[r], abs=0.0015)
        assert np.hypot(fix[:, 0], fix[:, 1]).mean() < 0.012
    else:
        assert (factor == 1.0).all()


def test_an_error_that_all_cameras_share_is_left_alone():
    """The pictures do not show it: the hall would only become smaller, and nobody would know."""
    clouds = [seen_with(0.01, e) for _ in 'abc' for e in EYES]
    _, _, _, factor = places.settle(clouds, [r for r in 'abc' for _ in EYES], Settings(rounds=8, pair_weight=10.0, camera_share=0.01))
    assert factor.mean() == pytest.approx(1.0, abs=1e-6) and np.ptp(factor) < 0.002


def test_wrong_places_and_wrong_cameras_together():
    robots, off = [r for r in ERRORS for _ in EYES], [(0.0, 0.0, 0.0), (0.1, -0.08, 0.6), (-0.12, 0.05, -0.5)]
    clouds = [seen_with(ERRORS[r], e, off[k]) for k, r in enumerate(ERRORS) for e in EYES]
    fix, centre, _, _ = places.settle(clouds, robots, Settings(rounds=8, pair_weight=10.0, camera_share=0.01, start_m=0.3, start_deg=1.5))
    middle = [np.array([places.move(f, c, eye[:1])[0, :2] - EYES[i % 4]]) for i, (f, c, (_, eye)) in enumerate(zip(fix, centre, clouds, strict=True))]
    left = np.concatenate(middle)
    before = np.concatenate([eye[:1, :2] - EYES[i % 4] for i, (_, eye) in enumerate(clouds)])
    assert np.hypot(*(before - before.mean(0)).T).mean() > 0.06 and np.hypot(*(left - left.mean(0)).T).mean() < 0.02
