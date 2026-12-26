"""Regression tests for the time losses found in the sector_division runs of 2026-12-21 (docs/TEST_RESULTS.md 5p-5s):
transit claims, parking places in the route reservation, robots held next to a parked teammate, make-way goals without a
path. No ROS."""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))

import alloc  # noqa: E402
import interrobot as ir  # noqa: E402
import sector_division as sd  # noqa: E402
from langrobot_formation.frontiers import Frontier, OccGrid  # noqa: E402


def line(x0, y0, x1, y1):
    n = max(2, int(math.dist((x0, y0), (x1, y1)) / 0.1))
    return ir.sample_path([(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)])


def room(w=20.0, h=10.0, res=0.1):
    data = np.zeros((int(h / res), int(w / res)), np.int8)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
    return alloc.extract(OccGrid.from_msg_data(data.ravel().tolist(), data.shape[1], data.shape[0], res, 0.0, 0.0),
                         alloc.explore_params())


def test_transit_claim_does_not_close_the_neighbours_frontiers():
    """r4: robot7's visit goal (18.58, 0.23) hid the leader's frontier (19.7, 1.7), 1.85 m away, for 44 s."""
    reg = alloc.ClaimRegistry(radius=3.0)
    reg.grant('robot7', (18.58, 0.23), (18.58, 0.23, 0.0), 0.0, exclusive=False, radius=alloc.TRANSIT_RADIUS)
    assert reg.owner_near((19.7, 1.7), ignore='robot1') is None
    assert reg.grant('robot1', (19.7, 1.7), (17.8, 1.7, 0.0), 0.0) is not None
    assert reg.owner_near((18.6, 1.0), ignore='robot1') == 'robot7'       # the parking place itself stays free


def test_frontier_claims_keep_the_full_radius():
    reg = alloc.ClaimRegistry(radius=3.0)
    reg.grant('robot2', (5.0, 5.0), (4.0, 5.0, 0.0), 0.0)
    assert reg.owner_near((7.5, 5.0), ignore='robot1') == 'robot2'


def test_route_may_not_end_on_a_corridor_that_is_still_to_be_driven():
    """r4: robot2 was sent to park at (11.9, 1.7) while robot7 was 14 m away on a route through it."""
    book = ir.ReservationBook()
    poses = {'robot7': (-4.0, 1.7, 0.0), 'robot2': (10.9, 4.0, 0.0)}
    assert book.conflict('robot7', line(-4.0, 1.7, 18.0, 1.7), 0.0, poses) is None
    book.grant('robot7', 1, line(-4.0, 1.7, 18.0, 1.7), 0.0)
    c = book.conflict('robot2', line(10.9, 4.0, 11.9, 1.7), 0.0, poses)
    assert c is not None and c['with'] == 'robot7' and c['kind'] == 'route'
    assert book.conflict('robot2', line(10.9, 4.0, 11.9, 6.0), 0.0, poses) is None      # away from the corridor


def test_route_may_not_pass_a_place_where_a_teammate_will_be_parked():
    book = ir.ReservationBook()
    poses = {'robot7': (-4.0, 1.7, 0.0), 'robot2': (10.9, 4.0, 0.0)}
    book.grant('robot2', 1, line(10.9, 4.0, 11.9, 1.7), 0.0)
    assert book.conflict('robot7', line(-4.0, 1.7, 18.0, 1.7), 0.0, poses)['with'] == 'robot2'


def test_parked_robot_keeps_more_than_the_guard_distance():
    book = ir.ReservationBook()
    assert ir.R_PARK >= ir.D_HARD + 0.2
    poses = {'a': (0.0, 0.0, 0.0), 'b': (5.0, 0.8, 0.0)}
    assert book.conflict('a', line(0.0, 0.0, 10.0, 0.0), 0.0, poses)['kind'] == 'parked'
    poses['b'] = (5.0, 0.95, 0.0)
    assert book.conflict('a', line(0.0, 0.0, 10.0, 0.0), 0.0, poses) is None


def test_robot_that_starts_close_to_a_parked_one_may_leave():
    """The 0.8 m column: the robot in front leaves forward with a teammate 0.8 m behind it."""
    book = ir.ReservationBook()
    poses = {'a': (0.0, 0.0, 0.0), 'b': (0.0, 0.8, 0.0)}
    assert book.conflict('a', line(0.0, 0.0, 6.0, 0.0), 0.0, poses) is None


def test_teammate_ahead_only_near_and_not_behind():
    pose = (0.0, 0.0, 0.0)
    assert ir.teammate_ahead(pose, {'b': (0.9, 0.3), 'c': (1.2, 0.0)}, 1.3) == ('b', (0.9, 0.3))
    assert ir.teammate_ahead(pose, {'b': (-0.9, 0.0)}, 1.3) is None
    assert ir.teammate_ahead(pose, {'b': (2.0, 0.0)}, 1.3) is None
    assert ir.teammate_ahead(None, {'b': (0.5, 0.0)}, 1.3) is None


@pytest.mark.parametrize('reason, at', [
    ('parked conflict with robot2 at [10.51, 0.05] (dt None s)', (10.51, 0.05)),
    ('parked conflict with robot2 at [-6.73, -0.37] (held next to it)', (-6.73, -0.37)),
    ('parked conflict with robot2', None), ('no Nav2 path', None), (None, None)])
def test_conflict_point(reason, at):
    assert sd.conflict_point(reason) == at


def test_make_way_goal_is_reachable_and_off_the_route():
    fm, xp = room(), alloc.explore_params()
    route = [(2.0, 5.0), (18.0, 5.0)]
    x, y, _ = alloc.make_way_goal(fm, (10.0, 5.2, 0.0), [(2.0, 5.0)], xp, route)
    assert abs(y - 5.0) >= alloc.TRANSIT_RADIUS and 0.6 < x < 19.4 and 0.6 < y < 9.4
    right = alloc.make_way_goal(fm, (10.0, 5.2, 0.0), [], xp, route, prefer=lambda xs, ys: ys < 5.0)
    assert right[1] <= 5.0 - alloc.TRANSIT_RADIUS
    nowhere = alloc.make_way_goal(fm, (10.0, 5.2, 0.0), [], xp, route, prefer=lambda xs, ys: ys > 50.0)
    assert nowhere is not None                                             # no preferred spot: any reachable one


def test_a_photo_place_must_be_worth_its_way():
    """Offline in the factory, 2026-12-24: at the end robots drove 15 to 27 m for 4 to 8 facets, 1 to 2 m of wall."""
    fm, xp = room(), alloc.explore_params()
    few, many = ({'x': 17.0, 'y': 5.0, 'yaw': 0.0, 'gain': g, 'at': [19.0, 5.0]} for g in (4.0, 20.0))
    here = (3.0, 5.0, 0.0)
    assert alloc.view_goal(fm, here, [], xp, [few], 0.3, 4.0) is not None and alloc.view_goal(fm, here, [], xp, [few], 0.3, 4.0, per_m=0.5) is None
    assert alloc.view_goal(fm, here, [], xp, [few, many], 0.3, 4.0, per_m=0.5)[0] == 1
    assert alloc.view_goal(fm, (12.0, 5.0, 0.0), [], xp, [few], 0.3, 4.0, per_m=0.5) is not None, 'for a robot near it, it is'


def test_a_narrow_aisle_is_only_for_a_robot_that_comes_from_its_other_end():
    """n7_pictures_front5 2026-12-24: a robot that had to turn in the 1 m wide aisle stood there for minutes."""
    r = room()
    r.clearance[:, :] = np.minimum(r.clearance, 9.0)
    wall = np.zeros(r.clearance.shape, bool)                               # an aisle of 1 m along y = 5 from x = 7 to 13 between two long racks
    rows, cols = np.indices(wall.shape)
    x, y = r.grid.ox + (cols + 0.5) * r.grid.res, r.grid.oy + (rows + 0.5) * r.grid.res
    wall |= (x > 7) & (x < 13) & (np.abs(y - 5.0) > 0.5) & (y > 2.0) & (y < 8.0)
    r.clearance = np.minimum(r.clearance, ndimage.distance_transform_edt(~wall) * r.grid.res)
    xp = alloc.explore_params()
    lane = {'x': 14.0, 'y': 5.0, 'yaw': 0.0, 'gain': 50.0, 'at': [10.0, 5.0], 'from': [6.0, 5.0], 'via': [10.0, 5.0], 'open': False}
    assert alloc.view_goal(r, (3.0, 5.0, 0.0), [], xp, [lane], 0.3, 4.0)[:2] == (0, (10.0, 5.0, 0.0))
    assert alloc.view_goal(r, (17.0, 5.0, 0.0), [], xp, [lane], 0.3, 4.0) is None, 'it would come from the wrong side'
    back = dict(lane, x=6.0, yaw=math.pi, **{'from': [14.0, 5.0]})
    assert alloc.view_goal(r, (17.0, 5.0, 0.0), [], xp, [lane, back], 0.3, 4.0)[0] == 1
    assert alloc.run_up_goal(r, (13.9, 5.0, math.pi), [], xp, [lane]) is None


def lane(**kw):
    return dict({'x': 14.0, 'y': 5.0, 'yaw': 0.0, 'gain': 50.0, 'at': [10.0, 5.0], 'from': [6.0, 5.0], 'via': [10.0, 5.1], 'open': False}, **kw)


def drive(go, *xs, y=5.0):
    for a, b in zip(xs, xs[1:]):                        # noqa: B905 (neighbours)
        for k in range(1, 11):
            go.at((a + (b - a) * k / 10, y, 0.0))


def test_the_drive_through_an_aisle_goes_over_its_middle():
    """Offline 2026-12-24: with one goal at the end the robot took the wide aisle next to it, three times."""
    go = alloc.AislePass(lane())
    drive(go, 6.0, 10.0)
    assert go.goal() == (10.0, 5.1, 0.0) and go.result(True, 7.0) == 'inside' and go.since == 7.0 and go.goal((10.0, 5.0, 0.0)) == (14.0, 5.0, 0.0)
    assert go.result(False) == 'inside' and go.goal((10.0, 5.0, 0.0)) == (12.0, 5.1, 0.0), 'not out yet: a shorter hop'
    drive(go, 10.0, 12.0)
    assert go.result(True) == 'inside' and go.goal((12.0, 5.0, 0.0)) == (14.0, 5.0, 0.0), 'and on to the end'
    drive(go, 12.0, 14.0)
    assert go.result(True) == 'out'
    assert alloc.AislePass(lane()).result(False) == 'gave up', 'it never came to the middle: nothing to finish'
    second = alloc.AislePass(lane(), line_up=True)
    assert second.goal() == (6.0, 5.0, 0.0) and second.result(True) == 'inside' and second.goal((6.0, 5.0, 0.0)) == (10.0, 5.1, 0.0)
    drive(second, 6.0, 14.0)
    assert second.result(True) == 'inside' and second.goal((10.0, 5.1, 0.0)) == (14.0, 5.0, 0.0) and second.result(True) == 'out'
    assert alloc.AislePass(lane(), line_up=True).result(False) == 'gave up'
    stuck = alloc.AislePass(lane())
    stuck.result(True)
    assert [stuck.result(False) for _ in range(alloc.PASS_EXIT_TRIES)] == ['inside'] * 3 and stuck.goal((10.0, 5.0, 0.0)) is stuck.on((10.0, 5.0, 0.0)) is None


def test_who_takes_the_way_outside_has_not_been_through():
    """Offline 2026-12-24: at the middle three of four robots turned round, drove round the rack to the far end, and the allocator counted the aisle as done.
    0 to 7 photos of its wall."""
    go = alloc.AislePass(lane())
    drive(go, 6.0, 10.0)
    go.result(True)
    drive(go, 10.0, 5.0)
    drive(go, 5.0, 15.0, y=8.0)
    drive(go, 15.0, 14.0)
    assert go.result(True) == 'around' and round(go.far, 1) == 4.0


def test_a_robot_in_an_aisle_goes_on_as_far_as_it_sees():
    """n7_fast2 2026-12-24: the middle of the aisle was unknown from outside. The robot drives in, and each new map shows it more."""
    go = alloc.AislePass(lane(x=9.0, y=5.0, via=[9.0, 5.0], open=True))
    drive(go, 6.0, 9.0)
    assert go.goal()[:2] == (9.0, 5.0) and go.result(True) == 'inside'
    assert go.goal((9.0, 5.0, 0.0)) is None and go.on((9.0, 5.2, 0.0)) == (11.0, 5.0, 0.0), 'nothing new is known: a short hop on the middle line'
    go.update([lane(x=6.0, yaw=math.pi, via=[11.0, 5.0]), lane(x=12.0, via=[12.0, 5.0], open=True), lane(y=9.0, via=[10.0, 9.0], **{'from': [6.0, 9.0]})])
    assert go.goal((9.0, 5.0, 0.0)) == (12.0, 5.0, 0.0), 'the same aisle in the same direction, not the one beside it'
    drive(go, 9.0, 12.0)
    assert go.result(True) == 'inside'
    go.update([lane(x=14.0, via=[10.0, 5.0])])
    drive(go, 12.0, 14.0)
    assert go.goal((12.0, 5.0, 0.0)) == (14.0, 5.0, 0.0) and go.result(True) == 'out'


def test_a_robot_does_not_go_on_through_the_hall_after_the_end_of_an_aisle():
    """Offline mission in the warehouse, 2026-12-26: a rest between two pallets was taken for an aisle whose end nobody knows. robot6 went on in steps of
    2 m on its line, through the open hall and to the wall behind it, 12 m, and the team waited 151 s for it. One step to look again is right."""
    go = alloc.AislePass(lane(x=17.407, y=-2.665, yaw=1.414, via=[17.407, -2.665], open=True, **{'from': [17.0, -4.6]}))
    pose, steps = (17.55, -1.85, 1.414), 0
    assert go.result(True) == 'inside'
    while steps < 9 and (goal := go.goal(pose) or go.on(pose)):
        steps, pose = steps + 1, goal
        assert go.result(True) == 'inside'
    assert steps == 1


def test_which_offers_and_rests_belong_to_the_same_aisle():
    east, west = lane(x=9.0, via=[9.0, 5.0], open=True), lane(x=11.5, yaw=math.pi, via=[11.5, 5.2], open=True, **{'from': [14.0, 5.0]})
    assert alloc.same_aisle(east, west) and alloc.same_aisle(west, east) and alloc.same_aisle(lane(), east), 'both ends of one aisle, its middle unknown'
    assert not alloc.same_aisle(lane(), lane(y=7.5, via=[10.0, 7.5], **{'from': [6.0, 7.5]})), 'the next aisle'
    assert not alloc.same_aisle(lane(), lane(x=30.0, via=[26.0, 5.0], **{'from': [22.0, 5.0]})), 'one farther on in the same line'
    assert alloc.beside_aisle(lane(), (10.0, 5.6), 1.0) and alloc.beside_aisle(east, (12.0, 5.0), 1.0)
    assert not alloc.beside_aisle(lane(), (10.0, 6.5), 1.0) and not alloc.beside_aisle(lane(), (16.0, 5.0), 1.0)


def test_one_look_is_enough_when_a_robot_is_sent_through():
    spent = alloc.SpentPlaces()
    assert not spent.is_spent((10.0, 5.0), 0.6, 1.0), 'nobody has looked yet: behind it may be a room'
    spent.add((10.0, 5.0), 'SUCCEEDED')
    assert spent.is_spent((10.5, 5.0), 0.6, 1.0) and not spent.is_spent((10.5, 5.0), 0.6) and not spent.is_spent((10.5, 5.0), 3.0, 1.0)


def test_a_teammate_in_the_way_out_costs_half_a_try():
    go = alloc.AislePass(lane())
    go.result(True)
    assert [go.result(False, blocked=True) for _ in range(5)] == ['inside'] * 5 and go.goal((10.0, 5.0, 0.0)), 'it makes way meanwhile'
    go.result(False, blocked=True)
    assert go.goal((10.0, 5.0, 0.0)) is None


def test_a_long_rest_in_an_aisle_is_told_from_the_open_hall_behind_it():
    """n7_fast2 (Gazebo 2026-12-24): the rests behind the rack were 1.7 to 4.2 m long, the rule for small ones (1.2 m) never held, and seven more robots
    drove there after the end of the picture round."""
    grid = OccGrid(np.zeros((100, 200), np.uint8), 0.1, 0.0, 0.0)

    def rest(xs, ys):
        cells = np.array([grid.to_cell(x, y) for x, y in zip(xs, ys, strict=True)])
        return Frontier(cells, (float(np.mean(xs)), float(np.mean(ys))), tuple(cells[0]), 0.1 * len(cells))
    x = np.arange(8.0, 12.2, 0.1)
    assert alloc.in_aisle(lane(), rest(x, 0 * x + 5.3), grid, 1.0)
    y = np.arange(2.0, 8.0, 0.1)
    assert not alloc.in_aisle(lane(), rest(0 * y + 14.5, y), grid, 1.0), 'six metres across its far end: a part of the hall that nobody knows'
    spent = alloc.SpentPlaces()
    spent.add((7.0, 5.0), 'SUCCEEDED')
    spent.add((13.0, 5.2), 'BLOCKED')
    spent.add((13.0, 8.0), 'SUCCEEDED')
    assert spent.looks(lambda c: alloc.beside_aisle(lane(), c, 1.0)) == 1.5


def test_a_robot_that_looks_the_wrong_way_drives_away_and_comes_back():
    """Offline 2026-12-24: a robot stood 8 cm from the last place of the picture round and looked elsewhere; no goal was possible, 19 pieces stayed open."""
    fm, xp = room(), alloc.explore_params()
    offer = {'x': 10.0, 'y': 5.0, 'yaw': math.pi / 2, 'gain': 8.0, 'at': [10.0, 7.0]}
    here = (10.0, 4.95, -math.pi / 2)
    assert alloc.view_goal(fm, here, [], xp, [offer], 0.3, 4.0) is None
    i, spot, way = alloc.run_up_goal(fm, here, [], xp, [offer])
    assert i == 0 and way > 0 and alloc.RUN_UP_M[0] <= math.dist(spot[:2], (10.0, 5.0)) <= alloc.RUN_UP_M[1]
    assert abs(math.remainder(spot[2] - math.atan2(5.0 - spot[1], 10.0 - spot[0]), 2 * math.pi)) < 1e-6          # it looks at the place
    assert alloc.view_goal(fm, spot, [], xp, [offer], 0.3, 4.0) is not None                                       # and gets there from it
    assert alloc.run_up_goal(fm, (3.0, 5.0, 0.0), [], xp, [offer]) is None                                        # far away: that is not the reason


def test_only_the_own_open_regions_frontiers_are_ranked():
    fm, xp = room(), alloc.explore_params()
    fm.grid.state[:, 150:] = 0                                              # unknown on the right: one frontier
    fm = alloc.extract(fm.grid, xp)
    assert fm.frontiers
    every = alloc.rank(fm, (3.0, 5.0, 0.0), [], xp)
    assert every and alloc.rank(fm, (3.0, 5.0, 0.0), [], xp, only=set(every)) == every
    assert alloc.rank(fm, (3.0, 5.0, 0.0), [], xp, only=set()) == {}


def test_stamped_teammates_leave_no_ghost_and_keep_the_reservation_distance():
    import logic
    empty = np.zeros((200, 400), np.int8)
    far = [(15.0, 5.0, True)]                                               # 13 m away: Nav2's 8 m limit does not apply
    g = logic.stamp_teammates(empty, 0.05, (0.0, 0.0), (2.0, 5.0), far)
    yy, xx = np.nonzero(g == 100)
    r = np.hypot((xx + 0.5) * 0.05 - 15.0, (yy + 0.5) * 0.05 - 5.0).max()
    assert r == pytest.approx(logic.MATE_PARKED_R, abs=0.05) and r + 0.2 >= ir.R_PARK - 0.05
    assert not empty.any()                                                  # the merged map itself is untouched
    moved = logic.stamp_teammates(empty, 0.05, (0.0, 0.0), (2.0, 5.0), [(10.0, 5.0, False)])
    assert moved[100, 300] == 0 and moved[100, 200] == 100                  # nothing stays at the old place
    relaxed = logic.stamp_teammates(empty, 0.05, (0.0, 0.0), (2.0, 5.0), far, relaxed=True)
    assert 0 < (relaxed == 100).sum() < (g == 100).sum() / 4


def test_stamped_teammate_never_covers_the_robots_own_place():
    import logic
    g = logic.stamp_teammates(np.zeros((200, 200), np.int8), 0.05, (0.0, 0.0), (5.0, 5.0), [(5.8, 5.0, True)])
    yy, xx = np.nonzero(g == 100)
    assert np.hypot((xx + 0.5) * 0.05 - 5.0, (yy + 0.5) * 0.05 - 5.0).min() >= 0.35     # the 0.8 m column can plan
    assert logic.stamp_teammates(np.zeros((9, 9), np.int8), 0.05, (0.0, 0.0), (5.0, 5.0), [(50.0, 5.0, True)]).max() == 0


def test_claims_of_neighbouring_regions_do_not_starve_each_other():
    """r5: robot6 (helper, 'band 4, right') claimed (18.25, -0.41) from 20 m away; the leader's frontiers in 'band 4,
    left', 2-3 m from it, were not offered for 41 s."""
    region = {'robot1': 6, 'robot6': 7, 'robot3': 7}
    reg = alloc.ClaimRegistry(radius=3.0)
    reg.same_area = lambda a, b: region[a] == region[b]
    reg.grant('robot6', (18.25, -0.41), (15.0, 0.12, 0.0), 0.0)
    assert reg.owner_near((18.3, 1.8), ignore='robot1') is None
    assert reg.owner_near((18.3, 0.5), ignore='robot1') == 'robot6'        # not on top of each other
    assert reg.owner_near((18.3, -2.5), ignore='robot3') == 'robot6'       # same region: the full radius
    from types import SimpleNamespace as NS
    fm = NS(frontiers=[NS(centroid=(18.3, 1.8)), NS(centroid=(18.25, -0.41))])
    cands = {'robot1': {0: (1.0, (16.0, 2.0, 0.0))}, 'robot6': {1: (2.0, (15.0, 0.1, 0.0))}}
    assert len(alloc.assign(cands, fm, 3.0)) == 1                          # every other strategy: unchanged
    assert len(alloc.assign(cands, fm, 3.0, reg.same_area)) == 2


def test_claim_check_uses_the_same_numbers():
    text = open(os.path.join(HERE, '..', 'eval', 'check_claims.py')).read()
    assert f'TRANSIT_RADIUS_M = {alloc.TRANSIT_RADIUS} ' in text


@pytest.mark.parametrize('ended', ['release', 'called_off', None])
def test_claim_check_forgets_a_goal_that_was_called_off(tmp_path, ended):
    """n7_ware_v3 2026-12-26: a goal of robot6, called off at 113 s, was held against robot7 at 157 s: 1.84 m, a breach that was none."""
    log = [{'event': 'grant', 'robot': 'robot6', 'id': 43, 'goal': [-3.525, 5.875, 0.0], 'centroid': [-5.4, 8.25], 't': 107.0},
           {'event': 'grant', 'robot': 'robot7', 'id': 69, 'goal': [-6.625, 6.875, 1.92], 'centroid': [-7.22, 8.53], 't': 157.0}]
    if ended:
        log.insert(1, {'event': ended, 'robot': 'robot6', 'id': 43, 't': 113.0})
    (tmp_path / 'allocation.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in log))
    (tmp_path / 'allocator.json').write_text('{"params": {"claim_radius": 3.0}}')
    subprocess.run([sys.executable, os.path.join(HERE, '..', 'eval', 'check_claims.py'), str(tmp_path)], check=True, capture_output=True)
    found = json.loads((tmp_path / 'claims_check.json').read_text())['violations']
    assert [v['min_dist_m'] for v in found] == ([] if ended else [1.84])          # a goal that is still held counts


@pytest.mark.parametrize('name', ['column', 'double_column', 'row', 'wedge', 'v', 'circle', 'semicircle', 'echelon_left', 'scatter'])
def test_any_formation_starts_with_its_leader_where_asked(name):
    import layouts
    p = layouts.poses({}, 'any_world', f'formation:{name}@6.0,-2.0,90', 7)
    assert len(p) == 7 and p[0] == pytest.approx((6.0, -2.0, math.pi / 2))
    assert min(math.dist(a[:2], b[:2]) for i, a in enumerate(p) for b in p[:i]) >= 0.45
    assert p == layouts.poses({}, 'any_world', f'formation:{name}@6.0,-2.0,90', 7)       # reproducible
    assert len(layouts.poses({}, 'any_world', f'formation:{name}:1.3@6.0,-2.0,90', 7)) == 7
    assert layouts.poses({}, 'any_world', f'formation:{name}:1.3@6.0,-2.0,90', 1) == [pytest.approx((6.0, -2.0, math.pi / 2))]


def test_bad_formation_layout_and_sensor_are_refused():
    import layouts
    with pytest.raises(ValueError):
        layouts.poses({}, 'w', 'formation:column', 7)                       # no place given
    with pytest.raises(Exception, match='nonsense'):
        layouts.poses({}, 'w', 'formation:nonsense@0,0,0', 7)
    with pytest.raises(KeyError, match='sonar'):
        layouts.sensor_profile(os.path.join(HERE, '..', 'config', 'sensors.yaml'), 'sonar')


def test_goal_is_a_useful_drive_not_the_nearest_spot():
    """2026-12-22: goals 1.3 m apart, 4.5 s of driving and 5-9 s of overhead each."""
    fm, xp = room(), alloc.explore_params()
    fm.grid.state[:, 150:] = 0
    fm = alloc.extract(fm.grid, xp)
    pose = (4.0, 5.0, 0.0)
    near, far = alloc.rank(fm, pose, [], xp), alloc.rank(fm, pose, [], xp, min_hop=4.0)
    i = next(iter(near))
    hop = [math.dist(pose[:2], r[i][1][:2]) for r in (near, far)]
    assert hop[1] >= 3.9 and hop[1] > hop[0]
    c = fm.frontiers[i].centroid
    assert math.dist(far[i][1][:2], c) <= xp.view_distance + 0.5            # it still sees the frontier
    close = alloc.rank(fm, (13.0, 5.0, 0.0), [], xp, min_hop=4.0)           # nothing 4 m away: still a goal
    assert close


def test_two_robots_that_block_each_other_one_moves():
    """r5: robots 1 and 6, 0.7 m apart, both made way and both got goals: 60 s without progress."""
    req = {'robot1': ('robot6', None, 0.0, None), 'robot6': ('robot1', None, 0.0, None),
           'robot3': ('robot2', None, 0.0, None)}
    assert sd.give_way(req) == ['robot3', 'robot6'] and 'robot1' not in req
    assert sd.give_way({}) == []


def test_free_rays_only_where_nothing_was_seen():
    import logic
    raw = [math.inf, 2.0, math.inf, math.nan, 3.0]
    filtered = [math.inf, 2.0, math.inf, math.nan, math.inf]                # the last one: a teammate was removed
    out = logic.free_rays(raw, filtered, 6.0)
    assert out[0] == out[2] == pytest.approx(5.7) and out[1] == 2.0
    assert math.isnan(out[3]) and math.isinf(out[4])
    assert logic.FREE_RAY_MAP < logic.FREE_RAY_READING < 1.0


def test_goal_blocked_by_a_teammate_is_offered_again_soon():
    b = alloc.GoalAreaBlacklist(['robot3'], expiry_s=120.0)
    b.add('robot3', (12.0, -3.0), 100.0, for_s=10.0)
    b.add('robot3', (5.0, 5.0), 100.0)
    assert len(b.active('robot3', 105.0)) == 2
    assert b.active('robot3', 111.0) == [(5.0, 5.0)] and b.active('robot3', 221.0) == []
    b = alloc.GoalAreaBlacklist(['robot3'])                                 # expiry off: as before, never expires
    b.add('robot3', (5.0, 5.0), 0.0)
    assert b.active('robot3', 1e6) == [(5.0, 5.0)]


def test_first_measuring_step_stays_on_the_known_map():
    """Every 7-robot run of 2026-12-21: 12 m asked for, 'no Nav2 path', then 6 m."""
    import measure
    run = measure.MeasureRun(+1, max_step_m=12.0, unseen_m=10.0)
    run.start(0.0, 0.0)
    assert run.step(1.0, 2.0, math.inf) == pytest.approx(2.0 + 10.0 - run.margin_m)
    run = measure.MeasureRun(+1, max_step_m=12.0)
    run.start(0.0, 0.0)
    assert run.step(1.0, 2.0, 7.0) == pytest.approx(2.0 + 7.0 - run.margin_m)


def test_space_behind_a_door_starts_the_cooperative_phase():
    """fastsim hall_rooms: every region DONE after 67 s, the door to the third room in a closed region, 54.5 % mapped."""
    every = {0, 1, 2, 3}
    assert sd.work_beyond({2: 2.0}, every, {}, 4, [0, 1, 2, 3], [2, 3]) == 2.0
    assert sd.work_beyond({}, every, {}, 4, [0, 1, 2, 3], [2, 3]) is None              # finished: the mission ends
    assert sd.work_beyond({2: 0.7}, every, {2: 0.7}, 4, [0, 1, 2, 3], [2, 3]) is None  # r3: a gap that was given up
    assert sd.work_beyond({2: 3.5}, every, {2: 3.5}, 4, [0, 1, 2, 3], [2, 3]) == 3.5   # r5: too much to give up
    assert sd.work_beyond({0: 0.8, 1: 0.9, 2: 0.6}, every, {}, 4, [0, 1, 2, 3], [2, 3]) is None   # r7: scraps
    assert sd.work_beyond({0: 5.0}, {0, 1}, {}, 4, [0, 1, 2], [2, 3]) == 5.0           # only the leader's band is open
    assert sd.work_beyond({0: 2.0}, {0, 1}, {}, 4, [0, 1, 2], [2, 3]) is None
    assert sd.work_beyond({0: 9.0}, {0}, {}, 4, [0, 1, 2], [2, 3]) is None             # others still have their region


def test_freed_robot_may_try_again():
    """r7: robot1 aborted, backed out, and its only frontier stayed black-listed: idle for 110 s."""
    from types import SimpleNamespace as NS
    keys = alloc.FrontierBlacklist(enabled=True)
    keys.on_result('robot1', (1, 2), 'ABORTED')
    fm = NS(keys=[(1, 2)])
    assert keys.allowed('robot1', fm, [0]) == []
    keys.clear('robot1')
    assert keys.allowed('robot1', fm, [0]) == [0]


def hall_scan(x, y, w=30.0, h=15.0, boxes=(), rmax=12.0, n=720):
    """Exact scan (scan frame = base frame, yaw 0) in a hall 0..w x -h/2..h/2 with boxes (x0, y0, x1, y1)."""
    out = []
    walls = [(-1, -h / 2 - 1, 0, h / 2 + 1), (w, -h / 2 - 1, w + 1, h / 2 + 1), (-1, h / 2, w + 1, h / 2 + 1),
             (-1, -h / 2 - 1, w + 1, -h / 2)]
    for k in range(n):
        a = -math.pi + 2 * math.pi * k / n
        dx, dy, best = math.cos(a) or 1e-12, math.sin(a) or 1e-12, math.inf
        for x0, y0, x1, y1 in [*walls, *boxes]:
            tx, ty = sorted(((x0 - x) / dx, (x1 - x) / dx)), sorted(((y0 - y) / dy, (y1 - y) / dy))
            t = max(tx[0], ty[0])
            if 0 < t <= min(tx[1], ty[1]):
                best = min(best, t)
        out.append(best if best <= rmax else math.inf)
    return out, -math.pi, 2 * math.pi / n


@pytest.mark.parametrize('x, boxes, front', [
    (5.0, [(8.0, -0.6, 9.0, 0.6)], None),                       # w1: a vehicle 3 m ahead, the wall is 25 m away
    (20.0, [], 10.0),                                           # the wall
    (20.0, [(23.0, -0.6, 24.0, 0.6)], 10.0),                    # the wall behind an object
    (20.0, [(23.0, -7.5, 24.0, -0.8)], 10.0),                   # crates on one side only
    (10.0, [(14.0, -7.5, 15.0, -0.8)], None)])                  # crates on one side, wall out of range
def test_front_wall_is_wide(x, boxes, front):
    import measure
    r, a0, inc = hall_scan(x, 0.0, boxes=boxes)
    got = measure.front_wall(r, a0, inc, 0.0, 0.0, lidar=(0.0, 0.0, 0.0), left_m=7.5, right_m=7.5)
    assert math.isinf(got) if front is None else got == pytest.approx(front, abs=0.1)


def true_scan(world, x, y, yaw, n=360, rmax=12.0):
    """Exact 360 deg scan (scan frame = base frame) on the true map of a world file."""
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    s = np.arange(0.15, rmax, 0.04)
    r, c = (((v0 + np.outer(f(yaw + a), s)) - o) / world.res for v0, f, o in
            ((y, np.sin, world.origin[1]), (x, np.cos, world.origin[0])))
    r, c = r.astype(int), c.astype(int)
    ok = (r >= 0) & (r < world.data.shape[0]) & (c >= 0) & (c < world.data.shape[1])
    hit = np.zeros(r.shape, bool)
    hit[ok] = world.data[r[ok], c[ok]] > 0
    return np.where(hit.any(1), s[hit.argmax(1)], np.inf), -math.pi, 2 * math.pi / n


@pytest.mark.parametrize('world, x, y, yaw, length, wall', [
    ('depot', 0.0, 0.07, 0.0, 21.0, 22.15), ('depot', 0.0, 1.6, 0.0, 21.0, 22.15),
    ('depot', 16.0, 2.5, math.pi, 21.0, 23.77), ('warehouse', 18.6, 9.0, 0.0, 6.5, 7.4)])
def test_front_wall_along_a_leaders_way(world, x, y, yaw, length, wall):
    """n7_rel_r9: rack legs and crates 4 m ahead at x = 3.4 m were taken for the wall."""
    import measure
    sys.path.insert(0, os.path.join(HERE, '..', 'eval'))
    import worldmap
    w = worldmap.true_map(os.path.join(HERE, '..', 'worlds', f'{world}.sdf'))
    seen = 0
    for k in range(int(length / 0.5)):
        px, py = x + 0.5 * k * math.cos(yaw), y + 0.5 * k * math.sin(yaw)
        scan = true_scan(w, px, py, yaw)
        ext = measure.extents(*scan, yaw, yaw, lidar=(0.0, 0.0, 0.0))
        d = measure.front_wall(*scan, yaw, yaw, lidar=(0.0, 0.0, 0.0), left_m=ext['left'], right_m=ext['right'])
        if math.isfinite(d):
            seen += 1
            assert 0.5 * k + d == pytest.approx(wall, abs=0.6), f'at {px:.1f}, {py:.1f}'
    assert seen >= 10                                           # and it is seen in time (from about 11 m)


def test_front_wall_in_a_narrow_corridor_and_with_a_door():
    import measure
    r, a0, inc = hall_scan(22.0, 0.0, h=3.0)
    assert measure.front_wall(r, a0, inc, 0.0, 0.0, lidar=(0.0, 0.0, 0.0), left_m=1.5, right_m=1.5) == pytest.approx(8.0, abs=0.1)
    door = [(27.0, 1.0, 27.2, 7.5), (27.0, -7.5, 27.2, -1.0)]
    r, a0, inc = hall_scan(20.0, 0.0, w=60.0, boxes=door)
    assert measure.front_wall(r, a0, inc, 0.0, 0.0, lidar=(0.0, 0.0, 0.0), left_m=7.5, right_m=7.5) == pytest.approx(7.0, abs=0.1)


def test_tight_formation_may_leave_at_the_old_distance():
    book = ir.ReservationBook()
    poses = {'a': (0.0, 0.0, 0.0), 'b': (3.0, 0.8, 0.0)}
    path = line(0.0, 0.0, 6.0, 0.0)
    assert book.conflict('a', path, 0.0, poses)['kind'] == 'parked'
    assert book.conflict('a', path, 0.0, poses, r_park=ir.R_PARK_MIN) is None
    assert ir.R_PARK_MIN > ir.D_HARD


def test_second_look_at_a_frontier_is_from_close_by():
    fm, xp = room(), alloc.explore_params()
    fm.grid.state[:, 150:] = 0
    fm = alloc.extract(fm.grid, xp)
    pose = (4.0, 5.0, 0.0)
    first = alloc.rank(fm, pose, [], xp, min_hop=4.0)
    i = next(iter(first))
    fx, fy = fm.grid.to_xy(*fm.frontiers[i].rep)
    again = alloc.rank(fm, pose, [], xp, min_hop=4.0, closer={i})
    assert math.dist(again[i][1][:2], (fx, fy)) <= alloc.CLOSER_VIEW_M < math.dist(first[i][1][:2], (fx, fy))
    nowhere = alloc.rank(fm, pose, [], xp, closer={i}, prefer=lambda xs, ys: xs < 8.0)      # no close spot allowed
    assert math.dist(nowhere[i][1][:2], (fx, fy)) > alloc.CLOSER_VIEW_M


def test_planner_map_is_the_map_of_the_path_check():
    import logic
    from langrobot_formation.frontiers import effective_free
    rng = np.random.default_rng(1)
    d = np.zeros((120, 160), np.int8)
    d[:, 100:] = -1                                                         # unmapped space
    d[rng.integers(0, 120, 60), rng.integers(0, 95, 60)] = -1               # specks between LiDAR rays
    d[40:44, 20:60] = 100
    d[70:75, 30:35] = 40                                                    # uncertain
    out = logic.planner_grid(d, 0.05, (0.0, 0.0), (1.0, 5.0))
    free_like, _ = effective_free(OccGrid.from_msg_data(d.ravel(), 160, 120, 0.05, 0.0, 0.0, pad=0.0))
    assert ((out == 0) == free_like).all() and set(np.unique(out)) == {0, 100}
    near = logic.planner_grid(d, 0.05, (0.0, 0.0), (5.1, 5.0))              # the robot stands at the edge of the map
    assert near[100, 102] == -1 and near[100, 130] == 100
    assert (d == -1).any()                                                  # the input is not changed


def test_creep_goes_away_from_the_nearest_teammate():
    assert sd.away_direction((0.0, 0.0, 0.0), [(1.0, 0.2), (-5.0, 0.0)]) == -1
    assert sd.away_direction((0.0, 0.0, math.pi), [(1.0, 0.2)]) == 1
    assert sd.away_direction((0.0, 0.0, 0.0), []) == 1


def test_reservation_times_follow_the_speed():
    """The robots drove 0.45 m/s, the book expected 0.25 m/s: 20 m ahead it was 35 s late."""
    fast = ir.ReservationBook(ir.V_RES_SHARE * 0.45)
    fast.grant('a', 1, line(0.0, 0.0, 20.0, 0.0), 0.0)
    r = fast.res['a']
    assert r.eta(len(r.pts) - 1, 0.0) == pytest.approx(20.0 / 0.375, rel=0.01)
    cross = [(10.0, 9.0 - 0.1 * k) for k in range(180)]                     # reaches a's lane after 9 m = 24 s; a: 27 s
    assert fast.conflict('b', ir.sample_path(cross), 0.0, {})['kind'] == 'route'
    assert ir.ReservationBook().v_res == ir.V_RES


def test_robot_too_close_to_plan_creeps_to_the_free_side():
    """n4_rgbd_c8 2026-12-22: robot4 0.3-0.4 m from an obstacle, 24 plans refused, 'Starting point in lethal space'."""
    import logic
    c = np.full((100, 100), 2.0)
    pose = (2.5, 2.5, 0.0)                                      # looks along +x
    assert logic.escape_direction(c, 0.05, (0.0, 0.0), pose) == 0
    c[:, 45:75] = 0.3                                           # little room here and ahead, free behind
    assert logic.escape_direction(c, 0.05, (0.0, 0.0), pose) == -1
    assert logic.escape_direction(c, 0.05, (0.0, 0.0), (2.5, 2.5, math.pi)) == 1
    assert logic.escape_direction(c, 0.05, (0.0, 0.0), (50.0, 50.0, 0.0)) in (1, -1)      # outside the map: no crash


def test_refused_frontier_makes_way_for_another_one():
    """n7_factory_w2 2026-12-22: robot7 got 12 goals in a row for one frontier, none with a path, while there was other work."""
    lim, a, b = alloc.RefusalLimit(), (21, 1), (26, 0)
    keys, cands = [a, b], {0: (1.0, None), 1: (9.0, None)}
    for k in range(alloc.REFUSALS_MAX - 1):
        lim.on_result('robot7', a, 'REJECTED', 5.0 * k)
    assert lim.prefer_others('robot7', keys, cands, 20.0) == cands
    lim.on_result('robot7', a, 'REJECTED', 20.0)
    assert list(lim.prefer_others('robot7', keys, cands, 21.0)) == [1]
    assert lim.prefer_others('robot7', keys, {0: cands[0]}, 21.0) == {0: cands[0]}      # nothing else to do: it keeps trying
    assert lim.prefer_others('robot1', keys, cands, 21.0) == cands                      # another robot may reach it
    assert lim.prefer_others('robot7', keys, cands, 20.0 + alloc.REFUSED_FOR_S) == cands
    lim.on_result('robot7', a, 'ABORTED', 22.0)
    assert list(lim.prefer_others('robot7', keys, cands, 23.0)) == [1]
    lim.on_result('robot7', b, 'SUCCEEDED', 24.0)
    assert lim.prefer_others('robot7', keys, cands, 25.0) == cands                      # it stands somewhere else now


def test_robot_without_room_to_turn_creeps_to_the_freer_side():
    """n7_factory_w2: robot7 at (12.2, 1.2) faced the wall at y = 0 and crept ahead, back, ahead between its refused goals."""
    import logic
    y = np.abs((np.arange(120) + 0.5) * 0.05)[:, None] * np.ones((1, 300))              # clearance = distance to the wall y = 0
    assert logic.freer_side(y, 0.05, (0.0, 0.0), (12.2, 1.2, -1.41)) == -1
    assert logic.freer_side(y, 0.05, (0.0, 0.0), (12.2, 1.2, 1.41)) == 1
    assert logic.freer_side(np.full((120, 300), 2.0), 0.05, (0.0, 0.0), (7.0, 3.0, 0.0)) == 1       # no difference: ahead, as before


def test_remembered_sight_lines_change_no_decision():
    """Every robot gets the same goals whether or not another robot's sight lines are already known."""
    rng = np.random.default_rng(3)
    d = np.zeros((200, 300), np.int8)
    d[:, 220:] = -1
    d[[0, 1, 198, 199]] = d[:, :2] = 100
    for r, c in rng.integers(20, 180, (25, 2)):
        d[r:r + 4, c:c + 9] = 100
    xp, g = alloc.explore_params(), OccGrid.from_msg_data(d.ravel(), 300, 200, 0.05, 0.0, 0.0)
    poses = [(3.0, 5.0, 0.0), (5.0, 8.0, 1.0), (6.0, 2.0, -2.0)]
    shared = alloc.extract(g, xp)
    got = [alloc.rank(shared, p, [], xp, min_hop=4.0) for p in poses]
    assert any(got) and got == [alloc.rank(alloc.extract(g, xp), p, [], xp, min_hop=4.0) for p in poses]
    assert got == [alloc.rank(shared, p, [], xp, min_hop=4.0, _scalar_los=True) for p in poses]


def pallet_rows():
    """Two pallets with a 1.4 m aisle between them, in open floor. The floor in its middle is unknown: every look came past the corners."""
    s = np.full((200, 300), alloc.FREE, np.uint8)                              # 0.05 m cells: 15 x 10 m
    s[0], s[-1], s[:, 0], s[:, -1] = [alloc.OCCUPIED] * 4
    s[60:86, 120:180] = s[114:140, 120:180] = alloc.OCCUPIED                   # pallets 3 m long, the aisle runs along x at y = 5
    s[61:85, 121:179] = s[115:139, 121:179] = alloc.UNKNOWN                   # nobody sees into them
    s[86:114, 138:162] = alloc.UNKNOWN                                         # 1.2 m of it
    fm = alloc.extract(OccGrid(s, 0.05, 0.0, 0.0), alloc.explore_params())
    return fm, min(range(len(fm.frontiers)), key=lambda i: fm.frontiers[i].centroid[0])


def test_a_look_into_a_gap_not_past_it():
    """n7_ware2 and n7_ware_v1 (Gazebo 2026-12-25): 1.6 to 1.9 m2 between the pallet rows stayed unknown after two to four goals that reached their place:
    from there the edge of the gap was in view, the floor in it was not."""
    fm, i = pallet_rows()
    xp = alloc.explore_params()

    def sees(me, **kw):
        return alloc.seen_share(fm, i, alloc.rank(fm, me, [], xp, only={i}, face=True, **kw)[i][1], xp.goal_clearance)
    assert sees((2.0, 1.2, 0.0)) < 0.25, 'the cheapest place from which its edge is in view'
    for x in (2.0, 4.0, 6.0, 9.0):
        for y in (1.2, 8.5):
            assert sees((x, y, 0.0), into={i}) >= alloc.INTO_LOOK
    assert sees((2.0, 1.2, 0.0), into={i}) >= alloc.INTO_SHARE


def test_a_given_up_frontier_that_grows_is_offered_again():
    """Gazebo 2026-12-24: given up as a small rest, later 7.5 m long with 14 m2 behind it, and nobody was sent (audit 2026-12-25)."""
    closed = alloc.Closed()
    assert not any(closed.reopens((3, 4), s) for s in (0.6, 0.9, 1.5, 0.6, 1.5)), 'noise at its ends is no growth'
    assert closed.reopens((3, 4), 1.7) and not closed.reopens((3, 4), 1.7), 'once, then it has to grow again'
    assert not closed.reopens((3, 4), 2.6) and closed.reopens((3, 4), 7.5)
    assert not closed.reopens((9, 9), 7.5), 'one that was long when it was given up stays given up'


def test_unknown_floor_behind_a_gap_ends_at_the_walls_of_the_hall():
    """n7_ware_v5 (Gazebo 2026-12-27): 25 m2 were expected behind a gap in the outer wall at (22.1, 7.5): all of it lies outside. The gap at (14.75, -3.15) of
    n7_ware_v3 had 4 m2 behind it, and the look found 0.5 m2 more."""
    for name, at, low, high in (('gaps_n7_ware_v5', (22.13, 7.45), 0.0, 0.1), ('gaps_n7_ware_v5', (18.93, -2.95), 1.0, 2.0),
                                ('gap_n7_ware_v3', (14.75, -3.15), alloc.HIDDEN_M2, 5.0)):
        with np.load(os.path.join(os.path.dirname(__file__), 'data', name + '.npz')) as z:
            cells, (res, x, y) = z['map'], (float(v) for v in z['info'])
        grid = alloc.OccGrid.from_msg_data(cells.ravel().tolist(), cells.shape[1], cells.shape[0], res, x, y, 25, 65)
        assert low <= alloc.HiddenFloor(grid).m2(at) <= high, (name, at)


def test_the_target_of_a_look_is_floor_not_the_inside_of_a_pallet():
    """Offline 2026-12-25: 80 % of the unknown floor within 1.2 m of 13 gaps was inside the pallets. Robots were sent to look at that, and eight looks
    brought 0.4 m2 of floor."""
    fm, i = pallet_rows()
    state, cells, rep = fm.grid.state.copy(), fm.frontiers[i].cells, fm.frontiers[i].rep
    rr, cc = np.mgrid[:state.shape[0], :state.shape[1]]
    aisle = (rr - rep[0] > -20) & (rr - rep[0] < 20) & (state == alloc.UNKNOWN) & (ndimage.label(state == alloc.UNKNOWN)[0] == ndimage.label(
        state == alloc.UNKNOWN)[0][rep[0], cells[:, 1].max() + 1])
    around, behind = (state == alloc.UNKNOWN) & (np.hypot(rr - rep[0], cc - rep[1]) <= 24), alloc.pocket(state, cells, 0.05)
    assert (around & ~aisle).sum() > 0.2 * around.sum() and behind.sum() > 100 and not (behind & ~aisle).any()
    state[rep[0] - 20:rep[0] + 20, 135:165][state[rep[0] - 20:rep[0] + 20, 135:165] == alloc.OCCUPIED] = alloc.UNKNOWN      # nobody has seen those sides
    behind = alloc.pocket(state, cells, 0.05)
    assert np.abs(np.nonzero(behind)[1] - cells[:, 1].min()).max() <= 11, 'half a metre deep, also into the pallet'
