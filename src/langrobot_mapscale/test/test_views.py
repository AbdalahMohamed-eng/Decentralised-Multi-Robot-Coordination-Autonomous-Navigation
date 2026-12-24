"""Picture round: has every object been photographed from enough sides, and where to go next (langrobot_mapscale/views.py). No ROS."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import views  # noqa: E402

RES, FOV = 0.05, math.radians(61.4)
SIDES = [views.Camera(math.radians(45), FOV), views.Camera(math.radians(-45), FOV)]


def hall(w=12.0, h=8.0, boxes=()):
    """A closed hall with boxes (x0, y0, x1, y1); its inside is free, the outside and the inside of the boxes unknown."""
    g = np.full((int(h / RES) + 8, int(w / RES) + 8), -1, np.int8)
    g[3:-3, 3:-3] = 100
    g[4:-4, 4:-4] = 0
    for x0, y0, x1, y1 in boxes:
        a = [int(round(v / RES)) + 4 for v in (y0, y1, x0, x1)]
        g[a[0]:a[1], a[2]:a[3]] = 100
        g[a[0] + 1:a[1] - 1, a[2] + 1:a[3] - 1] = -1
    return views.ViewMap(g, RES, (-4 * RES, -4 * RES))


def test_facets_look_outward():
    vm = hall(boxes=[(5.0, 3.0, 7.0, 5.0)])
    near = np.abs(vm.xy - (5.0, 4.0)).max(1) < 0.2                  # the left side of the box
    assert near.any() and np.allclose(np.abs(np.degrees(vm.normal[near])), 180.0, atol=5)
    south = np.abs(vm.xy - (6.0, 0.0)).max(1) < 0.2                 # a wall of the hall
    assert south.any() and np.allclose(np.degrees(vm.normal[south]), 90.0, atol=5)


def test_three_pictures_from_one_place_are_not_enough():
    vm = hall()
    wall = np.abs(vm.xy - (6.0, 0.0)).max(1) < 0.15
    one = [(6.0, 2.0, -math.pi / 2, FOV)] * 5
    assert not views.ready(*vm.seen(one))[wall].any()
    sides = [(x, 2.0, math.atan2(-2.0, 6.0 - x), FOV) for x in (5.2, 6.0, 6.8)]
    assert views.ready(*vm.seen(sides))[wall].all()


def test_nothing_is_seen_through_an_object_or_from_behind_or_too_far():
    vm = hall(boxes=[(5.0, 3.0, 7.0, 5.0)])
    count, _, _ = vm.seen([(4.0, 4.0, 0.0, FOV)])
    assert count[np.abs(vm.xy - (5.0, 4.0)).max(1) < 0.2].all()
    assert not count[np.abs(vm.xy - (7.0, 4.0)).max(1) < 0.2].any() and not count[vm.xy[:, 0] > 7.5].any()
    assert not count[vm.xy[:, 0] < 4.0].any()                      # behind the camera


def test_driving_past_with_side_cameras_is_enough_and_with_a_front_camera_is_not():
    """The reason for the mount (ADR 0005): a wall that is passed at 1.5 m."""
    vm = hall()
    way = [(x, 1.5) for x in np.arange(2.0, 10.0, 0.3)]
    wall = (vm.xy[:, 1] < 0.1) & (np.abs(vm.xy[:, 0] - 6.0) < 1.5)
    front = views.ready(*vm.seen([(x, y, 0.0, FOV) for x, y in way]))[wall]
    right = views.ready(*vm.seen([(x, y, math.radians(-45), FOV) for x, y in way]))[wall]
    assert right.all() and not front.any()


def test_following_the_offers_completes_the_hall():
    vm = hall(boxes=[(5.0, 3.0, 7.0, 5.0)])
    shots, start = [], views.plan(vm, [], SIDES, [(2.0, 2.0)])[1]
    assert start['ready'] == 0 and start['possible'] > 0.9 * start['facets']
    for _ in range(80):
        offers, state = views.plan(vm, shots, SIDES, [(2.0, 2.0)])
        if not offers:
            break
        o = offers[0]
        shots += [(o['x'], o['y'], o['yaw'] + c.yaw, c.fov) for c in SIDES]
    assert not offers and state['ready'] >= 0.9 * state['possible']


def test_offers_keep_apart_and_have_room():
    vm = hall(boxes=[(5.0, 3.0, 7.0, 5.0)])
    offers, _ = views.plan(vm, [], SIDES, [(2.0, 2.0)])
    p = np.array([(o['x'], o['y']) for o in offers])
    d = np.hypot(*(p[:, None] - p[None]).transpose(2, 0, 1)) + 99 * np.eye(len(p))
    assert len(p) >= 4 and d.min() >= views.AWAY_M and all(o['gain'] >= views.MIN_GAIN for o in offers)
    c = [vm.clear[int((y + 4 * RES) / RES), int((x + 4 * RES) / RES)] for x, y in p]
    assert min(c) >= views.PLACE_CLEAR_M - RES


def test_a_car_must_be_able_to_leave():
    """fastsim 2026-12-23: places with the nose at a rack were offered for ever and refused for ever."""
    vm = hall(12.0, 8.0, boxes=[(3.0, 3.0, 9.0, 4.0), (3.0, 5.4, 9.0, 6.4)])          # an aisle of 1.4 m
    ok = vm.can_leave([(6.0, 4.7)])[0]
    east, north = 0, views.HEADINGS // 4
    assert ok[east] and ok[views.HEADINGS // 2] and not ok[north] and not ok[3 * north]
    assert vm.can_leave([(1.5, 1.5)])[0].any()


def test_unreachable_rooms_are_not_asked_for():
    vm = hall(12.0, 8.0, boxes=[(5.8, 0.0, 6.2, 8.0)])               # a wall without a door
    offers, state = views.plan(vm, [], SIDES, [(2.0, 2.0)])
    assert offers and all(o['x'] < 5.8 for o in offers) and state['possible'] < 0.6 * state['facets']


def test_empty_map_and_no_robot():
    vm = views.ViewMap(np.full((40, 40), -1, np.int8), RES, (0.0, 0.0))
    assert views.plan(vm, [], SIDES, [(1.0, 1.0)]) == ([], {'facets': 0, 'possible': 0, 'ready': 0, 'left': 0})
    assert views.plan(hall(), [], SIDES, [])[0] == []


@pytest.mark.parametrize('n', [0, 1, 700])
def test_many_pictures_at_once(n):
    s = np.tile([[6.0, 2.0, -math.pi / 2, FOV]], (n, 1))
    vm = hall()
    assert vm.seen(s)[0].max() == n


def test_only_pictures_that_add_something_are_wanted():
    vm, w = hall(), views.Wanted()
    a, b, c = (4.6, 2.0, -math.pi / 2, FOV), (6.0, 2.0, -math.pi / 2, FOV), (6.0, 4.0, 0.0, math.radians(1.0))
    assert w.wants(c)                                              # no map yet: everything
    w.saved(a)                                                     # and what was saved then counts later
    w.use_map(vm)
    assert w.wants(a) and not w.wants(c)                           # c sees no surface within 4 m
    w.saved(a)
    w.saved(a)
    assert not w.wants(a) and w.wants(b)                           # the third from one place was enough there, another side is missing
    for _ in range(3):
        w.saved(b)
    left = (views.wrap(0.0), w.state[0].copy())
    w.use_map(vm)                                                  # a new map: the same count from the list of the saved pictures
    assert (w.state[0] == left[1]).all() and not w.wants(a) and not w.wants(b)


def test_what_the_planner_asks_for_is_wanted():
    """Otherwise a robot is sent to a place again and again, and the picture is never saved."""
    vm, w, front = hall(boxes=[(5.0, 3.0, 7.0, 5.0)]), views.Wanted(), [views.Camera(0.0, math.radians(87.0))]
    w.use_map(vm)
    for n in range(200):
        offers, state = views.plan(vm, w.shots, front, [(2.0, 2.0)])
        if not offers:
            break
        shot = (offers[0]['x'], offers[0]['y'], offers[0]['yaw'], front[0].fov)
        assert w.wants(shot), (n, offers[0])
        w.saved(shot)
    assert not offers and state['ready'] >= 0.9 * state['possible']


def test_the_unknown_round_the_hall_changes_nothing():
    """The planner's map is five times larger than the hall."""
    small = hall(boxes=[(5.0, 3.0, 7.0, 5.0)])
    g = np.full((168, 248), -1, np.int8)
    g[3:-3, 3:-3], g[4:-4, 4:-4] = 100, 0
    big = np.full((900, 900), -1, np.int8)
    big[200:368, 300:548] = g
    a, b = views.ViewMap(g, RES, (0.0, 0.0)), views.ViewMap(big, RES, (-300 * RES, -200 * RES))
    assert b.free.size < 1.3 * a.free.size and np.allclose(a.xy, b.xy) and small.xy.size
    p, q = (views.plan(v, [], SIDES, [(2.0, 2.0)]) for v in (a, b))
    assert p[1] == q[1] and sorted(o['gain'] for o in p[0]) == sorted(o['gain'] for o in q[0])
