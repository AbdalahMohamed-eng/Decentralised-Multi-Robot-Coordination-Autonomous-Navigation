"""Picture round: has every object been photographed from enough sides, and where to go next (langrobot_mapscale/views.py). No ROS."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import pictures  # noqa: E402
import views  # noqa: E402

RES, FOV = 0.05, math.radians(61.4)
SIDES = [views.Camera(math.radians(45), FOV), views.Camera(math.radians(-45), FOV)]


def hall(w=12.0, h=8.0, boxes=(), rule='three_sides', tops=None):
    """A closed hall with boxes (x0, y0, x1, y1); its inside is free, the outside and the inside of the boxes unknown."""
    g = np.full((int(h / RES) + 8, int(w / RES) + 8), -1, np.int8)
    g[3:-3, 3:-3] = 100
    g[4:-4, 4:-4] = 0
    for x0, y0, x1, y1 in boxes:
        a = [int(round(v / RES)) + 4 for v in (y0, y1, x0, x1)]
        g[a[0]:a[1], a[2]:a[3]] = 100
        g[a[0] + 1:a[1] - 1, a[2] + 1:a[3] - 1] = -1
    return views.ViewMap(g, RES, (-4 * RES, -4 * RES), views.RULES[rule], tops)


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
    assert not vm.ready(*vm.seen(one))[wall].any()
    sides = [(x, 2.0, math.atan2(-2.0, 6.0 - x), FOV) for x in (5.2, 6.0, 6.8)]
    assert vm.ready(*vm.seen(sides))[wall].all()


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
    front = vm.ready(*vm.seen([(x, y, 0.0, FOV) for x, y in way]))[wall]
    right = vm.ready(*vm.seen([(x, y, math.radians(-45), FOV) for x, y in way]))[wall]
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
    assert len(p) >= 4 and d.min() >= views.AWAY_M and all(o['gain'] >= views.MIN_GAIN['needed'] for o in offers)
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
    vm = views.ViewMap(np.full((40, 40), -1, np.int8), RES, (0.0, 0.0), views.RULES['three_sides'])
    assert views.plan(vm, [], SIDES, [(1.0, 1.0)]) == ([], {'facets': 0, 'possible': 0, 'ready': 0, 'left': 0, 'full': 0, 'aisles': []})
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
    rule = views.RULES['three_sides']
    a, b = views.ViewMap(g, RES, (0.0, 0.0), rule), views.ViewMap(big, RES, (-300 * RES, -200 * RES), rule)
    assert b.free.size < 1.3 * a.free.size and np.allclose(a.xy, b.xy) and small.xy.size
    p, q = (views.plan(v, [], SIDES, [(2.0, 2.0)]) for v in (a, b))
    assert p[1] == q[1] and sorted(o['gain'] for o in p[0]) == sorted(o['gain'] for o in q[0])


FRONT = [views.Camera(0.0, math.radians(87.0))]


def test_one_side_two_pictures_of_a_wall_from_anywhere_are_enough():
    vm = hall(rule='one_side')
    wall = np.abs(vm.xy - (6.0, 0.0)).max(1) < 0.15
    look = (6.0, 2.0, -math.pi / 2, FOV)
    assert wall.any() and not vm.ready(*vm.seen([look]))[wall].any() and vm.ready(*vm.seen([look] * 2))[wall].all()


def test_one_side_asks_for_the_open_floor_too():
    """n7_pictures_ware1 (2026-12-24): 7 m2 of floor near the gates were missing in the 3D model, nobody had looked at them from near by."""
    vm = hall(rule='one_side')
    assert 70 <= vm.floor.sum() <= 96 and not hall().floor.any(), 'about one square per m2 of 96 m2; the old rule has none'
    count, _, _ = vm.seen([(3.0, 4.0, 0.0, FOV)])
    d = np.hypot(*(vm.xy - (3.0, 4.0)).T)
    seen = vm.floor & (count > 0)
    assert seen.any() and d[seen].min() >= views.FLOOR_NEAR_M and d[seen].max() <= views.FLOOR_FAR_M and vm.ready(count, count * 0.0, count * 0.0)[seen].all()


def test_the_offered_places_finish_the_hall_with_either_rule():
    """Going to the best place again and again ends with little left of what is possible. one_side needs fewer places although it asks for the floor too
    (26 and 37 when this was written)."""
    used = {}
    for rule in views.RULES:
        vm, w = hall(boxes=[(5.0, 3.0, 7.0, 5.0)], rule=rule), views.Wanted()
        w.use_map(vm)
        for _ in range(80):
            offers, state = views.plan(vm, w.shots, FRONT, [(2.0, 2.0)])
            if not offers:
                break
            w.saved((offers[0]['x'], offers[0]['y'], offers[0]['yaw'], FRONT[0].fov))
        assert not offers and state['ready'] >= 0.85 * state['possible']
        used[rule] = len(w.shots)
    assert used['one_side'] <= 0.8 * used['three_sides'], used


def test_a_picture_that_adds_almost_nothing_is_not_kept():
    vm, w = hall(rule='one_side'), views.Wanted()
    w.use_map(vm)
    look = (6.0, 3.0, 0.0, FRONT[0].fov)
    assert w.wants(look)
    w.saved(look)
    w.saved(look)
    assert not w.wants(look) and not w.wants((6.05, 3.0, 0.0, FRONT[0].fov)) and w.wants((6.0, 3.0, math.pi, FRONT[0].fov))


def test_a_second_picture_of_a_wall_counts_a_third():
    """Recorded pictures (2026-12-25): n7_ware2 251 -> 172, n7_fast3 499 -> 325, the 3D model from the measured depth found 2 % less."""
    vm, w = hall(rule='one_side'), views.Wanted()
    w.use_map(vm)
    looks = [(x, 3.0, t, FRONT[0].fov) for x in (2.0, 4.0, 6.0) for t in (0.0, math.pi / 2, math.pi, -math.pi / 2)]
    look = max(looks, key=lambda q: (~vm.floor[w.adds(q)]).sum())
    f = w.adds(look)
    wall = f[~vm.floor[f]]
    first = w.value(wall)
    w.saved(look)
    assert len(wall) > 0 and first == len(wall) and w.value(wall) == pytest.approx(0.34 * first)


def test_a_robot_is_not_sent_for_a_second_picture():
    """n7_fast3 2026-12-25: 56 of 100 pictures of the picture round showed only what had one already. Such drives were most of the floor driven twice."""
    vm, w = hall(boxes=[(5.0, 3.0, 7.0, 5.0)], rule='one_side'), views.Wanted()
    w.use_map(vm)
    for _ in range(80):
        offers, state = views.plan(vm, w.shots, FRONT, [(2.0, 2.0)])
        if not offers:
            break
        w.saved((offers[0]['x'], offers[0]['y'], offers[0]['yaw'], FRONT[0].fov))
    count = vm.seen(w.shots)[0]
    assert not offers and state['ready'] >= 0.85 * state['possible'] > state['full'], 'all seen, not all of it twice'
    x, y, yaw, fov = w.shots[0]
    once = (count == 1) & ~vm.floor
    assert once.sum() > 10 and np.isin(np.flatnonzero(once), np.concatenate([w.adds(s) for s in w.shots])).all(), 'a robot that passes there still takes one'
    assert views.plan(hall(rule='three_sides'), [(6.0, 2.0, -math.pi / 2, FOV)] * 2, SIDES, [(2.0, 2.0)])[0], 'three_sides sends robots as before'


def drive_past(hold_s, way=8.0, stop_s=0.0):
    """A robot drives along the middle of a hall with the wall ahead of it, five pictures a second. Its saved pictures."""
    vm, w = hall(w=16.0, rule='one_side'), views.Wanted()
    w.use_map(vm)
    sel = pictures.Selection(0.3, math.radians(15))
    best, saved = views.BestView(w, sel, hold_s), []
    for i in range(int(round((way / 0.45 + stop_s) / 0.2)) + 1):
        place = (min(2.0 + 0.09 * i, 2.0 + way), 4.0, 0.0)
        shot = (*place, FRONT[0].fov)
        if hold_s <= 0:
            got = (place, shot, i) if sel.wants(*place, lambda s=shot: w.wants(s)) else None
        else:
            got = best.offer(0.2 * i, place, shot, i)
        if got:
            best.saved(got)
            saved.append((0.2 * i, got))
    return vm, w, saved


def test_waiting_for_the_best_view_needs_fewer_pictures_for_the_same_walls():
    (vm, a, now), (_, b, waited) = drive_past(0.0, stop_s=3.0), drive_past(views.HOLD_S, stop_s=3.0)
    seen = [(vm.seen(w.shots)[0] > 0).sum() for w in (a, b)]
    assert len(waited) <= 0.8 * len(now) and seen[1] >= 0.97 * seen[0], (len(now), len(waited), seen)
    assert all(t - 0.2 * i <= views.HOLD_S + 0.41 for t, (_, _, i) in waited), 'no picture waits longer than hold_s'


def test_a_robot_that_stands_at_its_place_need_not_wait():
    vm, w = hall(rule='one_side'), views.Wanted()
    w.use_map(vm)
    best, place = views.BestView(w, pictures.Selection(0.3, math.radians(15)), 60.0), (6.0, 4.0, 0.0)
    got = [best.offer(0.2 * i, place, (*place, FRONT[0].fov), i) for i in range(6)]
    assert [g is not None for g in got].index(True) == 3 and got[3][2] == 0, 'after REST_S, although it would wait a minute for a better one'


def test_a_picture_that_waits_is_dropped_when_a_teammate_took_it():
    vm, w = hall(rule='one_side'), views.Wanted()
    w.use_map(vm)
    best, place = views.BestView(w, pictures.Selection(0.3, math.radians(15))), (6.0, 4.0, 0.0)
    shot = (*place, FRONT[0].fov)
    assert best.offer(0.0, place, shot) is None and best.waits
    w.saved(shot)
    w.saved(shot)
    assert best.offer(9.0, place, shot) is None and best.waits is None


def narrow_aisle(gap=0.9, unknown=None):
    """A rack of 6 m along the lower wall of the hall, a gap of 0.9 m behind it; the hall round it is open. unknown (x0, x1): nobody has seen this part."""
    vm = hall(16.0, 8.0, boxes=[(5.0, gap, 11.0, gap + 1.0)], rule='one_side')
    if unknown is None:
        return vm
    g = np.where(vm.occ, 100, np.where(vm.free, 0, -1))
    c = [int((v - vm.origin[0]) / RES) for v in unknown]
    g[:int((gap - vm.origin[1]) / RES), c[0]:c[1]] = -1
    return views.ViewMap(g, RES, vm.origin, views.RULES['one_side'])


def cell(vm, p):
    return int((p[1] - vm.origin[1]) / vm.res), int((p[0] - vm.origin[0]) / vm.res)


def test_a_narrow_aisle_is_passed_and_never_a_place_to_stop():
    """n7_fast1: no robot drove behind the last rack (1.0 m), 4 m of the wall were missing in the 3D model. n7_pictures_front5: one that had entered it
    at an angle could not get out."""
    vm = narrow_aisle()
    lanes = vm.aisles()
    assert len(lanes) == 2 and sorted(round(abs(math.degrees(q.yaw))) for q in lanes) == [0, 180]
    for q in lanes:
        assert np.abs(q.way[:, 1] - 0.45).max() < 0.1 and np.hypot(*np.diff(q.way, axis=0).T).max() <= views.AISLE_STEP_M + 0.01
        x0, x1 = sorted((q.entry[0], q.leave[0]))
        assert x0 < 5.0 and x1 > 11.0 and 7.0 < q.via[0] < 9.0, 'both ends lie outside, the first goal in the middle'
        assert q.unknown_m == 0.0 and (q.leave[0] > q.entry[0]) == (abs(q.yaw) < 1)
        assert vm.clear[cell(vm, q.entry)] >= views.NARROW_M[1] <= vm.clear[cell(vm, q.leave)]
    x, y = vm.places([(2.0, 4.0)]).T
    assert not ((x > 5.0) & (x < 11.0) & (y < 0.9)).any()


@pytest.mark.parametrize('unknown, open_end', [((7.5, 8.5), False), ((8.0, 15.9), True)])
def test_an_aisle_whose_middle_nobody_has_seen_is_entered_as_far_as_it_is_known(unknown, open_end):
    vm = narrow_aisle(unknown=unknown)
    q = next(q for q in vm.aisles() if abs(q.yaw) < 0.2)
    assert q.entry[0] < 5.0 and 6.0 < q.via[0] < unknown[0] and vm.clear[cell(vm, q.via)] >= views.NARROW_M[0] - 0.01, 'the first goal lies on known floor'
    assert (q.leave is None) == open_end and (open_end or q.leave[0] > 11.0 and 0.8 < q.unknown_m < 2.0)
    offers = [o for o in views.plan(vm, [], [views.Camera(0.0, math.radians(86))], [(2.0, 4.0)])[1]['aisles'] if abs(o['yaw']) < 0.2]
    assert offers[0]['open'] and [offers[0]['x'], offers[0]['y']] == offers[0]['via'], 'not to the far end before the way there is known'


def test_an_aisle_of_which_only_the_mouths_are_known_is_found():
    """Offline 2026-12-25, places 0.1 m wrong: 0.9 and 1.9 m of the aisle behind the last rack were known from its two ends, with 6.8 m between them. That was
    too short for the rule, the rests at both ends were given up, and 6 m2 of floor and the wall stayed unknown."""
    vm = narrow_aisle(unknown=(6.7, 9.6))
    found = {round(abs(math.degrees(q.yaw)), -1): q for q in vm.aisles()}
    assert set(found) == {0.0, 180.0}
    for q in found.values():
        assert q.leave is None or q.unknown_m > 2.0
        assert vm.clear[cell(vm, q.entry)] >= views.NARROW_M[1] and vm.clear[cell(vm, q.via)] >= views.NARROW_M[0] - 0.01
    door = hall(12.0, 8.0, boxes=[(6.0, 0.0, 6.3, 3.5), (6.0, 4.5, 6.3, 8.0)], rule='one_side')
    assert door.aisles() == [], 'a door is no aisle'


def test_the_aisle_of_the_run_that_missed_it():
    """The recorded map of n7_fast2 (Gazebo 2026-12-24). 0.6 m in the middle stayed unknown to the end; the rule that wanted all of it known sent nobody."""
    with np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data', 'aisle_n7_fast2.npz')) as z:
        res, x, y = (float(v) for v in z['info'])
        early, late = (views.ViewMap(z[k], res, (x, y), views.RULES['one_side']) for k in ('t350', 't685'))
    east = [q for q in early.aisles() if q.way[0][1] < 1.0]
    assert len(east) == 1 and east[0].entry[0] > 22.0 and 18.0 < east[0].via[0] < 21.0 and abs(east[0].yaw) > 3.0 and east[0].leave is None
    west = [q for q in late.aisles() if q.way[0][1] < 1.0 and abs(q.yaw) < 0.2]
    assert len(west) == 1 and west[0].entry[0] < 13.0 and 13.5 < west[0].via[0] < 18.0
    offers, state = views.plan(early, [], [views.Camera(0.0, math.radians(86))], [(23.5, 2.0)])
    assert any('from' in o and o['open'] for o in offers) and len(state['aisles']) == 1


@pytest.mark.parametrize('gap', [0.6, 1.6])
def test_too_narrow_or_wide_enough_is_no_aisle(gap):
    assert narrow_aisle(gap).aisles() == []


def test_a_dead_end_is_no_aisle():
    assert hall(16.0, 8.0, boxes=[(5.0, 0.9, 11.0, 1.9), (10.8, 0.0, 11.0, 1.0)], rule='one_side').aisles() == []


def test_the_plan_asks_for_the_wall_behind_the_rack_until_it_is_photographed():
    vm, cam = narrow_aisle(), [views.Camera(0.0, math.radians(86))]
    offers, state = views.plan(vm, [], cam, [(2.0, 4.0)])
    lanes = [o for o in offers if 'from' in o]
    assert len(lanes) == 2 and all(o['gain'] > 30 and not o['open'] for o in lanes)
    behind = (vm.xy[:, 1] < 0.1) & (vm.xy[:, 0] > 6.5) & (vm.xy[:, 0] < 9.5)
    q = vm.aisles()[0]
    shots = [(x, y, q.yaw, math.radians(86)) for x, y in q.way]
    assert vm.seen(shots)[0][behind].min() >= 1 and vm.ready(*vm.seen(shots))[behind].mean() > 0.6, 'one drive through: all seen, two thirds twice'
    again, later = views.plan(vm, shots, cam, [(2.0, 4.0)])
    assert later['ready'] > state['ready'] and later['possible'] == state['possible']
    assert sum(o['gain'] for o in again if 'from' in o) < 0.4 * sum(o['gain'] for o in lanes) and len(later['aisles']) == 2


def without(vm, squares):
    """Photos from everywhere, except those that show these squares of the floor."""
    places = [(x, y, a) for x in np.arange(0.7, 11.5, 0.7) for y in np.arange(0.7, 7.5, 0.7) for a in np.radians(range(0, 360, 45))]
    shows = np.zeros(len(places), bool)
    i, f, _, bearing = vm.visible([p[:2] for p in places])
    for k, b in zip(i[np.isin(f, squares)], bearing[np.isin(f, squares)], strict=True):
        shows[k] |= abs(float(views.wrap(b - places[k][2]))) <= math.radians(43)
    return [(*p, math.radians(86)) for p, s in zip(places, shows, strict=True) if not s]


@pytest.mark.parametrize('radius, trip', [(0.8, False), (1.3, True)])
def test_a_spot_of_floor_without_a_photo_gets_one(radius, trip):
    """n7_fast2: five squares behind the start formation had no photo: each counted like 25 cm of wall, too little for a trip or a photo in passing."""
    vm, cam = hall(rule='one_side'), [views.Camera(0.0, math.radians(86))]
    squares = np.flatnonzero(vm.floor & (np.hypot(*(vm.xy - (6.0, 4.0)).T) < radius))
    squares = squares if trip else squares[:1]
    shots = without(vm, squares)
    left = np.flatnonzero(~vm.ready(*vm.seen(shots)))
    assert set(squares) <= set(left) and vm.floor[left].all() and (len(left) >= 2 if trip else len(left) == 1), len(left)
    offers, _ = views.plan(vm, shots, cam, [(2.0, 2.0)])
    assert bool(offers) == trip, 'two squares are worth the way, one is not'
    wanted = views.Wanted()
    wanted.shots = list(shots)
    wanted.use_map(vm)
    x, y = vm.xy[squares[0]]
    assert wanted.wants((x - 2.5, y, 0.0, math.radians(86))), 'who passes by takes the photo'


def test_what_a_teammate_is_on_its_way_to_photograph_is_not_offered_again():
    """Gazebo runs of 2026-12-24 and 25: 2 to 6 times per run two robots were on their way to photograph pieces less than 2 m apart."""
    vm, cam = hall(boxes=[(5, 3, 7, 5)]), [views.Camera(0.0, 1.5)]
    offers, state = views.plan(vm, [], cam, [(2.0, 2.0)], 40)
    first = offers[0]
    soon = [(first['x'], first['y'], first['yaw'], 1.5)]
    rest, same = views.plan(vm, [], cam, [(2.0, 2.0)], 40, soon)
    assert {k: v for k, v in same.items() if k != 'aisles'} == {k: v for k, v in state.items() if k != 'aisles'}        # nothing is photographed yet
    taken, _ = views.plan(vm, soon, cam, [(2.0, 2.0)], 40)
    assert rest == taken and rest != offers


def test_a_photo_that_a_teammate_has_taken_meanwhile_adds_nothing_any_more():
    vm, cams = hall(rule='one_side'), [views.Camera(0.0, FOV)]
    offers, _ = views.plan(vm, [], cams, [(2.0, 2.0)])
    a, b = ((o['x'], o['y'], o['yaw']) for o in offers[:2])
    both = views.still_adds(vm, [], cams, [a, b])
    assert all(o['gain'] - 0.1 <= g <= 1.3 * o['gain'] for o, g in zip(offers, both, strict=False))      # a little more: seen at the very edge
    half = (a[0], a[1], a[2] + FOV / 2, FOV)                                    # it looked a little past the place: half of it is still missing
    assert 1.0 < views.still_adds(vm, [half], cams, [a])[0] < 0.8 * both[0]
    taken = views.still_adds(vm, [(*a, FOV)], cams, [a, b])
    assert taken[0] == 0.0 and taken[1] > 4
    assert views.still_adds(vm, [], cams, []) == []


def test_small_rests_are_not_worth_a_trip_when_every_photo_is_kept():
    """Offline 2026-12-26: with every photo kept only small rests are left, and robots drove to them one by one."""
    vm = hall()
    few, many = (views.plan(vm, [], SIDES, [(2.0, 2.0)], 40, least=views.MIN_GAIN[r])[0] for r in ('all', 'needed'))
    assert 0 < len(few) < len(many) and min(o['gain'] for o in few) >= views.MIN_GAIN['all'] > min(o['gain'] for o in many)


D455 = dict(lens_m=0.35, up=math.radians(15.0), fov=1.5184, shape=(640, 400))


def test_the_top_of_a_wall_is_in_the_picture_only_from_far_enough():
    """Against the camera model itself: a point 5 m high, straight ahead, just before and just after Tops.near; and its depth at Tops.far."""
    tops, lens = views.tops(5.0, **D455), pictures.intrinsics(640, 400, 1.5184)
    assert tops.near == pytest.approx(4.54, abs=0.02) and tops.far == pytest.approx(6.0, abs=0.02)

    def row_and_depth(away):
        depth = math.cos(D455['up']) * away + math.sin(D455['up']) * 4.65
        above = -math.sin(D455['up']) * away + math.cos(D455['up']) * 4.65
        return lens['cy'] - lens['fl_y'] * above / depth, depth
    assert row_and_depth(tops.near - 0.05)[0] < 0 < row_and_depth(tops.near + 0.05)[0]
    assert row_and_depth(tops.far)[1] == pytest.approx(views.TOP_FAR_M)
    assert views.tops(0.0, **D455) is None and views.tops(0.3, **D455) is None, 'no height given, or none above the camera'
    assert views.tops(9.0, **D455) is None, 'from nowhere: where the top is in the picture its depth is not used any more'


def test_only_the_outer_walls_have_a_top():
    vm = hall(boxes=[(5.0, 3.0, 7.0, 5.0)], rule='one_side', tops=views.tops(5.0, **D455))
    x, y = vm.xy[vm.top].T
    inside = (np.abs(x - 6.0) < 1.5) & (np.abs(y - 4.0) < 1.5)
    assert not inside.any() and vm.top.sum() > 0.9 * 4 * (12 + 8)          # a facet per 0.25 m of 40 m
    assert not (vm.top & vm.floor).any() and not hall(rule='one_side').top.any()


def test_a_wall_photographed_from_near_still_needs_its_top():
    """n7_fact_dc3 (Gazebo 2026-12-26): every wall was ready, from 0.6 to 4 m away, and 15 % of what is higher than 3.5 m was on no photo."""
    cam = [views.Camera(0.0, 1.5184)]
    old, new = (hall(16.0, 12.0, rule='one_side', tops=t) for t in (None, views.tops(5.0, **D455)))

    def follow(vm, shots):
        while offers := views.plan(vm, shots, cam, [(8.0, 6.0)], 40, least=8)[0]:
            shots = [*shots, *((o['x'], o['y'], o['yaw'], 1.5184) for o in offers)]
            assert len(shots) < 60
        return shots

    def share(shots):
        return float((new.seen(shots)[0][new.top] > 0).mean())
    near = follow(old, [])
    more = follow(new, near)
    early = views.plan(new, near, cam, [(8.0, 6.0)], 40, least=8, top_worth=views.TOP_EARLY)[0]
    assert 0 < len(early) < len(views.plan(new, near, cam, [(8.0, 6.0)], 40, least=8)[0]), 'while the team explores only for twice as much wall'
    assert share(near) < 0.75 and share(more) > 0.9, (share(near), share(more))           # rests of less than 8 facets (2 m) are not worth a trip


def test_the_way_to_a_wall_counts_along_the_picture():
    """At the edge of the picture a wall 6 m away is only 4.4 m ahead: its top is above the picture there too."""
    vm = hall(16.0, 12.0, rule='one_side', tops=views.Tops(4.54, 6.0))
    count = vm.seen([(8.0, 5.2, -math.pi / 2, 1.5184)])[0]
    south = vm.top & (vm.xy[:, 1] < 0.1)
    assert count[south & (np.abs(vm.xy[:, 0] - 8.0) < 2.0)].all(), '5.2 m ahead'
    turned = vm.seen([(8.0, 5.2, -math.pi / 2 + math.radians(35), 1.5184)])[0]
    assert not turned[south & (np.abs(vm.xy[:, 0] - 8.0) < 0.5)].any(), '5.2 m away, but only 4.3 m along the picture'
