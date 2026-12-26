"""Joint tours of the team (langrobot_mapscale/tours.py). No ROS."""
import itertools
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'langrobot_mapscale'))
import tours  # noqa: E402

HALL = np.ones((200, 400), bool)                             # 10 x 20 m, cells of 0.05 m


def plan(robots, places, floor=HALL, worth=None, offset=None):
    d = tours.Ways(floor, 0.05, (0.0, 0.0)).between(places + list(robots.values()))
    n = len(places)
    start = {r: d[n + i, :n] + (offset or {}).get(r, 0.0) for i, r in enumerate(robots)}
    return tours.share(start, d[:n, :n], worth=worth), start, d[:n, :n]


def cost(t, start, between):
    c = [tours.length(v, start[r], between) for r, v in t.items()]
    return sum(c) + tours.LONGEST * max(c)


def test_ways_go_round_a_wall_and_a_place_in_the_wall_counts_from_beside_it():
    floor = HALL.copy()
    floor[:180, 195:205] = False                             # a wall at x = 10 with a passage at y = 9 to 10
    d = tours.Ways(floor, 0.05, (0.0, 0.0)).between([(9.0, 1.0), (11.0, 1.0), (9.9, 1.0), (9.0, 1.0)])
    assert d[0, 1] == pytest.approx(16.5, abs=1.5) and d[0, 3] == 0.0 and d[0, 2] < 1.5
    floor[:, 195:205] = False
    d = tours.Ways(floor, 0.05, (0.0, 0.0)).between([(9.0, 1.0), (11.0, 1.0)])
    assert d[0, 1] == tours.FAR
    assert plan({'a': (9.0, 1.0)}, [(8.0, 1.0), (11.0, 1.0)], floor)[0] == {'a': [0]}, 'nobody can reach it: it is left out'


def test_a_place_is_left_to_the_robot_that_comes_past_it():
    """The free robot a stands 5 m from the place, b drives to a goal 1 m beside it and has 2 m to go. Before 2026-12-25 a was sent."""
    t, *_ = plan({'a': (5.0, 5.0), 'b': (11.0, 5.0)}, [(10.0, 5.0)], offset={'b': 2.0})
    assert t == {'a': [], 'b': [0]}
    t, *_ = plan({'a': (5.0, 5.0), 'b': (11.0, 5.0)}, [(10.0, 5.0)], offset={'b': 20.0})
    assert t == {'a': [0], 'b': []}, 'it has far to go before'


def test_two_robots_take_a_side_each():
    t, *_ = plan({'a': (9.0, 5.0), 'b': (11.0, 5.0)}, [(3.0, 5.0), (17.0, 5.0), (6.0, 5.0), (14.0, 5.0)])
    assert t == {'a': [2, 0], 'b': [3, 1]}


def test_a_place_that_is_not_worth_its_way_is_left_out():
    t, *_ = plan({'a': (1.0, 5.0)}, [(3.0, 5.0), (19.0, 5.0)], worth=[5.0, 5.0])
    assert t == {'a': [0]}
    t, *_ = plan({'a': (1.0, 5.0)}, [(3.0, 5.0), (5.0, 5.0)], worth=[5.0, 5.0])
    assert t == {'a': [0, 1]}, 'the second one costs only the way from the first'


@pytest.mark.parametrize('seed', range(6))
def test_close_to_the_best_plan_and_always_the_same(seed):
    rng = np.random.default_rng(seed)
    robots = {r: tuple(p) for r, p in zip('ab', rng.uniform((0, 0), (20, 10), (2, 2)), strict=True)}
    places = [tuple(p) for p in rng.uniform((0, 0), (20, 10), (5, 2))]
    t, start, between = plan(robots, places)
    assert sorted(k for v in t.values() for k in v) == list(range(5))
    best = min(cost({'a': list(o[:c]), 'b': list(o[c:])}, start, between) for o in itertools.permutations(range(5)) for c in range(6))
    assert cost(t, start, between) <= 1.08 * best
    assert plan(robots, places)[0] == t


def test_the_last_trips_must_be_worth_the_time_of_the_whole_team():
    """n7_ware_v3 (Gazebo 2026-12-26): at 275 s everything was over; robot2 drove 5.7 m, 19 s, for 8 pieces of 1737. The round ends when 30 s bring less than
    1 %: 0.58 pieces per second, 1.74 per metre of a tour (tours.S_PER_M)."""
    rate, between = 0.01 * 1737 / 30.0 * tours.S_PER_M, np.array([[0.0, 3.0], [3.0, 0.0]])
    one = {'a': np.array([5.7, tours.FAR])}
    assert tours.worth_going_on({'a': [0]}, one, between, [8.0, 0.0], 0.0, rate) == {}, 'only this robot has anything to do'
    assert tours.worth_going_on({'a': [0]}, one, between, [8.0, 0.0], 12.0, rate) == {'a': [0]}, 'a teammate works longer than that: it costs no time'
    assert tours.worth_going_on({'a': [0]}, one, between, [20.0, 0.0], 0.0, rate) == {'a': [0]}, 'it brings a lot'
    two = {'a': np.array([5.7, tours.FAR]), 'b': np.array([tours.FAR, 6.0])}
    assert tours.worth_going_on({'a': [0], 'b': [1]}, two, between, [8.0, 8.0], 0.0, rate) == {'a': [0], 'b': [1]}, 'two at the same time bring enough'
    assert tours.worth_going_on({'a': [0, 1]}, {'a': np.array([5.7, 6.0])}, between, [15.0, 3.0], 0.0, rate) == {'a': [0]}, 'the first place, not the second'
    assert tours.worth_going_on({'a': []}, one, between, [8.0, 0.0], 0.0, rate) == {}


def test_no_robot_or_no_place():
    assert tours.share({}, np.zeros((0, 0))) == {}
    assert tours.share({'a': np.zeros(0)}, np.zeros((0, 0))) == {'a': []}
    assert tours.Ways(np.zeros((20, 20), bool), 0.05, (0.0, 0.0)).between([(0.2, 0.2), (0.6, 0.6)]).min() == tours.FAR
