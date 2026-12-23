"""strategy:=sector_bias (langrobot_mapscale.sector_bias): the leader's sector plan as a fading cost term.

ROS-free unit tests. UNVERIFIED IN GAZEBO: these check the arithmetic only, not exploration behaviour."""
import math
import os
import random
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import sector_bias as sb  # noqa: E402
import sectors  # noqa: E402

NAMES7 = [f'robot{i}' for i in range(1, 8)]
# config/start_layouts.yaml warehouse 'formation' (7-robot column, heading 0, leader = slot 0 at the front)
COLUMN7 = [(18.6, 9.0, 0.0), (15.9, 9.0, 0.0), (13.2, 9.0, 0.0), (10.5, 9.0, 0.0), (7.8, 9.0, 0.0), (5.1, 9.0, 0.0),
           (2.4, 9.0, 0.0)]


def column_plan(n=7):
    return sectors.plan(COLUMN7[:n], 0, NAMES7[:n])


def test_weight_fades_linearly_to_zero_and_stays_zero():
    assert sb.weight(-5.0, 20.0, 120.0) == 20.0          # before the team start: full bias
    assert sb.weight(0.0, 20.0, 120.0) == 20.0
    assert sb.weight(60.0, 20.0, 120.0) == pytest.approx(10.0)
    assert sb.weight(120.0, 20.0, 120.0) == 0.0
    assert sb.weight(500.0, 20.0, 120.0) == 0.0


@pytest.mark.parametrize('bias_m, fade_s', [(-1.0, 120.0), (20.0, 0.0), (20.0, -3.0)])
def test_invalid_parameters_are_refused(bias_m, fade_s):
    with pytest.raises(ValueError):
        sb.weight(0.0, bias_m, fade_s)
    with pytest.raises(ValueError):
        sb.SectorBias(column_plan(), bias_m, fade_s)


def test_zero_bias_is_plain_coop():
    bias = sb.SectorBias(column_plan(), bias_m=0.0)
    ranked = {0: (5.0, (1.0, 2.0, 0.0)), 1: (7.0, (3.0, 4.0, 0.0))}
    out, pen = bias.apply('robot1', ranked, [(30.0, 9.0), (-20.0, 9.0)], 0.0)
    assert out == ranked and pen == {0: 0.0, 1: 0.0}


@pytest.mark.parametrize('n', [2, 3, 4, 7])
def test_outside_is_zero_exactly_in_the_robots_own_sector(n):
    """Consistent with the hard partition: outside_fraction == 0 iff sectors.sector_index is the robot's sector."""
    frame = (10.5, 9.0, 0.7)
    rng = random.Random(4)                                # fixed seed: deterministic
    width = 2 * math.pi / n
    for _ in range(2000):
        a, r = rng.uniform(-math.pi, math.pi), rng.uniform(0.5, 30.0)
        rel = sectors.wrap(a - frame[2])
        if min(abs(sectors.wrap(rel - (k + 0.5) * width)) for k in range(n)) < 1e-6:
            continue                                      # exactly on a boundary: either side is acceptable
        x, y = frame[0] + r * math.cos(a), frame[1] + r * math.sin(a)
        home = sectors.sector_index(x, y, frame, n)
        for s in range(n):
            f = sb.outside_fraction(x, y, frame, n, s)
            assert 0.0 <= f <= 1.0
            assert (f == 0.0) == (s == home)


@pytest.mark.parametrize('n', [2, 4, 7])
def test_outside_is_one_straight_opposite_and_grows_with_angle(n):
    frame = (0.0, 0.0, 0.0)
    assert sb.outside_fraction(-10.0, 0.0, frame, n, 0) == pytest.approx(1.0)   # sector 0 = ahead; this is behind
    width = 2 * math.pi / n
    angles = [width / 2 + k * (math.pi - width / 2) / 5 for k in range(1, 6)]
    vals = [sb.outside_fraction(10 * math.cos(a), 10 * math.sin(a), frame, n, 0) for a in angles]
    assert vals == sorted(vals) and vals[-1] == pytest.approx(1.0)


def test_one_robot_and_unknown_robot_get_no_penalty():
    assert sb.outside_fraction(-10.0, 0.0, (0.0, 0.0, 0.0), 1, 0) == 0.0
    bias = sb.SectorBias(column_plan())
    assert bias.penalties('robot9', [(-50.0, 9.0)], 0.0) == [0.0]


def test_at_the_start_the_robot_prefers_its_own_sector_and_after_the_fade_the_cheaper_frontier():
    """Two frontiers: one in the leader's (robot1, FRONT) sector, one straight behind the formation that is 5 m cheaper.
    At t = 0 the own-sector frontier ranks first; once the bias has faded, the cheaper one does (= coop)."""
    plan = column_plan()
    assert plan['robot_sector']['robot1'] == 0
    bias = sb.SectorBias(plan, bias_m=20.0, fade_s=120.0)
    centroids = [(30.0, 9.0), (-10.0, 9.0)]                # ahead of / behind the column centre (10.5, 9.0)
    ranked = {0: (15.0, (25.0, 9.0, 0.0)), 1: (10.0, (-5.0, 9.0, math.pi))}
    early, pen = bias.apply('robot1', ranked, centroids, 0.0)
    assert pen[0] == 0.0 and pen[1] == pytest.approx(20.0)
    assert min(early, key=lambda i: early[i][0]) == 0
    late, pen = bias.apply('robot1', ranked, centroids, 120.0)
    assert late == ranked and set(pen.values()) == {0.0}
    assert min(late, key=lambda i: late[i][0]) == 1
    assert bias.faded(120.0) and not bias.faded(119.0)


def test_nothing_is_removed_and_goals_are_unchanged():
    bias = sb.SectorBias(column_plan())
    centroids = [(30.0, 9.0), (-10.0, 9.0), (10.5, 30.0)]
    ranked = {0: (1.0, (1.0, 1.0, 0.0)), 2: (2.0, (2.0, 2.0, 0.0))}   # frontier 1 not reachable for this robot
    out, pen = bias.apply('robot3', ranked, centroids, 10.0)
    assert set(out) == set(ranked) == set(pen)
    assert all(out[i][1] == ranked[i][1] for i in ranked)
    assert all(out[i][0] >= ranked[i][0] for i in ranked)


@pytest.mark.parametrize('n', [2, 7])
def test_every_robot_has_a_sector_in_the_column_plan(n):
    """The bias needs a sector per robot; sectors.plan gives one for the warehouse column at n = 2 and n = 7."""
    bias = sb.SectorBias(column_plan(n))
    assert sorted(bias.robot_sector) == NAMES7[:n]
    assert sorted(bias.robot_sector.values()) == list(range(n))
