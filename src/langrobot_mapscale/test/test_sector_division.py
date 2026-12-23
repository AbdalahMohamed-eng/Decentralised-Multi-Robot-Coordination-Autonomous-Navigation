"""Unit tests for langrobot_mapscale/sector_division.py (pure, no ROS). Spec: docs/features/sector-division.md,
phase 2. Deterministic: fixed grids of test points, no randomness."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'langrobot_mapscale'))
import sector_division as sd  # noqa: E402


def column(n, x0=18.6, y0=9.0, gap=2.7, heading=0.0):
    """The assembled column: robot1 (leader) in front, the others behind it along -heading."""
    c, s = math.cos(heading), math.sin(heading)
    return [(x0 - k * gap * c, y0 - k * gap * s, heading) for k in range(n)]


def names(n):
    return [f'robot{i + 1}' for i in range(n)]


def make(n, heading=0.0):
    return sd.Division(column(n, heading=heading), 0, names(n))


def grid_points(div, u_lo, u_hi, v_lo, v_hi, step=0.37):
    """Formation-frame grid mapped to x, y (step not a divisor of the cuts, so points land near every edge)."""
    pts, u = [], u_lo
    while u <= u_hi:
        v = v_lo
        while v <= v_hi:
            pts.append(div.frame.xy(u, v))
            v += step
        u += step
    return pts


# ------------------------------------------------------------ bands
@pytest.mark.parametrize('k', [1, 2, 3, 4])
@pytest.mark.parametrize('u_rear,u_front', [(-20.0, 5.0), (-3.3, 17.9), (-31.7, 0.4)])
def test_equal_contiguous_bands_cover_L_exactly(k, u_rear, u_front):
    edges = sd.band_edges(u_rear, u_front, k)
    assert edges[0] is None and edges[-1] is None
    widths = sd.band_widths(u_rear, u_front, edges)
    assert len(widths) == k
    assert sum(widths) == pytest.approx(u_front - u_rear)
    for w in widths:
        assert w == pytest.approx((u_front - u_rear) / k)
    inner = edges[1:-1]
    assert inner == sorted(inner)


def test_band_edges_rejects_inverted_stretch():
    with pytest.raises(ValueError):
        sd.band_edges(5.0, 1.0, 4)


def test_timeout_fallback_back_band_open_no_gap():
    div = make(7)
    div.divide(None, 6.0)
    assert div.edges[0] is None and div.edges[1] == pytest.approx(div.u_known_rear)
    widths = sd.band_widths(div.u_known_rear, 6.0, div.edges)
    assert widths[0] == pytest.approx(0.0)                                   # the back band is all behind
    for w in widths[1:]:
        assert w == pytest.approx((6.0 - div.u_known_rear) / 3)
    for x, y in grid_points(div, -60.0, 40.0, -15.0, 15.0, 0.83):
        div.region_of_point(x, y)                                            # raises if 0 or 2 regions


# ------------------------------------------------------------ regions
@pytest.mark.parametrize('n', [1, 2, 3, 4, 5, 6, 7])
@pytest.mark.parametrize('heading', [0.0, 1.1, math.pi])
def test_every_point_in_exactly_one_region(n, heading):
    div = make(n, heading)
    div.divide(-25.0, 9.0, v_split=-1.4)
    for x, y in grid_points(div, -40.0, 25.0, -12.0, 12.0):
        div.region_of_point(x, y)


@pytest.mark.parametrize('n', [1, 2, 3, 4, 5, 6, 7])
def test_each_robot_exactly_one_region(n):
    div = make(n)
    div.divide(-25.0, 9.0)
    for r in names(n):
        assert len(div.regions_of_robot(r)) == 1, (r, div.regions_of_robot(r))


def test_seven_robots_layout():
    div = make(7)
    div.divide(-24.0, 8.0, v_split=0.5)
    got = {div.regions_of_robot(r)[0]: r for r in names(7)}
    assert got == {'band 1, left': 'robot6', 'band 1, right': 'robot7', 'band 2, left': 'robot4',
                   'band 2, right': 'robot5', 'band 3, left': 'robot2', 'band 3, right': 'robot3',
                   'band 4, left': 'robot1'}
    assert div.regions['band 4, right']['owner'] == sd.FREE
    assert div.label('band 2, right') == 'Robot 5 - band 2, right'
    assert div.label('band 4, right') == 'free - band 4, right'


def test_small_teams():
    two = make(2)
    two.divide(-10.0, 5.0)
    assert two.regions_of_robot('robot2') == ['band 1'] and two.regions['band 1']['side'] == 'both'
    assert two.regions_of_robot('robot1') == ['band 2, left']
    three = make(3)
    three.divide(-10.0, 5.0)
    assert sorted(three.regions_of_robot('robot2') + three.regions_of_robot('robot3')) == \
        ['band 1, left', 'band 1, right']
    assert three.regions_of_robot('robot3') == ['band 1, right']             # higher-numbered takes the right
    one = make(1)
    one.divide(-10.0, 5.0)
    assert one.regions_of_robot('robot1') == ['band 1'] and len(one.regions) == 1


def test_four_robots_leftover_single_takes_whole_band():
    div = make(4)
    div.divide(-12.0, 6.0)
    assert div.regions_of_robot('robot2') == ['band 2'] and div.regions['band 2']['side'] == 'both'


def test_uneven_stretch_still_equal_bands():
    div = make(7)
    div.divide(-3.1, 41.7)
    w = sd.band_widths(-3.1, 41.7, div.edges)
    assert w == pytest.approx([44.8 / 4] * 4)


# ------------------------------------------------------------ lateral split
def test_split_is_middle_of_reported_width():
    reports = [(0.0, 2.0, 9.0), (0.3, 6.5, 3.0), (-0.2, None, 10.0)]   # left 2.0, 6.8; right -9.0, -2.7, -10.2
    v, left, right = sd.lateral_split(reports)
    assert left == pytest.approx(6.8) and right == pytest.approx(-10.2)
    assert v == pytest.approx((6.8 - 10.2) / 2)


def test_split_drops_max_range_readings_and_missing_side():
    v, left, right = sd.lateral_split([(0.0, 12.0, 3.0)])                    # 12 m = LiDAR max range: no wall
    assert left is None and right == pytest.approx(-3.0) and v is None


def test_split_used_by_regions():
    div = make(7)
    div.divide(-20.0, 8.0, v_split=-3.0)
    assert div.region_of_point(*div.frame.xy(-15.0, -2.0)) == 'band 1, left'    # left of the split, though v < 0
    assert div.region_of_point(*div.frame.xy(-15.0, -3.5)) == 'band 1, right'
    div.divide(-20.0, 8.0)                                                   # None keeps the last split
    assert div.v_split == -3.0


# ------------------------------------------------------------ frontiers and dispatch
def test_select_frontier_own_region_inner_margin_first():
    div = make(7)
    div.divide(-24.0, 8.0, v_split=0.0)
    f = [div.frame.xy(-20.0, 4.0), div.frame.xy(-21.0, 0.6), div.frame.xy(-20.0, -0.3), div.frame.xy(5.0, 1.0)]
    assert div.select_frontier('robot6', f) == 1                             # band 1 left, nearest the split
    assert div.select_frontier('robot7', f) == 2                             # band 1 right
    assert div.select_frontier('robot1', f) == 3                             # band 4 left
    assert div.select_frontier('robot4', f) is None                          # nothing in band 2 left


def test_never_another_robots_region():
    div = make(7)
    div.divide(-24.0, 8.0, v_split=0.7)
    pts = grid_points(div, -30.0, 15.0, -8.0, 8.0, 0.9)
    for r in names(7):
        i = div.select_frontier(r, pts)
        assert i is not None
        assert div.regions[div.region_of_point(*pts[i])]['owner'] == r


def test_dispatch_largest_uncovered_including_free_side():
    div = make(7)
    div.divide(-24.0, 8.0)
    unknown = {n: 1.0 for n in div.regions}
    unknown['band 4, right'] = 50.0
    assert div.dispatch('robot6', unknown, done={'band 1, left'}) == 'band 4, right'
    assert div.regions['band 4, right']['owner'] == 'robot6'                 # the free side has an owner now
    unknown['band 4, right'] = 0.0
    unknown['band 2, left'] = 30.0
    assert div.dispatch('robot7', unknown, done={'band 1, left', 'band 1, right'}) == 'band 2, left'
    assert div.robots_of_region('band 2, left') == ['robot4', 'robot7']
    assert div.dispatch('robot5', unknown, done=set(div.regions)) is None    # everything done: mission ends


def test_redivision_keeps_free_side_owner_and_counts():
    div = make(7)
    div.divide(-5.0, 3.0)
    div.dispatch('robot3', {'band 4, right': 9.0}, done={'band 3, right'})
    div.divide(-24.0, 8.0, v_split=1.0)
    assert div.regions['band 4, right']['owner'] == 'robot3'
    assert sd.redivision_due(0, 1) and not sd.redivision_due(1, 1) and sd.redivision_due(1, 2)


def test_unknown_area_by_region():
    div = make(3)
    div.divide(-10.0, 5.0)
    cells = [div.frame.xy(-12.0, 1.0), div.frame.xy(-12.0, 1.0), div.frame.xy(4.0, -2.0)]
    a = sd.unknown_area_by_region(div, cells, 0.0025)
    assert a['band 1, left'] == pytest.approx(0.005) and a['band 2, right'] == pytest.approx(0.0025)


# ------------------------------------------------------------ ends
def test_provisional_and_measured_ends():
    assert sd.provisional_ends(0.0, 7.5, -16.2, 4.0) == (pytest.approx(-20.2), pytest.approx(7.5))
    # nothing seen ahead = at least the LiDAR range (was 0.0 before the 2026-12-20 depot-run fix)
    assert sd.provisional_ends(0.0, None, -16.2, None) == (None, sd.LIDAR_MAX_RANGE_M)
    u_start = {'robot6': -13.5, 'robot7': -16.2}
    rear, front = sd.measured_ends(2.0, 6.0, {'robot6': 9.0, 'robot7': 3.0}, u_start)
    assert rear == pytest.approx(-22.5) and front == pytest.approx(8.0)     # the farther of the two reports
    assert sd.measured_ends(2.0, 6.0, {'robot6': None}, u_start)[0] is None
