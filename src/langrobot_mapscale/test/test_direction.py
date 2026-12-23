"""The leader's choice between a vertical and a horizontal division (langrobot_mapscale/direction.py, sector_division.DivisionPlan). Pure, no ROS."""
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale'), os.path.join(HERE, '..', 'eval')]
import bands  # noqa: E402
import direction as D  # noqa: E402
import direction_check as dc  # noqa: E402
import sector_division as sd  # noqa: E402

START = [(-0.8 * i, 0.0, 0.0) for i in range(7)]
NAMES = [f'robot{i}' for i in range(1, 8)]


def poses(start=START):
    return dict(zip(NAMES, start, strict=True))


def lanes(start=START, ends=(-7.8, 22.2), sides=(-6.5, 8.4)):
    d = sd.Division(list(start), 0, NAMES[:len(start)])
    d.divide_horizontal(*ends, *sides, dict(zip(NAMES, start, strict=False)))
    return d


def plan(way='auto', front=22.2, rear=-7.8, right=-6.5, left=8.4, **kw):
    """A plan whose measurements are in; _divide is called as DivisionPlan does after the measuring."""
    p = sd.DivisionPlan(START, 0, NAMES, div_direction=way, **kw)
    p.v_right, p.v_left = right, left
    p.extent = {n: {'v': 0.0, 'left': 8.4, 'right': 6.5} for n in NAMES}
    p._divide(rear, front, 1.0, poses())
    return p


# ---------------------------------------------------------------- geometry
def test_turned_frame_is_the_same_plane():
    f = bands.Frame(1.0, 2.0, 0.3)
    g = D.turned_frame(f)
    for x, y in ((0.0, 0.0), (3.0, -4.0), (10.0, 7.0)):
        u, v = f.uv(x, y)
        assert g.uv(x, y) == pytest.approx((v, -u))
        assert g.xy(*g.uv(x, y)) == pytest.approx((x, y))


def test_lanes_cover_every_point_once():
    d = lanes()
    assert len(d.regions) == 8 and d.direction == 'horizontal'
    for x in range(-12, 28, 2):
        for y in range(-12, 14, 2):
            d.region_of_point(x + 0.013, y + 0.017)                 # raises when a point is in no region or in two


def test_lanes_give_every_robot_one_region_and_leave_one_free():
    d = lanes()
    owners = [r['owner'] for r in d.regions.values()]
    assert sorted(o for o in owners if o != sd.FREE) == NAMES and owners.count(sd.FREE) == 1
    assert [r['free_side'] for r in d.regions.values()] == [o == sd.FREE for o in owners]


@pytest.mark.parametrize('n', [2, 3, 4, 5, 6, 7])
def test_every_team_size_can_be_divided_into_lanes(n):
    d = lanes(START[:n])
    assert sorted(o for o in (r['owner'] for r in d.regions.values()) if o != sd.FREE) == NAMES[:n]


def test_rear_and_front_half_are_where_their_names_say():
    d = lanes()
    assert 'rear' in d.region_of_point(-6.0, 0.0) and 'front' in d.region_of_point(20.0, 0.0)


def test_assign_is_the_best_of_all_assignments():
    import itertools
    import random
    rng = random.Random(3)
    for _ in range(20):
        cost = [[rng.uniform(0, 9) for _ in range(5)] for _ in range(4)]
        best = min(sum(cost[i][k] ** 2 for i, k in enumerate(p)) for p in itertools.permutations(range(5), 4))
        got = D.assign(cost)
        assert len(set(got)) == 4 and sum(cost[i][k] ** 2 for i, k in enumerate(got)) == pytest.approx(best)


def test_assign_refuses_too_few_regions():
    with pytest.raises(ValueError, match='3 robots but only 2 regions'):
        D.assign([[1.0, 2.0]] * 3)


def test_a_horizontal_division_needs_measured_walls():
    d = sd.Division(START, 0, NAMES)
    with pytest.raises(ValueError, match='both ends'):
        d.divide_horizontal(None, 20.0, -5.0, 5.0, poses())


# ---------------------------------------------------------------- estimate and choice
def test_one_long_lane_beats_a_block_that_needs_two_passes():
    lane, block = D.region_time((0.0, 0.0), (0.0, 15.0, 0.0, 3.75)), D.region_time((0.0, 0.0), (0.0, 7.5, 0.0, 7.5))
    assert lane < block


def test_the_way_to_a_region_counts():
    b = (10.0, 20.0, 0.0, 4.0)
    assert D.region_time((0.0, 0.0), b) - D.region_time((10.0, 0.0), b) == pytest.approx(10.0 / D.WAY_MPS)


def test_the_shorter_estimate_wins_and_a_tie_goes_to_the_lanes():
    assert D.choose({'vertical': 50.0, 'horizontal': 40.0}) == 'horizontal'
    assert D.choose({'vertical': 40.0, 'horizontal': 50.0}) == 'vertical'
    assert D.choose({'vertical': 40.0, 'horizontal': 40.0}) == 'horizontal'


def test_the_leader_takes_lanes_in_a_long_hall_and_bands_in_a_wide_one():
    assert plan().decision['chosen'] == 'horizontal'                                    # 30 x 15 m, the warehouse
    wide = plan(front=9.0, rear=-7.0, right=-15.0, left=15.0)
    assert wide.decision['chosen'] == 'vertical' and wide.div.direction == 'vertical'
    assert wide.decision['estimate_s']['vertical'] < wide.decision['estimate_s']['horizontal']


@pytest.mark.parametrize('kw, words', [({'rear': None}, 'rear end is not measured'), ({'right': -3.0, 'left': 3.0}, 'lanes would be only')])
@pytest.mark.parametrize('way', ['auto', 'horizontal'])
def test_without_the_measurements_or_the_room_it_stays_vertical_and_says_why(way, kw, words):
    p = plan(way, **kw)
    assert p.div.direction == 'vertical' and words in p.decision['why']


def test_no_side_report_yet():
    p = sd.DivisionPlan(START, 0, NAMES, div_direction='auto')
    p._divide(-7.8, 22.2, 0.0, poses())
    assert p.div.direction == 'vertical' and p.decision['why'] == 'no side measurement yet'


def test_bands_too_flat_for_a_robot_are_not_chosen():
    """A rack across the way 1.2 m ahead looks like the front wall: four bands in 6.6 m (offline hall long_racksy_s1: 382 s against 261 s)."""
    p = plan(front=1.2, rear=-5.4, right=-7.5, left=7.5)
    assert p.div.direction == 'horizontal' and 'bands would be only' in p.decision['why']


def test_a_correction_moves_the_lines_but_does_not_turn_them():
    p = plan()
    before = p.div.regions['lane 1, front']['v_split']
    p._divide(-7.8, 8.0, 1.0, poses())                               # these ends alone would make the leader choose vertical or lanes anew
    assert p.div.direction == 'horizontal' and p.div.regions['lane 1, front']['v_split'] != before


def test_a_fixed_direction_is_obeyed():
    assert plan('vertical').div.direction == 'vertical' and plan('horizontal', front=9.0, rear=-7.0, right=-15.0, left=15.0).div.direction == 'horizontal'


def test_an_unknown_direction_is_refused():
    with pytest.raises(ValueError, match='div_direction must be one of'):
        sd.DivisionPlan(START, 0, NAMES, div_direction='diagonal')


def test_the_message_tells_the_direction_and_both_frames():
    p = plan()
    d = json.loads(json.dumps(p.div.to_json()))
    assert d['direction'] == 'horizontal'
    assert d['frame']['heading_rad'] - d['start_frame']['heading_rad'] == pytest.approx(math.pi / 2)
    assert plan('vertical').div.to_json()['frame'] == plan('vertical').div.to_json()['start_frame']


def test_with_lanes_no_robot_creeps_on_after_the_division():
    p = plan()
    p.redivisions = 1
    assert p.creep_stops() == {f: pytest.approx(p.div.u_start[f], abs=1e-3) for f in p.followers}


# ---------------------------------------------------------------- the comparison tool
def _res(v, h, chosen, **bad):
    """Missions as eval/direction_check.py collects them; v and h: times of the repeats."""
    out = {w: [{'result': 'COMPLETED', 'time_s': t, 'coverage_pct': 99.0, 'contacts': 0} for t in ts]
           for w, ts in (('vertical', v), ('horizontal', h), ('auto', v[:1]))}
    out['auto'][0]['decision'] = {'chosen': chosen, 'why': 'x'}
    for w, r in bad.items():
        out[w][0].update(r)
    return out


def test_comparison_counts_what_the_choice_costs():
    good, wrong = dc.compare('a', _res([200, 210], [150, 160], 'horizontal')), dc.compare('b', _res([200, 200], [150, 150], 'vertical'))
    assert good['best'] == 'horizontal' and good['right'] and good['loss'] == 0.0 and good['clear']
    assert not wrong['right'] and wrong['loss'] == pytest.approx(1 / 3)
    s = dc.summary([good, wrong])
    assert s['right'] == 1 and s['mean_loss'] == pytest.approx(1 / 6) and not s['passed']
    assert s['mean_loss_always_horizontal'] == 0.0
    assert '1 of 2 halls' in dc.report([good, wrong], s)


def test_a_difference_within_chance_is_not_called_clear():
    r = dc.compare('a', _res([142, 262, 186, 145], [235, 162, 118, 125], 'vertical'))
    assert r['best'] == 'horizontal' and not r['clear'] and 'within chance' in dc.verdict(r)
    assert not dc.compare('a', _res([142], [235], 'vertical'))['clear'], 'one run per direction decides nothing'


def test_a_mission_that_did_not_end_or_touched_something_never_counts_as_best():
    r = dc.compare('a', _res([200, 200], [150, 150], 'horizontal', horizontal={'contacts': 1}))
    assert r['best'] == 'vertical' and r['clear'] and not r['all_ended'] and not r['right'] and not dc.summary([r])['passed']
    none = dc.compare('b', _res([200], [150], 'horizontal', horizontal={'result': 'TIME_LIMIT'}, vertical={'result': 'TIME_LIMIT'}))
    s = dc.summary([none])
    assert not none['clear'] and not s['passed'] and 'not finished' in dc.report([none], s)
