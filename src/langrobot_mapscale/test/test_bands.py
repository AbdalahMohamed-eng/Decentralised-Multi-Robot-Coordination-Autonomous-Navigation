"""strategy:=bands (langrobot_mapscale.bands): cut rule, regions cover the plane exactly once, left/right rule,
blocked leader, convoy targets (spacing and clipping), n = 1, 2, 7, JSON round trip, help mode. Offline only."""
import json
import math
import os
import random
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import bands  # noqa: E402

NAMES = [f'robot{i}' for i in range(1, 8)]
# config/start_layouts.yaml 'formation' (the assembled column): leader in front, 2.7 m apart, facing +x
COLUMN = [(18.6 - 2.7 * k, 9.0, 0.0) for k in range(7)]
ALWAYS_FREE = lambda u: True  # noqa: E731


def plan(n=7, poses=COLUMN, **kw):
    return bands.BandPlan(list(poses[:n]), 0, NAMES[:n], **kw)


def at_u(p, u, v=0.0):
    x, y = p.frame.xy(u, v)
    return (x, y, p.frame.h)


def column_poses(p, lead_u=0.0):
    """Every robot on the centre line at its start offset behind a leader at lead_u."""
    return {r: at_u(p, lead_u - p.offset[r]) for r in p.names}


def finish_advance(p, t, lead_u, result='SUCCEEDED'):
    p.on_leader_result(p.advance, result)
    p.update(t, column_poses(p, lead_u), ALWAYS_FREE)


def run_full(p, lead_us=(6.0, 9.0)):
    """Start, then each advance: compute the target, the leader reaches lead_u, its goal SUCCEEDS."""
    p.start(0.0)
    t = 0.0
    for u in lead_us:
        if p.phase != 'ADVANCE':
            break
        t += 1.0
        p.update(t, column_poses(p, lead_u=0.0), ALWAYS_FREE)
        t += 10.0
        finish_advance(p, t, u)
    return p


def test_start_cuts_back_pair_at_robot6():
    p = plan()
    p.start(0.0)
    assert p.cuts == [pytest.approx(-13.5)]
    assert p.regions['robot6'] == {'id': 5, 'robot': 'robot6', 'name': 'BACK-LEFT', 'u_min': None, 'u_max': -13.5,
                                   'side': 'left'}
    assert p.regions['robot7']['name'] == 'BACK-RIGHT' and p.regions['robot7']['side'] == 'right'
    assert p.phase == 'ADVANCE' and p.advance == 1
    assert p.convoy() == ['robot1', 'robot2', 'robot3', 'robot4', 'robot5']


def test_cut_rule_b1_b2():
    p = run_full(plan(), lead_us=(6.0, 9.0))
    b0, b1 = -13.5, -13.5 + (6.0 + 13.5) / 3
    b2 = b1 + (9.0 - b1) / 2
    assert p.cuts == [pytest.approx(b0), pytest.approx(b1), pytest.approx(b2)]
    assert (p.regions['robot5']['side'], p.regions['robot4']['side']) == ('right', 'left')
    assert (p.regions['robot3']['side'], p.regions['robot2']['side']) == ('right', 'left')
    assert p.regions['robot5']['u_min'] == pytest.approx(b0) and p.regions['robot5']['u_max'] == pytest.approx(b1)
    assert p.regions['robot1'] == {'id': 0, 'robot': 'robot1', 'name': 'FRONT', 'u_min': round(b2, 3), 'u_max': None,
                                   'side': 'both'}
    assert p.phase == 'DONE' and p.convoy() == [] and p.targets == {}


@pytest.mark.parametrize('n', [1, 2, 3, 6, 7])
def test_every_point_in_exactly_one_region(n):
    p = run_full(plan(n), lead_us=(6.0, 9.0, 11.0))
    assert p.phase == 'DONE' and len(p.regions) == n
    rng = random.Random(0)
    pts = [(rng.uniform(-40, 60), rng.uniform(-30, 40)) for _ in range(4000)]
    pts += [p.frame.xy(b, v) for b in p.cuts for v in (-1.0, 0.0, 1.0)]       # on the cuts and the centre line
    for x, y in pts:
        u, v = p.frame.uv(x, y)
        assert sum(bands.in_region(u, v, r) for r in p.regions.values()) == 1, (x, y)


def test_pair_right_lower():
    p = plan(pair_right='lower')
    p.start(0.0)
    assert (p.regions['robot6']['side'], p.regions['robot7']['side']) == ('right', 'left')
    with pytest.raises(ValueError):
        plan(pair_right='left')


def test_blocked_at_once_peels_everything_equally():
    p = plan()
    p.start(0.0)
    p.update(1.0, column_poses(p, lead_u=0.0), lambda u: False)    # nothing free ahead: target = here
    b0 = -13.5
    assert p.cuts == [pytest.approx(b0), pytest.approx(b0 + 13.5 / 3), pytest.approx(b0 + 2 * 13.5 / 3)]
    assert p.phase == 'DONE' and p.regions['robot1']['u_min'] == pytest.approx(-4.5)
    assert [e['event'] for e in p.events].count('blocked') == 1


def test_no_progress_timeout_then_blocked():
    p = plan(timeout_s=60.0)
    p.start(0.0)
    p.update(1.0, column_poses(p, lead_u=0.0), ALWAYS_FREE)
    assert p.target_u == pytest.approx(8.0)
    p.update(30.0, column_poses(p, lead_u=0.5), ALWAYS_FREE)       # 0.5 m: progress, but under min_advance
    assert p.phase == 'ADVANCE'
    p.update(91.0, column_poses(p, lead_u=0.5), ALWAYS_FREE)       # 61 s without progress
    ends = [e for e in p.events if e['event'] == 'advance_end']
    assert ends and ends[0]['why'].startswith('no progress')
    assert p.phase == 'DONE' and len(p.cuts) == 3                 # advanced 0.5 m < 1.0 m: blocked, all peeled


def test_convoy_targets_spacing_and_clipping():
    p = plan()
    p.start(0.0)
    p.update(1.0, column_poses(p, lead_u=0.0), lambda u: u <= 5.0)
    assert p.target_u == pytest.approx(5.0)
    # train: the k-th robot behind the leader targets max(start offset 2.7 k, train gap 3.0 k) behind the leader's
    # target (78dd4d8): robot5 starts at u = -10.8 and targets 5.0 - 12.0 = -7.0
    for k, r in enumerate(['robot1', 'robot2', 'robot3', 'robot4', 'robot5']):
        x, y, yaw = p.targets[r]
        assert (x, y, yaw) == (pytest.approx(18.6 + 5.0 - 3.0 * k), pytest.approx(9.0), 0.0)
    assert 'robot6' not in p.targets and 'robot7' not in p.targets


def test_convoy_targets_keep_start_offsets_without_train_gap():
    p = plan(train_gap_m=0.0)
    p.start(0.0)
    p.update(1.0, column_poses(p, lead_u=0.0), lambda u: u <= 5.0)
    for k, r in enumerate(['robot1', 'robot2', 'robot3', 'robot4', 'robot5']):
        x, y, yaw = p.targets[r]
        assert (x, y, yaw) == (pytest.approx(18.6 + 5.0 - 2.7 * k), pytest.approx(9.0), 0.0)


def test_clip_target_is_contiguous():
    assert bands.clip_target(0.0, 8.0, lambda u: not (3.0 < u < 3.3)) == pytest.approx(3.0)
    assert bands.clip_target(2.0, 8.0, ALWAYS_FREE) == pytest.approx(10.0)
    assert bands.clip_target(0.0, 8.0, lambda u: False) == 0.0


def test_follower_not_sent_backwards():
    p = plan()
    p.start(0.0)
    poses = column_poses(p, lead_u=0.0)
    poses['robot3'] = at_u(p, 1.0)           # robot3 already far ahead of its own target
    p.update(1.0, poses, lambda u: u <= 3.0)
    assert 'robot3' not in p.targets and 'robot2' in p.targets


def test_n1_whole_plane():
    p = plan(1)
    p.start(0.0)
    assert p.phase == 'DONE' and p.cuts == []
    m = p.band_map()
    assert all(m.region_of(x, y) == 'robot1' for x, y in [(-100, 3), (0, 0), (50, -60)])


def test_n2_back_and_front_at_once():
    p = plan(2)
    p.start(0.0)
    assert p.phase == 'DONE' and p.cuts == [pytest.approx(-2.7)]
    assert p.regions['robot2']['name'] == 'BACK' and p.regions['robot2']['side'] == 'both'
    assert p.regions['robot1']['name'] == 'FRONT'
    m = p.band_map()
    assert m.region_of(10.0, 30.0) == 'robot2' and m.region_of(16.0, -5.0) == 'robot1'


def test_n6_leftover_single_front_follower():
    p = plan(6)
    assert p.groups == [['robot6', 'robot5'], ['robot4', 'robot3'], ['robot2']]
    run_full(p, lead_us=(6.0, 9.0))
    assert p.regions['robot2']['side'] == 'both' and p.regions['robot2']['name'] == 'BAND2'


def test_json_round_trip_and_heading():
    west = [(5.0 + 2.7 * k, -3.0, math.pi) for k in range(7)]   # the same column facing west
    p = bands.BandPlan(west, 0, NAMES)
    run_full(p, lead_us=(6.0, 9.0))
    d = json.loads(json.dumps(p.to_json(12.0)))
    m = bands.BandMap.from_json(d)
    rng = random.Random(1)
    for _ in range(500):
        x, y = rng.uniform(-30, 40), rng.uniform(-30, 30)
        assert m.region_of(x, y) == p.band_map().region_of(x, y)
    assert m.region_of(5.0 - 20.0, -3.0) == 'robot1'             # 20 m ahead of a west-facing leader
    u, v = m.frame.uv(5.0 + 30.0, -2.0)                          # behind it, 1 m north = its right side
    assert u == pytest.approx(-30.0, abs=1e-4) and v == pytest.approx(-1.0, abs=1e-4)
    assert m.region_of(5.0 + 30.0, -2.0) == 'robot7'             # BACK-RIGHT


def test_band_state_help_switch():
    p = run_full(plan(), lead_us=(6.0, 9.0))
    st = bands.BandState(NAMES, done_ticks=3)
    assert sorted(st.set_map(p.band_map())) == sorted(NAMES)
    assert st.working['robot6'] == 5
    poses = column_poses(p, lead_u=9.0)
    poses['robot6'] = at_u(p, -20.0, -2.0)                       # in the back, right of the centre line
    for _ in range(3):
        sw = st.update({5: False, 6: True, 0: True, 1: True, 2: True, 3: True, 4: True}, poses)
    assert sw and sw[0]['robot'] == 'robot6' and sw[0]['from'] == 5
    assert sw[0]['to'] == 6                                     # BACK-RIGHT is the nearest open region
    x, y = p.frame.xy(-20.0, -3.0)
    assert st.sector_of(x, y) == 6 and 'robot6' in [r for r, w in st.working.items() if w == 6]


def test_bad_parameters():
    with pytest.raises(ValueError):
        plan(step_m=0.0)
    with pytest.raises(ValueError):
        plan(timeout_s=-1.0)
