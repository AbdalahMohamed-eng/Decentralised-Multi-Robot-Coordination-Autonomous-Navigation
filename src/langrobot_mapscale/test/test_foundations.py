"""Gap-closure Phase 2: layouts, seeded jitter, world checks, new score metrics. ROS-free."""
import csv
import importlib.util
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path[:0] = [os.path.join(PKG, 'langrobot_mapscale'), os.path.join(PKG, 'eval'),
                os.path.join(PKG, '..', 'langrobot_stage1', 'eval')]
import check_worlds  # noqa: E402
import layouts  # noqa: E402
import worldmap as w  # noqa: E402

CAMPAIGN = [(x, 8.0, math.pi / 2) for x in (6.0, 7.2, 4.8, 8.4, 3.6, 9.6, 2.4)]   # the former logic.START_POSES
TABLE = layouts.load(os.path.join(PKG, 'config', 'start_layouts.yaml'))
WORLDS = layouts.load(os.path.join(PKG, 'config', 'worlds.yaml'))


def test_names_are_generated_from_n():
    assert layouts.names(1) == ['robot1']
    assert layouts.names(9)[-1] == 'robot9' and len(layouts.names(9)) == 9
    assert [layouts.robot_index(n) for n in layouts.names(3)] == [0, 1, 2]
    with pytest.raises(ValueError):
        layouts.names(0)
    with pytest.raises(ValueError):
        layouts.robot_index('leader')
    assert len(layouts.colours(10)) == 10 and len(set(layouts.colours(10))) == 10
    assert layouts.colours(7)[0] == (0.9, 0.12, 0.12)          # the colours used so far come first


def test_default_layout_is_the_campaign_row_exactly():
    for n in range(1, 8):
        assert layouts.poses(TABLE, 'factory', layouts.DEFAULT_LAYOUT, n) == CAMPAIGN[:n]
    # same hash as the manifests of the overlap-reduction runs (sha256 of the rounded canonical JSON)
    # validation_logs/20261219/overlap_check/n2_c4_rviz_cropfix/manifest.json, layout.sha256
    assert layouts.layout_record(CAMPAIGN[:2])['sha256'] == \
        'f6940fb7e8ef796a99050a3bb1e4f38b4cbbdd82c3e7565d214b20c640e29370'
    with pytest.raises(ValueError):
        layouts.poses(TABLE, 'factory', 'row_default', 8)
    with pytest.raises(KeyError):
        layouts.poses(TABLE, 'factory', 'spread', 2)


def test_jitter_is_seeded_and_off_by_default():
    base = layouts.poses(TABLE, 'warehouse', 'spread', 7)
    assert layouts.jitter(base, 5) == base                           # no jitter: unchanged, no draw
    a, b = layouts.jitter(base, 5, 0.2, 0.1), layouts.jitter(base, 5, 0.2, 0.1)
    c = layouts.jitter(base, 6, 0.2, 0.1)
    assert a == b and a != c                                         # same seed, same poses
    d = np.array(a) - np.array(base)
    assert np.abs(d[:, :2]).max() <= 0.2 and np.abs(d[:, 2]).max() <= 0.1
    assert layouts.unflat(layouts.flat(a)) == a


# Layouts the owner runs only with ALLOW_LAYOUT_PROBLEMS=1 (owner's decision 2026-12-20: the 0.8 m column exactly as
# the assembly left it; see config/start_layouts.yaml). They must still FAIL the checks, so this list cannot hide a
# layout that silently became valid or a new bad one.
OVERRIDE_ONLY = {('depot', 'assembled_column_08')}


def test_every_layout_passes_the_start_checks():
    for world, cfg in WORLDS.items():
        truth = w.true_map(check_worlds.world_path(world, cfg))
        for lay, table in TABLE[world].items():
            problems = check_worlds.check_layout(truth, layouts.poses(TABLE, world, lay, len(table)))
            if (world, lay) in OVERRIDE_ONLY:
                assert problems, (world, lay, 'passes now: remove it from OVERRIDE_ONLY')
            else:
                assert problems == [], (world, lay)


def test_start_checks_catch_bad_poses():
    truth = w.true_map(check_worlds.world_path('warehouse', WORLDS['warehouse']))
    good = layouts.poses(TABLE, 'warehouse', 'spread', 2)
    assert any('clearance' in p for p in check_worlds.check_layout(truth, [(-5.0, -3.2, 0.0)] + good[1:]))  # in a rack
    facing_rack = [(-1.0, -1.4, -math.pi / 2)] + good[1:]       # 1.3 m from rack_a2: the 2 m drive hits it
    assert any('start-up drive' in p for p in check_worlds.check_layout(truth, facing_rack))
    close = [good[0], (good[0][0] + 0.5, good[0][1] + 0.5, good[0][2])]          # 0.71 m apart
    assert any('apart' in p for p in check_worlds.check_layout(truth, close))
    outside = [good[0], (30.0, 0.0, 0.0)]                         # beyond the east wall
    assert check_worlds.check_layout(truth, outside)


def test_worlds_are_what_the_generator_makes(tmp_path):
    """The committed warehouse.sdf is exactly make_worlds.py's output from the pinned base."""
    before = {k: open(os.path.join(PKG, 'worlds', f'{k}.sdf')).read() for k in ('warehouse',)}
    subprocess.run([sys.executable, os.path.join(PKG, 'worlds', 'make_worlds.py')], check=True, capture_output=True)
    for k, text in before.items():
        assert open(os.path.join(PKG, 'worlds', f'{k}.sdf')).read() == text, k
        assert '<include' not in text and '<mesh' not in text


def test_new_world_gaps_respect_the_turning_rule():
    sys.path.insert(0, os.path.join(PKG, 'worlds'))
    import make_worlds as mw
    assert set(mw.ADD) == {'warehouse'}
    # every narrow-passage exception leaves 2 x the allocator goal clearance
    assert all(v >= 2 * mw.GOAL_CLEARANCE for v in mw.NARROW['warehouse'].values())
    # the gap function: two unit boxes 3 m apart (centres 4 m), a box and a cylinder touching
    a = ('a', mw.corners(0, 0, 0, 1, 1), 0.0)
    b = ('b', mw.corners(4, 0, 0, 1, 1), 0.0)
    c = ('c', [(1.0, 0.0)], 0.5)
    assert abs(mw.gap(a, b) - 3.0) < 1e-9 and mw.gap(a, c) == 0.0


def test_reach_from_all_starts_equals_robot1_on_the_campaign_world():
    truth = w.true_map(check_worlds.world_path('factory', WORLDS['factory']))
    one = w.reachable(truth, CAMPAIGN[0][:2])
    union = np.zeros_like(one)
    for p in CAMPAIGN:
        union |= w.reachable(truth, p[:2])
    assert (one == union).all()                                       # the score.py:244 fix changes no campaign number


def mapscale_score():
    """eval/score.py by path: stage 1 has a score.py too, and which one `import score` found depended on the test order
    (these tests failed when this file ran alone, 2026-12-22)."""
    spec = importlib.util.spec_from_file_location('mapscale_score', os.path.join(PKG, 'eval', 'score.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def write_states(path, rows):
    with open(path, 'w', newline='') as fh:
        wr = csv.writer(fh)
        wr.writerow(['t', 'robot', 'state'])
        wr.writerows(rows)


def test_utilization_shares(tmp_path):
    score = mapscale_score()
    p = tmp_path / 'explorer_states.csv'
    write_states(p, [(0.0, 'robot1', 'WAIT'), (10.0, 'robot1', 'BOOT'), (30.0, 'robot1', 'IDLE'),
                     (40.0, 'robot1', 'DRIVE'), (80.0, 'robot1', 'NUDGE'), (90.0, 'robot1', 'COMMS_DOWN'),
                     (100.0, 'robot1', 'IDLE')])
    u = score.utilization(str(p), ['robot1', 'robot2'], 10.0, 110.0)
    s = u['per_robot_share']['robot1']
    assert s['navigating'] == 0.2 and s['idle'] == 0.1 + 0.1 and s['exploring'] == 0.4
    assert s['recovery'] == 0.1 and s['comms_down'] == 0.1 and abs(sum(s.values()) - 1.0) < 1e-9
    assert u['per_robot_share']['robot2']['unknown'] == 1.0          # never heard from


def test_bandwidth_counts_only_start_to_stop(tmp_path):
    score = mapscale_score()
    p = tmp_path / 'bandwidth.csv'
    with open(p, 'w') as fh:
        fh.write('t_bucket,topic,messages,bytes\n0,/map,1,1000\n100,/map,2,3000\n100,/robot1/scan,25,50000\n'
                 '105,/robot2/scan,25,50000\n500,/map,1,999\n')
    b = score.bandwidth(str(p), 100.0, 110.0)
    assert b['per_topic']['/map'] == {'messages': 2, 'bytes': 3000, 'bytes_per_s': 300.0, 'messages_per_s': 0.2}
    assert b['bytes_per_s_by_topic_kind']['/robotK/scan'] == 10000.0


def test_check_passage_catches_missed_touching_and_short_tracks():
    """check_passage on the warehouse rack door: the straight line passes; a track around the rack, one through the
    rack and one that stops short do not."""
    table = layouts.load(os.path.join(PKG, 'config', 'start_layouts.yaml'))
    cfg = layouts.load(os.path.join(PKG, 'config', 'worlds.yaml'))['warehouse']
    truth = w.true_map(check_worlds.world_path('warehouse', cfg))
    door = next(p for p in cfg['passages'] if p['name'] == 'rack_door')
    s = layouts.poses(table, 'warehouse', door['layout'], 1)[0][:2]
    line = check_worlds.straight([s, door['through'], door['goal'][:2]], truth.res)
    assert check_worlds.check_passage(truth, line, door)['ok']
    around = check_worlds.straight([s, (-9.0, -6.0), (-9.0, 3.0), door['goal'][:2]], truth.res)
    assert any('did not pass' in p for p in check_worlds.check_passage(truth, around, door)['problems'])
    hit = check_worlds.straight([s, (-3.8, -3.2), door['goal'][:2]], truth.res)   # 0.05 m from rack_a1
    assert any('clearance' in p for p in check_worlds.check_passage(truth, hit, door)['problems'])
    short = check_worlds.straight([s, door['through'], (-3.15, 1.5)], truth.res)
    assert any('from the goal' in p for p in check_worlds.check_passage(truth, short, door)['problems'])


def test_next_leg_stops_at_the_first_unknown_point_ahead():
    line = check_worlds.straight([(0.0, 0.0), (10.0, 0.0)], 1.0)        # x = 0, 1, ..., 10
    known = 4.0                                                          # map known up to x = 4
    assert line[check_worlds.next_leg(line, (0.2, 0.1), lambda x, y: x <= known)] == (4.0, 0.0)
    assert check_worlds.next_leg(line, (3.9, 0.0), lambda x, y: True) == len(line) - 1
    gap = check_worlds.next_leg(line, (0.0, 0.0), lambda x, y: x != 2.0)  # a lethal point at x = 2 ends the run
    assert line[gap] == (1.0, 0.0)


def test_guard_yield_order_with_robot_index_equals_the_old_7_name_list():
    """separation_guard.py ranks by layouts.robot_index (approved 2026-12-19) instead of the fixed list
    [robot1..robot7].index: for n = 7 every pairwise 'who backs out' decision is the same; for n > 7 it still ranks."""
    old = [f'robot{i}' for i in range(1, 8)]
    for a in old:
        assert layouts.robot_index(a) == old.index(a)
        for b in old:
            if a != b:   # i_yield = rank(nearest) < rank(self): only the higher number backs out
                assert (layouts.robot_index(b) < layouts.robot_index(a)) == (old.index(b) < old.index(a))
    names = layouts.names(12)
    assert [layouts.robot_index(x) for x in names] == list(range(12))
    with pytest.raises(ValueError):
        layouts.robot_index('leader')


def test_drive_through_verdict_judges_the_path_end_not_the_requested_goal():
    """u3 / b3 rack_door: crossed 0.008 m from the centre, clearance 0.70 m, final pose 0.237 m from the last path end
    and 0.287 m from the requested goal: passes. Too little clearance, a missed passage or a far path end fail."""
    door = {'width': 1.2}
    tc = {'points': 100, 'closest_to_centre_m': 0.008, 'min_clearance_m': 0.70, 'end_to_goal_m': 0.287}
    assert check_worlds.drive_through_verdict(tc, door, 0.237)['ok']
    assert not check_worlds.drive_through_verdict(dict(tc, min_clearance_m=0.45), door, 0.237)['ok']
    assert not check_worlds.drive_through_verdict(dict(tc, closest_to_centre_m=0.7), door, 0.237)['ok']
    assert not check_worlds.drive_through_verdict(tc, door, 0.26)['ok']
    assert not check_worlds.drive_through_verdict(tc, door, None)['ok']
    assert not check_worlds.drive_through_verdict({'points': 0}, door, 0.1)['ok']
