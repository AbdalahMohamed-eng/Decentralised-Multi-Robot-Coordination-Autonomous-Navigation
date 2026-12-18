"""ROS-free logic of the assemble-from-scattered experiment (hold window, order, layout hash, manifest,
analysis)."""

import json

import pytest

ae = pytest.importorskip('langrobot_formation.assembly_experiment')

NS = ['leader'] + [f'follower_{k}' for k in range(1, 7)]


def errs(p, y, n=7):
    return {f'r{k}': (p, y) for k in range(n)}


def test_hold_tracker_needs_ten_continuous_seconds_and_reports_window_start():
    h = ae.HoldTracker(7, 0.15, 0.25, 10.0)
    t = 0.0
    while t < 5.0:  # outside tolerance
        assert not h.update(t, errs(0.4, 0.1))
        t += 0.1
    start = t
    while t < start + 9.9:
        assert not h.update(t, errs(0.10, 0.1))
        t += 0.1
    assert h.update(start + 10.0, errs(0.10, 0.1))
    assert h.assembled_at == pytest.approx(start)


def test_hold_tracker_resets_when_one_robot_leaves_tolerance():
    h = ae.HoldTracker(7, 0.15, 0.25, 10.0)
    for t in (0.0, 5.0, 9.0):
        h.update(t, errs(0.1, 0.1))
    bad = errs(0.1, 0.1)
    bad['r3'] = (0.2, 0.1)
    h.update(9.5, bad)
    assert h.start is None and h.breaks == 1
    assert not h.update(15.0, errs(0.1, 0.1))  # a new window starts at 15
    assert h.update(25.0, errs(0.1, 0.1)) and h.assembled_at == 15.0


def test_hold_tracker_needs_all_seven_robots():
    h = ae.HoldTracker(7, 0.15, 0.25, 1.0)
    h.update(0.0, errs(0.0, 0.0, n=6))
    assert not h.update(5.0, errs(0.0, 0.0, n=6))


def test_trial_order_is_random_but_reproducible_and_complete():
    names = ['column', 'wedge', 'v', 'diamond', 'circle', 'cross', 'double_column', 'two_teams']
    a = ae.trial_order(1, names, 'm')
    assert sorted(a) == sorted(names) and a == ae.trial_order(1, names, 'm')
    assert any(ae.trial_order(s, names, 'm') != a for s in range(2, 8))


def test_layout_hash_is_stable_and_sensitive():
    poses = [(i * 1.0, 0.5, 0.1) for i in range(7)]
    a = ae.layout_from_poses(3, poses, NS)
    assert a['sha256'] == ae.layout_from_poses(3, poses, NS)['sha256']
    poses[2] = (2.0, 0.51, 0.1)
    assert a['sha256'] != ae.layout_from_poses(3, poses, NS)['sha256']
    with pytest.raises(ValueError):
        ae.layout_from_poses(3, poses[:5], NS)


def test_pose_difference():
    lay = ae.layout_from_poses(1, [(i, 0.0, 0.0) for i in range(7)], NS)
    obs = {ns: (i + (0.2 if i == 3 else 0.0), 0.0, 0.0) for i, ns in enumerate(NS)}
    assert ae.pose_difference(lay, obs) == pytest.approx(0.2)


def test_manifest_requires_fields_and_is_never_overwritten(tmp_path):
    kw = dict(
        git_commit='x',
        git_dirty=False,
        world_file='w',
        world_sha256='h',
        seed=1,
        layout_sha256='l',
        formation='v',
        ros_distro='humble',
        gazebo_version='6.18.0',
        start_time='t',
        package_paths={},
    )
    m = ae.build_manifest(**kw)
    p = tmp_path / 'manifest.json'
    ae.write_new(str(p), m)
    assert json.load(open(p))['formation'] == 'v'
    with pytest.raises(FileExistsError):
        ae.write_new(str(p), m)
    kw.pop('seed')
    with pytest.raises(ValueError):
        ae.build_manifest(**kw)


def test_nav_record():
    assert ae.nav_record(False, 'navigation refused')['outcome'] == ae.NAV_REFUSED_STATIC
    assert ae.nav_record(True, None, 'SUCCEEDED')['outcome'] == ae.NAV_SUCCEEDED
    assert ae.nav_record(True, None, 'ABORTED')['outcome'] == ae.NAV_FAILED
    assert ae.nav_record(True)['outcome'] == ae.NAV_NOT_RUN


def test_summarise_keeps_failed_and_infeasible_out_of_the_mean_and_ranks_per_layout():
    rows = [
        dict(seed=1, formation='v', status='ASSEMBLED', executed_s=50.0, planned_s=45.0),
        dict(seed=2, formation='v', status='ASSEMBLED', executed_s=70.0, planned_s=60.0),
        dict(seed=1, formation='cross', status='ASSEMBLED', executed_s=40.0, planned_s=44.0),
        dict(seed=2, formation='cross', status='FAILED', executed_s=None),
        dict(seed=1, formation='row', status='INFEASIBLE', executed_s=None),
    ]
    s = ae.summarise(rows)
    assert s['per_formation']['v']['executed_mean_s'] == 60.0 and s['per_formation']['v']['n_assembled'] == 2
    assert s['per_formation']['cross']['n_failed'] == 1 and s['per_formation']['row']['n_infeasible'] == 1
    assert s['ranks_by_layout'][1] == {'cross': 1, 'v': 2} and s['ranks_by_layout'][2] == {'v': 1}
    assert 'not statistical proof' in s['caveat'] and s['label'] == ae.EXECUTED


def test_labels_are_distinct():
    assert ae.PLANNED != ae.EXECUTED and 'PLANNED' in ae.PLANNED


def test_nav_goal_is_six_metres_from_the_anchor_and_tolerance_is_the_nav2_value():
    gx, gy, _ = ae.NAV_GOAL[1]
    assert (gx**2 + gy**2) ** 0.5 >= ae.NAV_MIN_TRAVEL_M
    assert ae.NAV_XY_TOLERANCE_M == 0.25


def test_judge_nav_needs_goal_error_below_tolerance_and_five_metres_travelled():
    g = (6.0, 0.0)
    assert ae.judge_nav(g, (5.9, 0.1), 6.1)['outcome'] == ae.NAV_SUCCESS
    assert ae.judge_nav(g, (5.5, 0.0), 6.1)['outcome'] == ae.NAV_FAIL_GOAL_ERROR
    # the pilot G case: the leader was already at the goal (travelled 0): the old status said SUCCEEDED
    assert ae.judge_nav(g, (6.0, 0.0), 0.2)['outcome'] == ae.NAV_FAIL_TRAVEL
    # the pilot G case 2: a foreign goal drove the leader somewhere else
    assert ae.judge_nav(g, (-1.5, -3.0), 6.0, foreign_goal=True)['outcome'] == ae.NAV_INVALID_FOREIGN_GOAL
    assert ae.judge_nav(g, (-1.5, -3.0), 6.0)['outcome'] == ae.NAV_FAIL_GOAL_ERROR
    assert ae.judge_nav(g, (3.0, 0.0), 3.0, timed_out=True)['outcome'] == ae.TIMEOUT


def test_foreign_goal_ids_are_the_ids_the_probe_did_not_send():
    assert ae.foreign_goal_ids({b'a', b'b', b'c'}, {b'b'}) == [b'a', b'c']
    assert ae.foreign_goal_ids({b'b'}, {b'b'}) == []


def test_realtime_factor_overall_and_per_interval():
    r = ae.realtime_factor([(0.0, 0.0), (10.0, 100.0), (30.0, 200.0)])
    assert r['rtf_overall'] == 0.15
    assert r['rtf_intervals'] == [0.1, 0.2]
    assert ae.realtime_factor([(1.0, 1.0)])['rtf_overall'] is None


def test_deadline_step_limit_is_capped_by_the_session_limit():
    now = [100.0]
    d = ae.Deadline(50.0, 130.0, clock=lambda: now[0])
    assert not d.expired()
    now[0] = 129.0
    assert not d.expired()
    now[0] = 130.0
    assert d.expired() and 'session limit' in d.reason('nav')
    d2 = ae.Deadline(10.0, 1000.0, clock=lambda: 0.0)
    assert d2.end == 10.0 and 'step limit' in d2.reason('nav')


def test_view_centre_is_the_bounding_box_middle_including_the_assembled_column():
    cx, cy = ae.view_centre([(10.0, 6.0), (-6.0, -4.0)])
    assert (cx, cy) == (2.0, 1.0)
    # a layout entirely east of the column still includes the column tail and the rendezvous
    cx, cy = ae.view_centre([(8.0, 2.0), (9.0, 3.0)])
    assert cx == (ae.COLUMN_TAIL_X + 9.0) / 2.0 and cy == 1.5
