"""ROS-free tests of the averaged planner input and of the positioning noise seed."""
import math
import random

import pytest

from langrobot_formation.planning.robust_input import PoseWindow, average_pose


def test_average_handles_yaw_wrap_and_outlier():
    x, y, yaw = average_pose([(1.0, 2.0, math.pi - 0.01), (1.0, 2.0, -math.pi + 0.01), (9.0, 2.0, math.pi)])
    assert (x, y) == (1.0, 2.0) and abs(abs(yaw) - math.pi) < 1e-9


def test_average_reduces_noise():
    rng = random.Random(1)
    one = [abs(rng.gauss(0, 0.02)) for _ in range(300)]
    ten = [abs(average_pose([(rng.gauss(0, 0.02), 0, 0) for _ in range(10)])[0]) for _ in range(300)]
    assert sum(ten) < 0.5 * sum(one)


def test_empty_input_is_refused():
    with pytest.raises(ValueError):
        average_pose([])
    with pytest.raises(ValueError):
        PoseWindow(0)


def test_window_keeps_recent_samples_only():
    w = PoseWindow(10, 1.0)
    for k in range(40):
        w.add('a', 0.05 * k, (k, 0, 0))
    got = w.samples('a', 1.95)
    assert len(got) == 10 and got[-1][0] >= 38 and w.samples('a', 10.0) == []


def test_same_noise_seed_gives_same_noise():
    sp = pytest.importorskip('langrobot_formation.sim_positioning')
    a, b = sp.noise_generators(['r1', 'r2'], 7), sp.noise_generators(['r1', 'r2'], 7)
    first = [a['r1'].gauss(0, 1) for _ in range(5)] + [a['r2'].gauss(0, 1) for _ in range(5)]
    swapped = [b['r2'].gauss(0, 1) for _ in range(5)]          # other service order, same values per robot
    assert first[5:] == swapped and first[:5] == [b['r1'].gauss(0, 1) for _ in range(5)]
    assert first[:5] != [sp.noise_generators(['r1'], 8)['r1'].gauss(0, 1) for _ in range(5)]


def test_spread_noise_is_reproducible_and_averaging_shrinks_it():
    from langrobot_formation.experiment.assembly_plan_spread import noisy_poses, summarise_pair
    p = {'a': (1.0, 2.0, 3.1), 'b': (0.0, 0.0, 0.0)}
    assert noisy_poses(p, 1, 2, 3) == noisy_poses(p, 1, 2, 3) != noisy_poses(p, 1, 2, 4)
    err = [sum(abs(noisy_poses(p, 1, 2, d, n)['a'][0] - 1.0) for d in range(200)) for n in (1, 10)]
    assert err[1] < 0.5 * err[0]
    ok = {'planned_makespan_s': 10.0, 'assemblable': True, 'reason': ''}
    bad = {'planned_makespan_s': None, 'assemblable': False, 'reason': 'blocked'}
    r = summarise_pair('v', 1, bad, [ok, dict(ok, planned_makespan_s=14.0), bad])
    assert (r['status'], r['n_infeasible_draws'], r['median_s'], r['spread_s'], r['exact_s']) == (
        'ASSEMBLABLE', 1, 12.0, 4.0, None)
