import glob
import math
import os

import numpy as np
import pytest

from langrobot_mapping import mapping_logic as m

NAMES = ['leader'] + [f'follower_{i}' for i in range(1, 7)]


@pytest.mark.parametrize('n,k,sizes', [(1, 1, [1]), (2, 2, [1, 1]), (7, 1, [7]), (7, 2, [4, 3]),
                                       (7, 3, [3, 2, 2]), (7, 4, [2, 2, 2, 1]), (7, 7, [1] * 7)])
def test_team_split(n, k, sizes):
    teams = m.team_split(NAMES, n, k)
    assert [len(t) for t in teams] == sizes
    assert sum(teams, []) == NAMES[:n]


def test_bad_split_is_refused():
    for n, k in ((2, 3), (8, 1), (3, 0)):
        with pytest.raises(ValueError):
            m.team_split(NAMES, n, k)


def test_team_registry_keeps_ids_and_sets_roles():
    robots = [{'id': i + 1, 'namespace': ns, 'role': 'leader' if i == 0 else 'follower'}
              for i, ns in enumerate(NAMES)]
    reg = m.team_registry(robots, ['follower_4', 'follower_5'])
    assert [(r['id'], r['role']) for r in reg] == [(5, 'leader'), (6, 'follower')]


def test_pose_algebra():
    a = (1.0, 2.0, math.pi / 2)
    assert m.compose(a, m.inverse(a)) == pytest.approx((0, 0, 0), abs=1e-9)
    assert m.relative((8.0, 3.0, 0.0), (7.2, 3.0, 0.0)) == pytest.approx((-0.8, 0.0, 0.0))


def test_merge_places_teams_by_their_start_and_occupied_wins():
    a = np.full((10, 10), 0, np.int8)
    a[5, 8] = 100                                   # a wall cell seen by team 1
    b = np.full((10, 10), 0, np.int8)               # team 2 started 0.5 m behind and says "free" there
    data, origin = m.merge([(a, 0.1, (0.0, 0.0), (0.0, 0.0, 0.0)),
                            (b, 0.1, (0.0, 0.0), (-0.5, 0.0, 0.0))], 0.1)
    assert origin == pytest.approx((-0.5, 0.0)) and data.shape == (10, 15)
    assert data[5, 13] == 100 and data[0, 0] == 0


def test_merge_keeps_unknown_and_handles_rotation():
    a = np.full((4, 4), -1, np.int8)
    a[0, 3] = 100                                   # at (+0.35, +0.05) in the team frame
    data, (ox, oy) = m.merge([(a, 0.1, (0.0, 0.0), (0.0, 0.0, math.pi / 2))], 0.1)
    rows, cols = np.nonzero(data == 100)
    assert len(rows) == 1
    assert (ox + (cols[0] + 0.5) * 0.1, oy + (rows[0] + 0.5) * 0.1) == pytest.approx((-0.05, 0.35))
    assert (data == -1).sum() == 15


def test_localisation_gate():
    assert m.localisation_ok(0.1, 0.01, 0.01, 0.01)
    assert not m.localisation_ok(None, 0.01, 0.01, 0.01)
    assert not m.localisation_ok(0.8, 0.01, 0.01, 0.01)
    assert not m.localisation_ok(0.1, 0.05, 0.05, 0.01)
    assert not m.localisation_ok(0.1, 0.01, 0.01, 0.09)
    # values nav2_amcl really reported for a standing follower
    assert m.localisation_ok(0.1, 1.5e-14, 3.5e-16, -4.0e-14)
    assert not m.localisation_ok(0.1, -0.5, 0.01, 0.01)
    assert not m.localisation_ok(0.1, float('nan'), 0.01, 0.01)


def test_no_prior_map_or_world_file_is_used():
    """Owner's rule: mapping mode starts from an unknown map."""
    src = os.path.join(os.path.dirname(__file__), '..', 'langrobot_mapping', '*.py')
    for path in glob.glob(src):
        with open(path) as fh:
            code = fh.read()
        for word in ('load_prior_map', 'parse_sdf_obstacles', 'world_file', '.sdf', 'ground_truth'):
            assert word not in code, f'{os.path.basename(path)} mentions {word}'


def test_assign_minimises_total_cost():
    goals = [[(0, 0), (10, 0)], [(0, 0), (10, 0)]]
    assert m.assign([[1.0, 2.0], [1.5, 9.0]], goals) == {0: 1, 1: 0}


def test_assign_keeps_goals_apart_and_respects_busy_teams():
    goals = [[(0, 0), (1, 0)], [(0, 0), (1, 0)]]
    assert len(m.assign([[1.0, 2.0], [1.5, 3.0]], goals)) == 1          # 1 m apart: only one team goes
    assert m.assign([[1.0, 2.0]], [[(0, 0), (8, 0)]], busy_goals=[(1, 0)]) == {0: 1}
    assert m.assign([[float('inf')]], [[None]]) == {}
    assert m.assign([], []) == {}


def test_nav2_params_are_renamed_for_each_leader():
    yaml = pytest.importorskip('yaml')
    path = os.path.expanduser('~/ackermann_ws/src/ackermann_robot/langrobot_bringup/config/leader_nav2_params.yaml')
    with open(path) as fh:
        base = yaml.safe_load(fh)
    cfg = m.nav2_params(base, 'follower_4')
    assert 'leader/' not in yaml.safe_dump(cfg)
    g = cfg['global_costmap']['global_costmap']['ros__parameters']
    assert g['static_layer']['map_topic'] == '/langrobot/merged_map'
    assert g['obstacle_layer']['teammates']['sensor_frame'] == 'follower_4/base_footprint'
    assert not cfg['planner_server']['ros__parameters']['GridBased']['allow_unknown']
    assert base['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'] == '/map'
