"""Node-level tests of the swarm_mission state machine (rclpy, no Gazebo, no Nav2).

A synthetic SLAM map and robot poses are injected directly; Nav2 is not running, so only the
decision paths that do not need it are exercised: completion vs. blocked, and map/status saving.
"""
import json
import math
import os

import numpy as np
import pytest
import yaml

rclpy = pytest.importorskip('rclpy')

from nav_msgs.msg import OccupancyGrid  # noqa: E402

HERE = os.path.dirname(__file__)
BRINGUP = os.path.join(HERE, '..', '..', 'langrobot_bringup')


@pytest.fixture
def node(tmp_path):
    from rclpy.parameter import Parameter
    from langrobot_formation.swarm_mission import SwarmMission
    cfg = yaml.safe_load(open(os.path.join(BRINGUP, 'config', 'swarm.yaml')))
    cfg['exploration']['map_save_path'] = str(tmp_path / 'maps' / 'explored')
    cfg_file = tmp_path / 'swarm.yaml'
    cfg_file.write_text(yaml.safe_dump(cfg))
    rclpy.init()
    n = SwarmMission(parameter_overrides=[
        Parameter('config_file', value=str(cfg_file)),
        Parameter('world_file', value=os.path.join(BRINGUP, 'worlds', 'langrobot_rooms.sdf')),
        Parameter('report_dir', value=str(tmp_path / 'reports'))])
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _map(n, open_east=True):
    """10 m x 6 m room around the map origin, open to the east (a frontier) or closed."""
    w, h, res = 220, 140, 0.05
    a = np.full((h, w), -1, dtype=np.int8)
    a[10:130, 10:210] = 100
    a[12:128, 12:208] = 0
    if open_east:
        a[40:100, 208:212] = 0                    # 3 m wide opening into unknown space
    m = OccupancyGrid()
    m.info.width, m.info.height, m.info.resolution = w, h, res
    m.info.origin.position.x, m.info.origin.position.y = -1.0, -3.5
    m.data = a.ravel().tolist()
    n.map_msg = m


def _poses(n):
    now = n.get_clock().now()
    n.est['leader'] = (5.0, 0.0, 0.0, now)
    for k, f in enumerate(n.followers, start=1):
        n.est[f] = (5.0 - 0.8 * k, 0.0, 0.0, now)
    n.slot_of = {r: i for i, r in enumerate(n.robots)}


def test_A_node_blocked_planning_goes_to_recovering_not_completed(node):
    _map(node, open_east=True)
    _poses(node)
    node._set_phase('EXPLORING', 'test')
    node._set_sub('select')
    for _ in range(node.sup.max_consecutive_failures):
        node.sup.on_plan_rejected((7.0, 0.0, 0.0), 'no Nav2 path')     # Nav2 keeps failing
    node._exploring()
    assert node.phase == 'RECOVERING'
    assert not os.path.exists(os.path.join(node.out_dir, 'mission.json'))   # not a terminal state


def test_B_node_genuine_exhaustion_completes_and_C_saves(node, tmp_path):
    _map(node, open_east=False)                    # closed room: no frontier at all
    _poses(node)
    node._set_phase('EXPLORING', 'test')
    for _ in range(int(node.e['completion_checks'])):
        node._set_sub('select')
        node._exploring()
    assert node.phase == 'COMPLETED'
    rep = json.load(open(os.path.join(node.out_dir, 'mission.json')))
    assert rep['status'] == 'COMPLETED' and os.path.exists(rep['map_yaml'])


def test_C_partial_map_and_status_saved_when_stuck(node):
    _map(node, open_east=True)
    _poses(node)
    node.sup.recovery_enabled = False
    node._set_phase('EXPLORING', 'test')
    node._set_sub('select')
    for _ in range(node.sup.max_consecutive_failures):
        node.sup.on_plan_rejected((7.0, 0.0, 0.0), 'no Nav2 path')
    node._exploring()
    assert node.phase == 'STUCK'
    rep = json.load(open(os.path.join(node.out_dir, 'mission.json')))
    assert rep['status'] == 'STUCK' and 'recovery disabled' in rep['reason']
    assert os.path.exists(rep['map_yaml']) and os.path.exists(rep['map_yaml'][:-5] + '.pgm')
    side = json.load(open(rep['map_yaml'][:-5] + '_mission.json'))   # status next to the map
    assert side['status'] == 'STUCK'
    assert len(side['failed_goals']) == node.sup.max_consecutive_failures
    assert 'coverage_of_reachable_free_space' in side and 'recovery_attempts' in side
    assert any(f['reason'] for f in side['remaining_frontiers'])
