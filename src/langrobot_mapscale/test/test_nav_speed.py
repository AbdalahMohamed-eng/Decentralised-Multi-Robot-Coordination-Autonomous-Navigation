"""Launch-time nav_speed (launch/mapscale.launch.py nav_params): only RPP desired_linear_vel changes. No ROS graph;
skipped where nav2_common or langrobot_bringup is not installed."""
import importlib.util
import os

import pytest


def load_launch():
    pytest.importorskip('nav2_common')
    path = os.path.join(os.path.dirname(__file__), '..', 'launch', 'mapscale.launch.py')
    spec = importlib.util.spec_from_file_location('mapscale_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_nav_speed_only_changes_desired_linear_vel():
    import yaml
    launch = load_launch()
    share = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'langrobot_bringup', 'config')
    path = os.path.join(share, 'leader_nav2_params.yaml')
    if not os.path.exists(path):
        pytest.skip('langrobot_bringup not installed')
    with open(path) as fh:
        base = yaml.safe_load(fh)
    a = launch.nav_params(base, 'robot1')
    b = launch.nav_params(base, 'robot1', nav_speed=0.45)
    fa = a['controller_server']['ros__parameters']['FollowPath']
    fb = b['controller_server']['ros__parameters']['FollowPath']
    assert fa['desired_linear_vel'] == 0.3 and fb['desired_linear_vel'] == 0.45
    assert {k: v for k, v in fa.items() if k != 'desired_linear_vel'} == \
        {k: v for k, v in fb.items() if k != 'desired_linear_vel'}
    assert launch.RPP['desired_linear_vel'] == 0.3                 # the module constant is not mutated
    assert launch.NAV_SPEED_LIMIT == 0.5
