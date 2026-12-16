import math
import os
import sys

import yaml

HERE = os.path.dirname(__file__)
PKG = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(PKG, 'langrobot_stage1'), os.path.join(PKG, 'eval')]

import logic  # noqa: E402
import score  # noqa: E402

PARAMS = os.path.join(PKG, '..', 'langrobot_bringup', 'config', 'leader_nav2_params.yaml')


def load_launch():
    import importlib.util
    spec = importlib.util.spec_from_file_location('stage1', os.path.join(PKG, 'launch', 'stage1.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_mapping_is_off_by_default_and_only_includes_the_original_sim():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    mod = load_launch()
    context = LaunchContext()
    for action in mod.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['mapping'] == 'false'
    actions = mod.setup(context)
    assert len(actions) == 1 and isinstance(actions[0], IncludeLaunchDescription)
    assert not actions[0].launch_arguments
    actions[0].launch_description_source.get_launch_description(context)
    assert actions[0].launch_description_source.location.endswith('ackermann_simulation/launch/sim.launch.py')


def test_nav2_params_leave_the_file_and_the_robot_limits_alone():
    with open(PARAMS) as fh:
        base = yaml.safe_load(fh)
    before = yaml.safe_dump(base)
    cfg = logic.nav2_params(base)
    assert yaml.safe_dump(base) == before
    assert cfg['controller_server'] == base['controller_server']
    assert cfg['velocity_smoother'] == base['velocity_smoother']
    assert not cfg['planner_server']['ros__parameters']['GridBased']['allow_unknown']
    for name in ('local_costmap', 'global_costmap'):
        layer = cfg[name][name]['ros__parameters']['obstacle_layer']
        assert layer['observation_sources'] == 'scan' and 'teammates' not in layer


def test_stop_conditions():
    stop = logic.stop_condition
    assert stop(1201, 1200, True, False, 0, 3, True) == logic.TIME_LIMIT
    assert stop(10, 1200, True, False, 0, 3, True) is None
    assert stop(10, 1200, True, True, 0, 3, True) == logic.STUCK
    assert stop(10, 1200, False, True, 2, 3, True) is None
    assert stop(10, 1200, False, True, 3, 3, True) == logic.COMPLETED
    assert stop(10, 1200, False, True, 3, 3, False) == logic.NO_FRONTIER


def test_gap_to_box_and_cylinder():
    wall = ('box', 1.0, 0.0, 0.0, 0.2, 2.0)
    assert math.isclose(score.gap((0.0, 0.0, 0.0), wall), 0.9 - 0.17)
    assert score.gap((0.8, 0.0, 0.0), wall) == 0.0
    assert math.isclose(score.gap((0.0, 0.0, 0.0), ('cyl', 0.0, 0.5, 0.1)), 0.5 - 0.1 - 0.1)


def test_safety_counts_episodes():
    wall = [('box', 1.0, 0.0, 0.0, 0.2, 2.0)]
    track = [(0.0, 0.0, 0.0), (0.66, 0.0, 0.0), (0.8, 0.0, 0.0), (0.8, 0.0, 0.0), (0.0, 0.0, 0.0)]
    out = score.safety(track, wall)
    assert (out['collisions'], out['near_collisions']) == (1, 1)


def test_explorer_node_starts_and_finishes(tmp_path):
    import importlib.util

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    spec = importlib.util.spec_from_file_location('explorer', os.path.join(PKG, 'scripts', 'explorer.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    rclpy.init(args=['--ros-args', '-p', f'out_dir:={tmp_path}'], domain_id=87)
    try:
        node = mod.Explorer()
        node.tick()
        m = OccupancyGrid()
        m.info.width = m.info.height = 10
        m.info.resolution = 0.05
        m.data = [0] * 100
        node.map_msg, node.t_start = m, 0.0
        node.finish('TIME_LIMIT')
        node.destroy_node()
    finally:
        rclpy.shutdown()
    assert (tmp_path / 'map.pgm').exists() and (tmp_path / 'exploration.json').exists()


def test_min_gap_is_reported_even_when_far():
    out = score.safety([(0.0, 0.0, 0.0)], [('box', 3.0, 0.0, 0.0, 0.2, 0.2)])
    assert math.isclose(out['min_gap_m'], 2.73, abs_tol=1e-3)
