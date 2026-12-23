"""launch/mapscale.launch.py builds what each mode, sensor and start formation needs. Nothing is started. Needs a sourced
ROS 2 workspace with this package built (eval/test_fast.sh); skipped otherwise."""
import importlib.util
import os
import re

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SPEC = importlib.util.spec_from_file_location('mapscale_launch', os.path.join(HERE, '..', 'launch', 'mapscale.launch.py'))


def build(**args):
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    ctx = LaunchContext()
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            ctx.launch_configurations[a.name] = ''.join(s.perform(ctx) for s in a.default_value or [])
    unknown = set(args) - set(ctx.launch_configurations)
    assert not unknown, unknown
    ctx.launch_configurations.update({k: str(v) for k, v in args.items()})
    return nodes(m.setup(ctx))


def nodes(actions):
    """Executables of all Node actions, also those behind timers and event handlers."""
    out = []
    for a in actions:
        if isinstance(a, Node):
            ns = a._Node__node_namespace
            name = a._Node__node_executable
            out.append((ns if isinstance(ns, str) else None, name if isinstance(name, str) else str(name)))
        elif isinstance(a, TimerAction):
            out += nodes(a.actions)
        elif isinstance(a, RegisterEventHandler):
            h = a.event_handler
            follow = getattr(h, '_OnActionEventBase__actions_on_event', None) or \
                getattr(h, '_BaseEventHandler__actions_on_event', None) or []
            out += nodes(follow)
    return out


TEAM = {'world': 'depot', 'layout': 'assembled_column_08', 'n': 3, 'strategy': 'sector_division', 'planning_map': 'true'}
STATION = {'allocator.py', 'merger.py', 'coordinator.py', 'division_leader.py', 'reservation.py'}
ROBOT = {'twist_stamper.py', 'ultrasonic_safety', 'separation_guard.py', 'team_awareness.py', 'async_slam_toolbox_node',
         'nav_stack', 'explorer.py'}


def names(found):
    return {n for _, n in found}


def test_station_runs_the_team_nodes_and_no_robot():
    got = names(build(mode='station', **TEAM))
    assert STATION <= got and not got & (ROBOT | {'create', 'spawner'})


@pytest.mark.parametrize('robot', ['robot1', 'robot3'])
def test_robot_runs_its_own_stack_with_the_whole_safety_chain(robot):
    got = build(mode='robot', robot=robot, **TEAM)
    assert ROBOT <= names(got) and not names(got) & (STATION | {'create'})
    assert {'ros2_control_node', 'wheel_gyro_odometry.py', 'sllidar_node', 'robot_state_publisher'} <= names(got)
    assert {ns for ns, _ in got if ns} == {robot}


def test_ultrasonic_board_is_started_only_on_a_physical_robot_with_a_port():
    assert 'ultrasonic_serial.py' in names(build(mode='robot', robot='robot1', ultrasonic_port='/dev/ttyUSB1', **TEAM))
    assert 'ultrasonic_serial.py' not in names(build(mode='robot', robot='robot1', **TEAM))
    assert 'ultrasonic_serial.py' not in names(build(mode='sim', ultrasonic_port='/dev/ttyUSB1', **TEAM))


def test_robot_against_a_simulator_starts_no_hardware():
    got = names(build(mode='robot', robot='robot2', hardware='false', use_sim_time='true', **TEAM))
    assert ROBOT <= got and not got & {'ros2_control_node', 'wheel_gyro_odometry.py', 'sllidar_node', 'robot_state_publisher'}


def test_hardware_with_simulated_time_and_a_robot_without_a_name_are_refused():
    with pytest.raises(RuntimeError, match='use_sim_time'):
        build(mode='robot', robot='robot1', use_sim_time='true', **TEAM)
    with pytest.raises(RuntimeError, match='robot:='):
        build(mode='robot', **TEAM)
    with pytest.raises(RuntimeError, match='mode'):
        build(mode='swarm', **TEAM)


def test_depth_camera_replaces_the_lidar():
    assert 'depth_scan.py' in names(build(mode='robot', robot='robot1', sensor='rgbd', **TEAM))
    assert 'sllidar_node' not in names(build(mode='robot', robot='robot1', sensor='rgbd', **TEAM))
    assert 'depth_scan.py' not in names(build(mode='robot', robot='robot1', **TEAM))
    with pytest.raises(KeyError):
        build(mode='station', sensor='sonar', **TEAM)


@pytest.mark.parametrize('mode', ['sim', 'gazebo'])
def test_depth_camera_in_the_simulator(mode):
    """n2_rgbd_c2 2026-12-22: the launch ended with an empty error; only mode robot was tested with the camera."""
    got = names(build(mode=mode, sensor='rgbd', **TEAM))
    assert ('depth_scan.py' in got) == (mode == 'sim') and 'create' in got
    assert ('wheel_gyro_odometry.py' in got) == (mode == 'sim')            # its map is built on wheels + gyro
    assert 'ekf_node' not in got and 'ekf_node' in names(build(mode='sim', sensor='rgbd', odometry='ekf', **TEAM))
    assert 'wheel_gyro_odometry.py' not in names(build(mode='sim', **TEAM))   # LiDAR: unchanged


def test_the_camera_robot_has_a_depth_sensor_and_no_lidar():
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    prof = {'link': 'camera_link', 'image': [320, 200], 'rate_hz': 5, 'fov': 1.5, 'range': [0.3, 6.0]}
    robot = '<robot><link name="camera_link"></link></robot>'
    out = m.add_depth_camera(robot, 'robot1', prof)
    assert out.count('<sensor name="robot1_imu_sensor" type="imu">') == 1 and '"imu_sensor"' not in out   # one name per robot
    assert out.count('type="depth_camera"') == 1 and '/robot1/depth' in out and out.endswith('</robot>')
    with pytest.raises(RuntimeError, match='LiDAR'):
        m.add_depth_camera(robot.replace('</robot>', '<sensor name="lidar" type="gpu_lidar"/></robot>'), 'robot1', prof)
    with pytest.raises(RuntimeError, match='link'):
        m.add_depth_camera('<robot></robot>', 'robot1', prof)


def test_any_formation_can_be_the_start_layout():
    got = build(mode='sim', **dict(TEAM, layout='formation:wedge:0.9@0,0,0', n=5))
    assert STATION <= names(got)


def test_planner_uses_the_maps_resolution_and_a_radius_the_robot_can_drive():
    """Found 2026-12-22: with the costmap's 0.1 m of leader_nav2_params.yaml and a 0.05 m map that arrives later, the planner used half
    its turning radius: curves of 0.40 m for a robot that turns 0.60 m."""
    import yaml
    spec = importlib.util.spec_from_file_location('source_logic', os.path.join(HERE, '..', 'langrobot_mapscale', 'logic.py'))
    logic = importlib.util.module_from_spec(spec)            # the source, not the installed build
    spec.loader.exec_module(logic)
    mod = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(mod)
    root = os.path.join(HERE, '..', '..')
    with open(os.path.join(root, 'langrobot_bringup', 'config', 'leader_nav2_params.yaml')) as fh:
        cfg = mod.nav_params(yaml.safe_load(fh), 'robot3', team_map=True)
    with open(os.path.join(root, 'ackermann_bringup', 'config', 'slam.yaml')) as fh:
        slam = next(iter(yaml.safe_load(fh).values()))['ros__parameters']
    assert cfg['global_costmap']['global_costmap']['ros__parameters']['resolution'] == slam['resolution']
    assert 0.601 < cfg['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'] <= 0.8
    assert logic.MATE_START_GAP >= mod.PLANNER_RADIUS_M + 0.2 - 1e-9


@pytest.mark.parametrize('n', [1, 3])
def test_every_team_size_gets_the_planner_with_the_real_turning_radius(monkeypatch, n):
    """n1_rgbd_w1 2026-12-23: 'auto' switched it on only for more than one robot; the single robot circled around its goals."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(str(d)), dump(d, *a, **k))[1])
    build(mode='sim', **dict(TEAM, layout='formation:column:0.8@0,0,0', n=n))
    nav = [t for t in seen if 'minimum_turning_radius' in t and 'bt_navigator' not in t]      # the generated files, not their source
    assert nav and all("'minimum_turning_radius': 0.7" in t and "/map_nav" in t for t in nav)


@pytest.mark.parametrize('sensor, layers', [('lidar', ['static_layer', 'obstacle_layer', 'inflation_layer']),
                                            ('rgbd', ['static_layer', 'inflation_layer'])])
def test_a_forward_camera_plans_without_the_obstacle_memory(monkeypatch, sensor, layers):
    """n1_rgbd_w2 2026-12-23: marks that a forward camera can never clear closed the only way out of an aisle."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(d), dump(d, *a, **k))[1])
    build(mode='sim', **dict(TEAM, sensor=sensor))
    nav = [d for d in seen if isinstance(d, dict) and 'global_costmap' in d and 'bt_navigator' not in d]
    assert nav
    for d in nav:
        assert d['global_costmap']['global_costmap']['ros__parameters']['plugins'] == layers
        assert 'scan' in str(d['local_costmap'])                      # the collision check while driving keeps the sensor
        loc = d['local_costmap']['local_costmap']['ros__parameters']
        # n7_rgbd_wedge_w2: teammates that a camera no longer sees stayed as ghosts; they come from a grid drawn anew
        assert ('team_layer' in loc['plugins']) == (sensor == 'rgbd') and ('teammates' in loc['obstacle_layer']) == (sensor == 'lidar')
        # n1_rgbd_w3: crossing the goal at the start of a loop counted as arriving; the finish line ends a camera robot's goal
        assert d['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance'] == (0.25 if sensor == 'lidar' else 0.05)


def test_loop_closures_with_an_uncertain_place_are_refused(monkeypatch):
    """n7_factory_w3 2026-12-22: false loop closure in a long aisle, robot1 0.76 m wrong. Only the strategy sector_division is changed."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(d), dump(d, *a, **k))[1])
    for strategy in ('sector_division', 'coop'):
        seen.clear()
        build(mode='sim', **dict(TEAM, strategy=strategy))
        text = [str(d) for d in seen if 'loop_match_maximum_variance_coarse' in str(d)]
        assert text and all(("'loop_match_maximum_variance_coarse': 0.3" in t) == (strategy == 'sector_division') for t in text)


def test_every_module_a_node_imports_is_installed():
    """langrobot_mapscale/direction.py was missing in CMakeLists.txt when it was new: every offline test passed, the leader would not have started."""
    import ast
    with open(os.path.join(HERE, '..', 'CMakeLists.txt')) as fh:
        cmake = fh.read()
    own = {f[:-3] for f in os.listdir(os.path.join(HERE, '..', 'langrobot_mapscale')) if f.endswith('.py')}
    todo = [p for p in re.findall(r'\b((?:scripts|langrobot_mapscale)/\w+\.py)', cmake)]
    missing = set()
    for path in todo:
        with open(os.path.join(HERE, '..', path)) as fh:
            tree = ast.parse(fh.read())
        for node in ast.walk(tree):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ''] if isinstance(node, ast.ImportFrom) else []
            missing |= {n for n in names if n in own and f'langrobot_mapscale/{n}.py' not in cmake}
    assert not missing
