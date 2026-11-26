"""LangRobot: 1 leader + N followers (default 6) Ackermann formation in Gazebo Sim (Fortress).

  ros2 launch langrobot_bringup formation_sim.launch.py            # Gazebo + RViz + everything
  ros2 launch langrobot_bringup formation_sim.launch.py gui:=false rviz:=false   # headless

Per robot <ns> in {leader, follower_1..N}:
  * robot_state_publisher in /<ns> with frame_prefix '<ns>/'
  * Gazebo model '<ns>' spawned from /<ns>/robot_description
  * gz_ros2_control controller manager /<ns>/controller_manager
    -> joint_state_broadcaster + ackermann_controller (odom TF <ns>/odom -> <ns>/base_footprint)
Leader only: LiDAR (/leader/scan), SLAM Toolbox (map -> leader/odom, /map), Nav2 in /leader,
  twist_stamper (/leader/cmd_vel -> /leader/cmd_vel_stamped), leader_state_publisher,
  teammate_scan_filter (/leader/scan -> /leader/scan_filtered for SLAM).
Followers: static map -> <ns>/odom at the spawn pose (relative to the leader's start, which
  is SLAM's map origin) and one follower_controller each.
"""
import math
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction, LogInfo)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def slots(cfg):
    """[(name, slot_index, path_offset, lateral_offset)] for the followers."""
    f = cfg['formation']
    n, d = int(f['num_followers']), float(f['spacing'])
    out = []
    for k in range(1, n + 1):
        if f.get('layout', 'column') == 'double_column':
            rank = (k + 1) // 2
            lat = f['lateral_offset'] if k % 2 == 1 else -f['lateral_offset']
            out.append((f'follower_{k}', k, rank * d, float(lat)))
        else:
            out.append((f'follower_{k}', k, k * d, 0.0))
    return out


def controller_yaml(ns, base_cfg, out_dir):
    """Per-robot ros2_control params with fully-qualified node keys and prefixed frames."""
    cm = dict(base_cfg['controller_manager']['ros__parameters'])
    cm['use_sim_time'] = True
    ack = dict(base_cfg['ackermann_controller']['ros__parameters'])
    ack.update({'use_sim_time': True, 'enable_odom_tf': True,
                'odom_frame_id': f'{ns}/odom', 'base_frame_id': f'{ns}/base_footprint',
                # Followers publish at 20 Hz; a dead command source stops the robot within 0.5 s.
                'reference_timeout': 0.5})
    data = {f'/{ns}/controller_manager': {'ros__parameters': cm},
            f'/{ns}/ackermann_controller': {'ros__parameters': ack},
            f'/{ns}/joint_state_broadcaster': {'ros__parameters': {'use_sim_time': True}}}
    path = os.path.join(out_dir, f'{ns}_controllers.yaml')
    with open(path, 'w') as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    return path


def launch_setup(context, *args, **kwargs):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    pkg = get_package_share_directory('langrobot_bringup')
    desc_pkg = get_package_share_directory('ackermann_description')
    ack_bringup = get_package_share_directory('ackermann_bringup')
    with open(lc('formation_config')) as fh:
        cfg = yaml.safe_load(fh)
    with open(os.path.join(ack_bringup, 'config', 'controllers.yaml')) as fh:
        base_ctrl = yaml.safe_load(fh)
    out_dir = tempfile.mkdtemp(prefix='langrobot_')
    use_nav = lc('nav') == 'true'
    loc_mode = lc('follower_localization')
    if loc_mode not in ('external', 'odom'):
        raise RuntimeError("follower_localization must be 'external' or 'odom'")

    lx, ly, lyaw = [float(v) for v in cfg['formation']['leader_spawn']]
    follower_slots = slots(cfg)
    robots = [('leader', lx, ly, lyaw, True)]
    for name, _, off, lat in follower_slots:
        # Spawn on the slot: `off` behind the leader along its heading, `lat` to the left.
        x = lx - off * math.cos(lyaw) - lat * math.sin(lyaw)
        y = ly - off * math.sin(lyaw) + lat * math.cos(lyaw)
        robots.append((name, x, y, lyaw, False))

    actions = [LogInfo(msg=f'LangRobot: {len(robots)} robots, generated params in {out_dir}')]

    # ---------------- Gazebo-ROS bridge: clock, leader LiDAR, ground-truth poses
    bridge_cfg = [
        {'ros_topic_name': '/clock', 'gz_topic_name': '/clock', 'ros_type_name': 'rosgraph_msgs/msg/Clock',
         'gz_type_name': 'gz.msgs.Clock', 'direction': 'GZ_TO_ROS'},
        {'ros_topic_name': '/leader/scan', 'gz_topic_name': '/leader/scan',
         'ros_type_name': 'sensor_msgs/msg/LaserScan', 'gz_type_name': 'gz.msgs.LaserScan',
         'direction': 'GZ_TO_ROS'},
    ]
    # Ground truth (evaluation + simulated follower positioning): each robot model carries a
    # Gazebo OdometryPublisher (20 Hz, robot.xacro ground_truth_pose:=true). /world/<w>/dynamic_pose/info would carry every link of every model
    # (75 poses at ~40 Hz in the warehouse), too heavy for the Python subscribers.
    for r in robots:
        bridge_cfg.append({'ros_topic_name': '/langrobot/ground_truth', 'gz_topic_name': f'/model/{r[0]}/ground_truth/pose',
                           'ros_type_name': 'tf2_msgs/msg/TFMessage', 'gz_type_name': 'gz.msgs.Pose_V',
                           'direction': 'GZ_TO_ROS'})
    bridge_file = os.path.join(out_dir, 'bridge.yaml')
    with open(bridge_file, 'w') as fh:
        yaml.safe_dump(bridge_cfg, fh, sort_keys=False)
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='langrobot_bridge',
                        parameters=[{'config_file': bridge_file, 'use_sim_time': True}], output='screen'))

    # ---------------- Robots
    leader_ready_actions = []
    spawns, spawners, on_ready = [], [], []
    for i, (ns, x, y, yaw, is_leader) in enumerate(robots):
        ctrl_file = controller_yaml(ns, base_ctrl, out_dir)
        urdf = xacro.process_file(
            os.path.join(desc_pkg, 'urdf', 'robot.xacro'),
            mappings={'hardware': 'false', 'namespace': ns, 'frame_prefix': f'{ns}/',
                      'enable_lidar': 'true' if is_leader else 'false', 'enable_camera': 'false',
                      'lidar_topic': f'/{ns}/scan', 'controllers_file': ctrl_file,
                      'ground_truth_pose': 'true'}).toxml()
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            namespace=ns, output='log',
                            parameters=[{'robot_description': urdf, 'use_sim_time': True,
                                         'frame_prefix': f'{ns}/'}]))
        spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                     arguments=['-name', ns, '-topic', f'/{ns}/robot_description',
                                '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', '0.05', '-Y', f'{yaw:.4f}'])
        spawner = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', 'ackermann_controller',
                                  '-c', f'/{ns}/controller_manager',
                                  '--controller-manager-timeout', '180'])
        # Robots are brought up strictly one after another: robot i+1 is spawned only when
        # robot i's controllers are active. Loading ackermann_controller in two controller
        # managers of the same Gazebo process at the same time fails (observed:
        # "parameter '' has invalid type"), so the chain must stay serial.
        if i == 0:
            actions.append(TimerAction(period=5.0, actions=[spawn]))
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner])))
        spawns.append(spawn)
        spawners.append(spawner)
        on_ready.append([])

        # Follower start pose in the leader's start frame (= SLAM map origin).
        dx, dy = x - lx, y - ly
        c, s = math.cos(-lyaw), math.sin(-lyaw)
        mx, my, myaw = c * dx - s * dy, s * dx + c * dy, yaw - lyaw
        if is_leader:
            leader_ready_actions += [
                Node(package='ackermann_bringup', executable='twist_stamper.py', name='twist_stamper',
                     namespace=ns, output='log',
                     parameters=[{'use_sim_time': True, 'frame_id': f'{ns}/base_footprint'}]),
                Node(package='langrobot_formation', executable='teammate_scan_filter', output='screen',
                     parameters=[cfg.get('teammate_scan_filter', {}),
                                 {'use_sim_time': True, 'expected_followers': len(follower_slots)}]),
                Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                     output='log',
                     parameters=[os.path.join(ack_bringup, 'config', 'slam.yaml'),
                                 {'use_sim_time': True, 'odom_frame': 'leader/odom', 'map_frame': 'map',
                                  'base_frame': 'leader/base_footprint',
                                  'scan_topic': '/leader/scan_filtered'}]),
                Node(package='langrobot_formation', executable='leader_state_publisher', output='screen',
                     parameters=[cfg.get('leader_state_publisher', {}), {'use_sim_time': True}]),
            ]
            if use_nav:
                leader_ready_actions.append(TimerAction(period=5.0, actions=[IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'leader_nav.launch.py')))]))
            # SLAM, the scan filter, leader state and Nav2 start only after ALL robots are up
            # (see below): started earlier, SLAM writes the followers into the map while they
            # spawn, before the teammate filter knows their poses.
        elif loc_mode == 'odom':
            # Odometry-only localization: static map -> <ns>/odom at the spawn pose (for RViz;
            # the follower controller gets the same pose as initial_pose). Drifts, see docs.
            actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                                name=f'{ns}_map_to_odom', output='log',
                                arguments=['--x', f'{mx:.4f}', '--y', f'{my:.4f}', '--z', '0', '--yaw', f'{myaw:.4f}',
                                           '--frame-id', 'map', '--child-frame-id', f'{ns}/odom'],
                                parameters=[{'use_sim_time': True}]))
        if not is_leader:
            slot = next(sl for sl in follower_slots if sl[0] == ns)
            params = dict(cfg.get('follower_controller', {}))
            params.update({'robot_name': ns, 'slot_index': slot[1], 'path_offset': slot[2],
                           'lateral_offset': slot[3], 'use_sim_time': True,
                           'localization': loc_mode, 'initial_pose': [mx, my, myaw]})
            if loc_mode == 'external':
                params['odom_reference_offset'] = 0.0  # map->odom correction already absorbs it
            ctrl = Node(package='langrobot_formation', executable='follower_controller',
                        name=f'{ns}_controller', output='screen', parameters=[params])
            on_ready[i].append(ctrl)

    for i, spawner in enumerate(spawners):
        nxt = [spawns[i + 1]] if i + 1 < len(spawns) else [
            LogInfo(msg='LangRobot: all robots up'),
            TimerAction(period=2.0, actions=leader_ready_actions)]
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_ready[i] + nxt)))

    if loc_mode == 'external':
        actions.append(Node(package='langrobot_formation', executable='sim_positioning', output='screen',
                            parameters=[cfg.get('sim_positioning', {}),
                                        {'use_sim_time': True, 'leader_spawn': [lx, ly, lyaw],
                                         'robots': [r[0] for r in robots if not r[4]]}]))
    actions += [
        Node(package='langrobot_formation', executable='formation_visualizer', output='log',
             parameters=[{'use_sim_time': True}]),
        Node(package='langrobot_formation', executable='metrics_logger', output='screen',
             parameters=[{'use_sim_time': True, 'robots': [r[0] for r in robots],
                          'leader_spawn': [lx, ly, lyaw]}],
             condition=IfCondition(LaunchConfiguration('metrics'))),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(pkg, 'rviz', 'formation.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('langrobot_bringup')
    sim_pkg = get_package_share_directory('ackermann_simulation')
    gui = LaunchConfiguration('gui')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                   'gz_sim.launch.py')),
        launch_arguments={'gz_args': [' -r -v 1 ', LaunchConfiguration('gz_extra'), ' ',
                                      LaunchConfiguration('world')],
                          'on_exit_shutdown': 'true'}.items(),
        condition=IfCondition(gui))
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                   'gz_sim.launch.py')),
        launch_arguments={'gz_args': [' -r -s -v 1 ', LaunchConfiguration('world')],
                          'on_exit_shutdown': 'true'}.items(),
        condition=UnlessCondition(gui))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(sim_pkg, 'worlds', 'warehouse.sdf')),
        DeclareLaunchArgument('formation_config', default_value=os.path.join(pkg, 'config', 'formation.yaml')),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('gz_extra', default_value='', description='extra gz sim args'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true', description='start Nav2 for the leader'),
        DeclareLaunchArgument('metrics', default_value='true'),
        DeclareLaunchArgument('follower_localization', default_value='external',
                              description="external: simulated positioning (noisy Gazebo pose, "
                                          "UWB/mocap stand-in) corrects map->odom; odom: wheel odometry only"),
        gazebo, gazebo_headless,
        OpaqueFunction(function=launch_setup),
    ])

