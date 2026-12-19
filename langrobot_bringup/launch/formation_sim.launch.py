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

Swarm mode (swarm_config:=<file>, see swarm_sim.launch.py): all robots spawn at seeded random
poses (prior_map.deployment), the follower controllers start inactive, Nav2 may not plan through
unknown space, and the swarm_mission node runs assembly -> exploration -> map saving.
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
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from langrobot_formation.robot_registry import load_registry


def slots(cfg, follower_names):
    """[(name, slot_index, path_offset, lateral_offset)]: follower k in registry id order -> slot k
    (initial slots only; swarm assembly re-assigns slots at run time)."""
    f = cfg['formation']
    d = float(f['spacing'])
    out = []
    for k, name in enumerate(follower_names, start=1):
        if f.get('layout', 'column') == 'double_column':
            rank = (k + 1) // 2
            lat = f['lateral_offset'] if k % 2 == 1 else -f['lateral_offset']
            out.append((name, k, rank * d, float(lat)))
        else:
            out.append((name, k, k * d, 0.0))
    return out


US_SENSORS = ['front', 'front_left', 'front_right', 'rear', 'rear_left', 'rear_right', 'rear_outer_left',
              'rear_outer_right']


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
    reg = load_registry(lc('robots_config'))            # permanent robot identities
    leader_ns = reg.leader.namespace
    if leader_ns != 'leader':   # Nav2 (leader_nav.launch.py) and SLAM frames are configured for /leader
        raise RuntimeError(f"the registry leader must use namespace 'leader', got {leader_ns!r}")
    use_us = lc('ultrasonic') == 'true'
    use_safety = lc('ultrasonic_safety') == 'true'
    if use_safety and not use_us:
        raise RuntimeError('ultrasonic_safety:=true needs ultrasonic:=true')
    def nominal_topic(ns):   # noqa: E306  nominal controllers publish here; the supervisor forwards
        return f'/{ns}/cmd_vel_nominal' if use_safety else f'/{ns}/cmd_vel_stamped'
    use_nav = lc('nav') == 'true'
    use_fleet = use_safety and lc('fleet_monitor') == 'true'
    loc_mode = lc('follower_localization')
    if loc_mode not in ('external', 'odom'):
        raise RuntimeError("follower_localization must be 'external' or 'odom'")

    swarm_file = lc('swarm_config')
    swarm = None
    if swarm_file:
        with open(swarm_file) as fh:
            swarm = yaml.safe_load(fh)
        if loc_mode != 'external':
            raise RuntimeError('swarm mode needs follower_localization:=external (simulated positioning)')
        if cfg['formation'].get('layout', 'column') != 'column' or \
                abs(float(cfg['formation']['spacing']) - float(swarm['assembly']['spacing'])) > 1e-6:
            raise RuntimeError('swarm mode supports the column layout with formation.spacing == assembly.spacing')
        if int(swarm.get('num_followers', len(reg.followers))) != len(reg.followers):
            raise RuntimeError('swarm num_followers does not match the robot registry')
    cfg['formation']['num_followers'] = len(reg.followers)
    follower_slots = slots(cfg, [r.namespace for r in reg.followers])
    if swarm is not None:
        from langrobot_formation.prior_map import deployment
        poses, _, _ = deployment(swarm, lc('world'), int(lc('seed')))
        lx, ly, lyaw = poses[0]
        robots = [(leader_ns, lx, ly, lyaw, True)] + [
            (name, *poses[k], False) for k, (name, _, _, _) in enumerate(follower_slots, start=1)]
    else:
        lx, ly, lyaw = [float(v) for v in cfg['formation']['leader_spawn']]
        robots = [(leader_ns, lx, ly, lyaw, True)]
        for name, _, off, lat in follower_slots:
            # Spawn on the slot: `off` behind the leader along its heading, `lat` to the left.
            x = lx - off * math.cos(lyaw) - lat * math.sin(lyaw)
            y = ly - off * math.sin(lyaw) + lat * math.cos(lyaw)
            robots.append((name, x, y, lyaw, False))

    actions = [LogInfo(msg=f'LangRobot: {len(robots)} robots ' + ', '.join(
        f'ID {reg.id_of(r[0])}={r[0]}' for r in robots) + f'; generated params in {out_dir}')]
    if swarm is not None:
        actions.append(LogInfo(msg=f"LangRobot swarm deployment (seed {lc('seed')}): " + ', '.join(
            f'{r[0]} ({r[1]:.2f}, {r[2]:.2f}, {r[3]:+.2f})' for r in robots)))
    nav_params = os.path.join(pkg, 'config', 'leader_nav2_params.yaml')
    if swarm is not None and lc('explore') == 'true':
        # Exploration only: never plan through unknown space (the column follows the leader's path).
        # Goal-driven navigation (explore:=false) keeps the original, tested Nav2 parameters, so a
        # 2D Goal Pose may lie in a part of the warehouse that is not mapped yet.
        with open(nav_params) as fh:
            nav_cfg = yaml.safe_load(fh)
        nav_cfg['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
        # Wider, softer inflation in the global costmap: Smac then places the leader's forward-only
        # loops in open space instead of next to walls (the 4.8 m column follows that path).
        gc = nav_cfg['global_costmap']['global_costmap']['ros__parameters']
        gc['inflation_layer'].update({'inflation_radius': 0.8, 'cost_scaling_factor': 2.5})
        nav_params = os.path.join(out_dir, 'leader_nav2_params_swarm.yaml')
        with open(nav_params, 'w') as fh:
            yaml.safe_dump(nav_cfg, fh, sort_keys=False)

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
        if use_us:   # simulated ultrasonic ray cones (see ultrasonic_sim_adapter)
            for s in ('front_array', 'rear_array'):      # cone readings are derived (sim adapter)
                t = f'/{r[0]}/ultrasonic/{s}/scan'
                bridge_cfg.append({'ros_topic_name': t, 'gz_topic_name': t, 'ros_type_name': 'sensor_msgs/msg/LaserScan',
                                   'gz_type_name': 'gz.msgs.LaserScan', 'direction': 'GZ_TO_ROS'})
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
                      'ground_truth_pose': 'true', 'enable_ultrasonic': 'true' if use_us else 'false',
                      'id_color': '{} {} {} 1'.format(*reg.by_namespace(ns).color)}).toxml()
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
                     namespace=ns, output='log', remappings=[('cmd_vel_stamped', nominal_topic(ns))],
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
                     parameters=[cfg.get('leader_state_publisher', {}),
                                 {'use_sim_time': True, 'leader_name': ns, 'robot_id': reg.id_of(ns)}]),
            ]
            if use_nav:
                leader_ready_actions.append(TimerAction(period=5.0, actions=[IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'leader_nav.launch.py')),
                    launch_arguments={'params_file': nav_params}.items())]))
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
            params.update({'robot_name': ns, 'robot_id': reg.id_of(ns), 'cmd_topic': nominal_topic(ns),
                           'slot_index': slot[1], 'path_offset': slot[2],
                           'lateral_offset': slot[3], 'use_sim_time': True,
                           'localization': loc_mode, 'initial_pose': [mx, my, myaw]})
            if loc_mode == 'external':
                params['odom_reference_offset'] = 0.0  # map->odom correction already absorbs it
            params['require_lease'] = use_fleet
            if swarm is not None:
                params['activation_topic'] = '/langrobot/formation_activation'
            ctrl = Node(package='langrobot_formation', executable='follower_controller',
                        name=f'{ns}_controller', output='screen', parameters=[params])
            on_ready[i].append(ctrl)

    for i, spawner in enumerate(spawners):
        nxt = [spawns[i + 1]] if i + 1 < len(spawns) else [
            LogInfo(msg='LangRobot: all robots up'),
            TimerAction(period=2.0, actions=leader_ready_actions)]
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_ready[i] + nxt)))

    if use_us:
        actions.append(Node(package='langrobot_formation', executable='ultrasonic_sim_adapter', output='log',
                            parameters=[{'use_sim_time': True, 'robots': [r[0] for r in robots],
                                         'sensors': US_SENSORS, 'config_file': lc('ultrasonic_config')}]))
    if use_safety:   # one supervisor per robot: the only publisher to /<ns>/cmd_vel_stamped
        for r in robots:
            params = {'use_sim_time': True, 'robot_id': reg.id_of(r[0]), 'robot_name': r[0],
                      'config_file': lc('ultrasonic_config'), 'require_safety_authority': use_fleet}
            if r[4]:   # leader: must have a live LiDAR; waits for a blocked follower
                params['required_scan_topic'] = f'/{r[0]}/scan'
                if use_fleet:
                    params['wait_topic'] = '/langrobot/leader_wait'
            actions.append(Node(package='langrobot_formation', executable='ultrasonic_safety',
                                name='ultrasonic_safety', namespace=r[0], output='screen', parameters=[params]))
    if use_fleet:
        actions.append(Node(package='langrobot_formation', executable='fleet_monitor', output='screen',
                            parameters=[cfg.get('fleet_monitor', {}),
                                        {'use_sim_time': True, 'registry_file': lc('robots_config'),
                                         'require_coordinator': swarm is not None}]))
        if lc('formations') == 'true':
            # The manager starts from the slots the followers were launched with (any spacing / layout).
            actions.append(Node(package='langrobot_formation', executable='formation_manager', output='screen',
                                parameters=[{'use_sim_time': True, 'registry_file': lc('robots_config'),
                                             'initial_path_offsets': [float(s[2]) for s in follower_slots],
                                             'initial_lateral_offsets': [float(s[3]) for s in follower_slots]}]))
    if loc_mode == 'external':
        actions.append(Node(package='langrobot_formation', executable='sim_positioning', output='screen',
                            parameters=[cfg.get('sim_positioning', {}),
                                        {'use_sim_time': True, 'leader_spawn': [lx, ly, lyaw],
                                         'seed': int(lc('noise_seed')),
                                         'robots': [r[0] for r in robots if not r[4]]}]))
    actions += [
        Node(package='langrobot_formation', executable='formation_visualizer', output='log',
             parameters=[{'use_sim_time': True, 'robots': [r.namespace for r in reg.robots],
                          'robot_ids': [r.id for r in reg.robots],
                          'robot_colors': [c for r in reg.robots for c in r.color]}]),
        Node(package='langrobot_formation', executable='metrics_logger', output='screen',
             parameters=[{'use_sim_time': True, 'robots': [r[0] for r in robots],
                          'leader_spawn': [lx, ly, lyaw]}],
             condition=IfCondition(LaunchConfiguration('metrics'))),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', lc('rviz_config') or os.path.join(pkg, 'rviz', 'formation.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')),
             additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'} if lc('rviz_software_gl') == 'true' else {}),
    ]
    if swarm is not None:
        actions.append(Node(package='langrobot_formation', executable='swarm_mission', output='screen',
                            parameters=[{'use_sim_time': True, 'config_file': swarm_file,
                                         'world_file': lc('world'), 'leader_spawn': [lx, ly, lyaw],
                                         'seed': int(lc('seed')), 'explore': lc('explore') == 'true',
                                         'registry_file': lc('robots_config'),
                                         'assembly_mode': lc('assembly_mode'),
                                         'cmd_topic': 'cmd_vel_nominal' if use_safety else 'cmd_vel_stamped',
                                         'safety_enabled': use_safety,
                                         'operator_flow': lc('operator_flow') == 'true'}]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('langrobot_bringup')
    sim_pkg = get_package_share_directory('ackermann_simulation')
    gui = LaunchConfiguration('gui')
    gui_config_arg = PythonExpression(["'--gui-config ' + '", LaunchConfiguration('gui_config'),
                                       "' if '", LaunchConfiguration('gui_config'), "' else ''"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                   'gz_sim.launch.py')),
        launch_arguments={'gz_args': [' -r -v 1 ', LaunchConfiguration('gz_extra'), ' ', gui_config_arg,
                                      ' ', LaunchConfiguration('world')],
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
        DeclareLaunchArgument('gui_config', default_value='',
                              description='Gazebo GUI config file (--gui-config)'),
        DeclareLaunchArgument('rviz_software_gl', default_value='false',
                              description='run RViz with LIBGL_ALWAYS_SOFTWARE=1 '
                                          '(clean xwd screenshots under XWayland)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true', description='start Nav2 for the leader'),
        DeclareLaunchArgument('metrics', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value='', description='RViz config (default formation.rviz)'),
        DeclareLaunchArgument('swarm_config', default_value='',
                              description='swarm mission config (empty = original formation demo)'),
        DeclareLaunchArgument('noise_seed', default_value='-1',
                              description='seed of the simulated positioning noise (-1 = random, logged)'),
        DeclareLaunchArgument('seed', default_value='1', description='swarm mode: random deployment seed'),
        DeclareLaunchArgument('explore', default_value='true', description='swarm mode: explore after assembly'),
        DeclareLaunchArgument('robots_config', default_value=os.path.join(pkg, 'config', 'robots.yaml'),
                              description='robot registry: permanent ids, namespaces, roles'),
        DeclareLaunchArgument('ultrasonic', default_value='true', description='3 front + 5 rear ultrasonic sensors per robot'),
        DeclareLaunchArgument('ultrasonic_safety', default_value='true',
                              description='per-robot ultrasonic safety supervisor in the command path'),
        DeclareLaunchArgument('fleet_monitor', default_value='true',
                              description='swarm safety authority: software E-stop, heartbeat, fault detection'),
        DeclareLaunchArgument('operator_flow', default_value='false',
                              description='swarm mode: operator selects/confirms the formation, starts exploration'),
        DeclareLaunchArgument('formations', default_value='true',
                              description='numeric formation commands (formation_manager)'),
        DeclareLaunchArgument('ultrasonic_config', default_value=os.path.join(pkg, 'config', 'ultrasonic.yaml')),
        DeclareLaunchArgument('assembly_mode', default_value='simultaneous',
                              description='swarm mode: simultaneous | sequential'),
        DeclareLaunchArgument('follower_localization', default_value='external',
                              description="external: simulated positioning (noisy Gazebo pose, "
                                          "UWB/mocap stand-in) corrects map->odom; odom: wheel odometry only"),
        gazebo, gazebo_headless,
        OpaqueFunction(function=launch_setup),
    ])

