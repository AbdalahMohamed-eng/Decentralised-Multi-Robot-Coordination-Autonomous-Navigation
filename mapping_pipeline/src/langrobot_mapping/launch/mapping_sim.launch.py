"""Mapping mode in Gazebo: n robots in k teams, unknown map (approved proposal 2026-12-16).

  ros2 launch langrobot_mapping mapping_sim.launch.py n:=4 k:=1 seed:=1

Each team is a column: the leader runs SLAM Toolbox and Nav2, followers localise with AMCL on the
leader's live map. map_merge joins the team maps; mapping_coordinator hands out frontiers.
The world file goes to Gazebo only; robots are told their start poses relative to team 1's leader.
The live packages are used as installed and not modified.
"""
import json
import math
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

from langrobot_formation.robot_registry import load_registry
from langrobot_mapping.mapping_logic import nav2_params, relative, team_registry, team_split

DEV = os.path.expanduser('~/ackermann_ws/mapping_dev')
US_SENSORS = ['front', 'front_left', 'front_right', 'rear', 'rear_left', 'rear_right', 'rear_outer_left',
              'rear_outer_right']
NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
# Global topics of the column stack; with more than one team each team gets its own copy.
TEAM_TOPICS = ['leader_state', 'leader_trajectory', 'leader_trajectory_path', 'follower_states', 'safety_state',
               'leader_wait', 'leadership', 'fleet_status', 'fleet_events', 'coordinator_heartbeat',
               'trajectory_control', 'reseed_trajectory', 'hold_request', 'formation_assignment']
EXPLORE = {'min_frontier_size': 0.5, 'goal_clearance': 0.6, 'loop_margin': 0.3, 'loop_max_unknown': 0.7,
           'min_goal_distance': 1.5, 'corridor_clearance': 0.35, 'view_distance': 8.0, 'teammate_radius': 0.4,
           'turn_radius': 0.8}


def controller_yaml(ns, base, out_dir):
    cm = dict(base['controller_manager']['ros__parameters'], use_sim_time=True)
    ack = dict(base['ackermann_controller']['ros__parameters'], use_sim_time=True, enable_odom_tf=True,
               odom_frame_id=f'{ns}/odom', base_frame_id=f'{ns}/base_footprint', reference_timeout=0.5)
    path = os.path.join(out_dir, f'{ns}_controllers.yaml')
    with open(path, 'w') as fh:
        yaml.safe_dump({f'/{ns}/controller_manager': {'ros__parameters': cm},
                        f'/{ns}/ackermann_controller': {'ros__parameters': ack},
                        f'/{ns}/joint_state_broadcaster': {'ros__parameters': {'use_sim_time': True}}},
                       fh, sort_keys=False)
    return path


def write_yaml(out_dir, name, data):
    path = os.path.join(out_dir, name)
    with open(path, 'w') as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    return path


def read_yaml(*path):
    with open(os.path.join(*path)) as fh:
        return yaml.safe_load(fh)


def nav2_nodes(pkg, ns, params_file):
    bt = os.path.join(pkg, 'config', 'leader_nav2_bt.xml')
    params = ParameterFile(RewrittenYaml(
        source_file=params_file, root_key=ns,
        param_rewrites={'default_nav_to_pose_bt_xml': bt, 'default_nav_through_poses_bt_xml': bt},
        convert_types=True), allow_substs=True)
    remaps = {'controller_server': [('cmd_vel', 'cmd_vel_nav')],
              'velocity_smoother': [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]}
    packages = {'controller_server': 'nav2_controller', 'planner_server': 'nav2_planner',
                'behavior_server': 'nav2_behaviors', 'bt_navigator': 'nav2_bt_navigator',
                'velocity_smoother': 'nav2_velocity_smoother'}
    nodes = [Node(package=packages[n], executable=n, name=n, namespace=ns, output='screen', parameters=[params],
                  remappings=remaps.get(n, [])) for n in NAV_NODES]
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', namespace=ns, output='screen',
                      parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': NAV_NODES,
                                   'bond_timeout': 8.0}]))
    return nodes


def amcl_params(ns, leader, pose):
    return {'use_sim_time': True, 'global_frame_id': f'{leader}/map', 'odom_frame_id': f'{ns}/odom',
            'base_frame_id': f'{ns}/base_footprint', 'scan_topic': f'/{ns}/scan', 'map_topic': f'/{leader}/map',
            'first_map_only': False, 'set_initial_pose': True, 'tf_broadcast': True, 'transform_tolerance': 1.0,
            'initial_pose': {'x': pose[0], 'y': pose[1], 'z': 0.0, 'yaw': pose[2]},
            'robot_model_type': 'nav2_amcl::DifferentialMotionModel', 'min_particles': 200,
            'max_particles': 1000, 'update_min_d': 0.1, 'update_min_a': 0.15, 'resample_interval': 1,
            'alpha1': 0.1, 'alpha2': 0.1, 'alpha3': 0.1, 'alpha4': 0.1,
            'laser_model_type': 'likelihood_field', 'max_beams': 60, 'laser_min_range': 0.2,
            'laser_max_range': 10.0, 'recovery_alpha_slow': 0.0, 'recovery_alpha_fast': 0.0}


def launch_setup(context, *args, **kwargs):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    pkg = get_package_share_directory('langrobot_bringup')
    desc = get_package_share_directory('ackermann_description')
    ack = get_package_share_directory('ackermann_bringup')
    out = tempfile.mkdtemp(prefix='langrobot_mapping_')
    n, k, seed = int(lc('n')), int(lc('k')), int(lc('seed'))

    reg = load_registry(lc('robots_config'))
    raw_robots = read_yaml(lc('robots_config'))['robots']
    order = [reg.leader.namespace] + [r.namespace for r in reg.followers]
    teams = team_split(order, n, k)
    with open(lc('sites')) as fh:
        sites = json.load(fh)['start_poses_x_y_yaw']
    if str(n) not in sites or str(seed) not in sites[str(n)]:
        raise RuntimeError(f'no start poses for n={n}, seed={seed} in {lc("sites")}')
    world_pose = dict(zip(order[:n], [tuple(p) for p in sites[str(n)][str(seed)]]))
    # what the robots are told: start poses relative to team 1's leader (frame `map`)
    start = {ns: relative(world_pose[order[0]], p) for ns, p in world_pose.items()}

    cfg = read_yaml(pkg, 'config', 'formation.yaml')
    spacing = float(cfg['formation']['spacing'])
    base_ctrl = read_yaml(ack, 'config', 'controllers.yaml')
    slam_base = read_yaml(ack, 'config', 'slam.yaml')['slam_toolbox']['ros__parameters']
    nav_base = read_yaml(pkg, 'config', 'leader_nav2_params.yaml')
    us = read_yaml(pkg, 'config', 'ultrasonic.yaml')
    us['robots'] = {reg.id_of(t[0]): dict(us['robots'].get(1, {})) for t in teams}   # every leader brakes like one
    us_file = write_yaml(out, 'ultrasonic.yaml', us)

    def topic(i, name):
        return f'/langrobot/{name}' if k == 1 else f'/langrobot/team_{i + 1}/{name}'

    def remaps(i):
        return [] if k == 1 else [(f'/langrobot/{t}', topic(i, t)) for t in TEAM_TOPICS]

    def team_ns(i):
        return '' if k == 1 else f'langrobot/team_{i + 1}'

    team_of = {ns: i for i, team in enumerate(teams) for ns in team}
    leaders = [t[0] for t in teams]
    actions = [LogInfo(msg=f'Mapping mode: n={n} k={k} seed={seed} teams={teams}; generated files in {out}')]

    bridge = [{'ros_topic_name': '/clock', 'gz_topic_name': '/clock', 'ros_type_name': 'rosgraph_msgs/msg/Clock',
               'gz_type_name': 'gz.msgs.Clock', 'direction': 'GZ_TO_ROS'}]
    for ns in order[:n]:
        bridge.append({'ros_topic_name': '/langrobot/ground_truth', 'gz_topic_name': f'/model/{ns}/ground_truth/pose',
                       'ros_type_name': 'tf2_msgs/msg/TFMessage', 'gz_type_name': 'gz.msgs.Pose_V',
                       'direction': 'GZ_TO_ROS'})
        for t in (f'/{ns}/scan', f'/{ns}/ultrasonic/front_array/scan', f'/{ns}/ultrasonic/rear_array/scan'):
            bridge.append({'ros_topic_name': t, 'gz_topic_name': t, 'ros_type_name': 'sensor_msgs/msg/LaserScan',
                           'gz_type_name': 'gz.msgs.LaserScan', 'direction': 'GZ_TO_ROS'})
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='langrobot_bridge',
                        parameters=[{'config_file': write_yaml(out, 'bridge.yaml', bridge), 'use_sim_time': True}],
                        output='screen'))

    # ---------------- per team
    leader_actions, nav_actions, loc_actions, controllers = [], [], [], {}
    for i, team in enumerate(teams):
        lead, followers = team[0], team[1:]
        others = [ns for ns in order[:n] if ns != lead]
        leader_actions += [
            Node(package='tf2_ros', executable='static_transform_publisher', name=f'{lead}_map_frame', output='log',
                 arguments=['--x', f'{start[lead][0]:.4f}', '--y', f'{start[lead][1]:.4f}', '--z', '0',
                            '--yaw', f'{start[lead][2]:.4f}', '--frame-id', 'map', '--child-frame-id', f'{lead}/map'],
                 parameters=[{'use_sim_time': True}]),
            Node(package='ackermann_bringup', executable='twist_stamper.py', name='twist_stamper', namespace=lead,
                 output='log', remappings=[('cmd_vel_stamped', f'/{lead}/cmd_vel_nominal')],
                 parameters=[{'use_sim_time': True, 'frame_id': f'{lead}/base_footprint'}]),
            Node(package='langrobot_mapping', executable='team_obstacles', name='team_obstacles', namespace=lead,
                 output='screen', remappings=remaps(i) + [('/leader/teammates_cloud', f'/{lead}/teammates_cloud')],
                 parameters=[cfg.get('teammate_scan_filter', {}),
                             {'use_sim_time': True, 'expected_followers': len(others),
                              'input_topic': f'/{lead}/scan', 'output_topic': f'/{lead}/scan_filtered',
                              'fallback_frame': f'{lead}/odom', 'team_start': [float(v) for v in start[lead]],
                              'known_names': others or [''],
                              'known_starts': [float(v) for ns in others for v in start[ns]] or [0.0],
                              'extra_follower_topics': [topic(j, 'follower_states')
                                                        for j in range(k) if j != i] or [''],
                              'extra_leader_topics': [topic(j, 'leader_state')
                                                      for j in range(k) if j != i] or ['']}]),
            Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', namespace=lead,
                 output='log', remappings=[('/map_metadata', f'/{lead}/map_metadata')],
                 parameters=[dict(slam_base, use_sim_time=True, odom_frame=f'{lead}/odom', map_frame=f'{lead}/map',
                                  base_frame=f'{lead}/base_footprint', scan_topic=f'/{lead}/scan_filtered',
                                  map_name=f'/{lead}/map')]),
            Node(package='langrobot_formation', executable='leader_state_publisher', namespace=team_ns(i),
                 output='screen', remappings=remaps(i),
                 parameters=[cfg.get('leader_state_publisher', {}),
                             {'use_sim_time': True, 'leader_name': lead, 'robot_id': reg.id_of(lead)}]),
        ]
        params_file = write_yaml(out, f'{lead}_nav2.yaml', nav2_params(nav_base, lead))
        nav_actions += nav2_nodes(pkg, lead, params_file)

        for slot, ns in enumerate(followers, start=1):
            team_pose = relative(start[lead], start[ns])
            loc_actions += [
                Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=ns, output='log',
                     parameters=[amcl_params(ns, lead, team_pose)]),
                Node(package='langrobot_mapping', executable='localisation_bridge', name='localisation_bridge',
                     namespace=ns, output='screen',
                     parameters=[{'use_sim_time': True, 'robot': ns, 'team_start': [float(v) for v in start[lead]]}]),
            ]
            params = dict(cfg.get('follower_controller', {}))
            params.update({'use_sim_time': True, 'robot_name': ns, 'robot_id': reg.id_of(ns),
                           'cmd_topic': f'/{ns}/cmd_vel_nominal', 'slot_index': slot, 'path_offset': slot * spacing,
                           'lateral_offset': 0.0, 'localization': 'external', 'odom_reference_offset': 0.0,
                           'initial_pose': [float(v) for v in start[ns]], 'require_lease': True})
            controllers[ns] = Node(package='langrobot_formation', executable='follower_controller',
                                   name=f'{ns}_controller', output='screen', parameters=[params], remappings=remaps(i))
        if followers:
            loc_actions.append(Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_localisation', namespace=team_ns(i), output='screen',
                parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 0.0,
                             'node_names': [f'/{ns}/amcl' for ns in followers]}]))

        team_file = write_yaml(out, f'team_{i + 1}_robots.yaml', {'robots': team_registry(raw_robots, team)})
        actions.append(Node(package='langrobot_formation', executable='fleet_monitor', namespace=team_ns(i),
                            output='screen', remappings=remaps(i),
                            parameters=[cfg.get('fleet_monitor', {}),
                                        {'use_sim_time': True, 'registry_file': team_file,
                                         'require_coordinator': lc('explore') == 'true'}]))

    # ---------------- robots, spawned strictly one after another (see formation_sim.launch.py)
    spawns, spawners = [], []
    for ns in order[:n]:
        x, y, yaw = world_pose[ns]
        urdf = xacro.process_file(
            os.path.join(desc, 'urdf', 'robot.xacro'),
            mappings={'hardware': 'false', 'namespace': ns, 'frame_prefix': f'{ns}/', 'enable_lidar': 'true',
                      'enable_camera': 'false', 'lidar_topic': f'/{ns}/scan',
                      'controllers_file': controller_yaml(ns, base_ctrl, out), 'ground_truth_pose': 'true',
                      'enable_ultrasonic': 'true',
                      'id_color': '{} {} {} 1'.format(*reg.by_namespace(ns).color)}).toxml()
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
                            output='log', parameters=[{'robot_description': urdf, 'use_sim_time': True,
                                                       'frame_prefix': f'{ns}/'}]))
        spawns.append(Node(package='ros_gz_sim', executable='create', output='screen',
                           arguments=['-name', ns, '-topic', f'/{ns}/robot_description', '-x', f'{x:.3f}',
                                      '-y', f'{y:.3f}', '-z', '0.05', '-Y', f'{yaw:.4f}']))
        spawners.append(Node(package='controller_manager', executable='spawner', output='screen',
                             arguments=['joint_state_broadcaster', 'ackermann_controller',
                                        '-c', f'/{ns}/controller_manager', '--controller-manager-timeout', '180']))
    actions.append(TimerAction(period=5.0, actions=[spawns[0]]))
    last = [LogInfo(msg='LangRobot: all robots up'),
            TimerAction(period=2.0, actions=leader_actions),
            TimerAction(period=7.0, actions=nav_actions + loc_actions)]
    for j, ns in enumerate(order[:n]):
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawns[j], on_exit=[spawners[j]])))
        then = ([controllers[ns]] if ns in controllers else []) + ([spawns[j + 1]] if j + 1 < n else last)
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawners[j], on_exit=then)))

    # ---------------- shared
    actions.append(Node(package='langrobot_formation', executable='ultrasonic_sim_adapter', output='log',
                        parameters=[{'use_sim_time': True, 'robots': order[:n], 'sensors': US_SENSORS,
                                     'config_file': us_file}]))
    for ns in order[:n]:
        i = team_of[ns]
        params = {'use_sim_time': True, 'robot_id': reg.id_of(ns), 'robot_name': ns, 'config_file': us_file,
                  'require_safety_authority': True, 'required_scan_topic': f'/{ns}/scan'}
        if ns == teams[i][0]:
            params['wait_topic'] = topic(i, 'leader_wait')
        actions.append(Node(package='langrobot_formation', executable='ultrasonic_safety', name='ultrasonic_safety',
                            namespace=ns, output='screen', parameters=[params], remappings=remaps(i)))
    actions.append(Node(package='langrobot_mapping', executable='map_merge', output='screen',
                        parameters=[{'use_sim_time': True, 'leaders': leaders,
                                     'starts': [float(v) for ns in leaders for v in start[ns]]}]))
    actions.append(Node(package='langrobot_mapping', executable='mapping_coordinator', output='screen',
                        parameters=[dict(EXPLORE, use_sim_time=True, leaders=leaders,
                                         members=[','.join(t[1:]) for t in teams], explore=lc('explore') == 'true',
                                         time_limit=float(lc('time_limit')), out_dir=lc('out_dir'))]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('langrobot_bringup')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                   'gz_sim.launch.py')),
        launch_arguments={'gz_args': [LaunchConfiguration('gz_args'), ' ', LaunchConfiguration('world')],
                          'on_exit_shutdown': 'true'}.items())
    args = {'n': '4', 'k': '1', 'seed': '1', 'world': os.path.join(DEV, 'worlds', 'rack_tune.sdf'),
            'sites': os.path.join(DEV, 'worlds', 'rack_sites.json'), 'explore': 'true', 'time_limit': '600.0',
            'out_dir': '~/.ros/langrobot_mapping', 'gz_args': '-r -s -v 1',
            'robots_config': os.path.join(pkg, 'config', 'robots.yaml')}
    return LaunchDescription([DeclareLaunchArgument(a, default_value=v) for a, v in args.items()]
                             + [gazebo, OpaqueFunction(function=launch_setup)])
