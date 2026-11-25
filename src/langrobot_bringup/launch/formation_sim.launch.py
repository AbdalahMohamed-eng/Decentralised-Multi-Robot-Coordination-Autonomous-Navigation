"""Seven-robot Ackermann leader-follower simulation -- single entry point.

    ros2 launch langrobot_bringup formation_sim.launch.py

Arguments: num_followers (6), spacing (0.8), world, leader_x/leader_y/leader_yaw,
           spawn_delay, ctrl_delay, metrics (false), rviz (false).

NOT YET RUN: this file was written without access to a ROS 2 / Gazebo machine.
See docs/SIMULATION_GUIDE.md for the validation steps.
"""
import math
import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)

from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from langrobot_formation import config_gen


def _setup(context, *args, **kwargs):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    n_f = int(lc('num_followers'))
    spacing = float(lc('spacing'))
    lx, ly, lyaw = float(lc('leader_x')), float(lc('leader_y')), float(lc('leader_yaw'))
    spawn_delay = float(lc('spawn_delay'))
    ctrl_delay = float(lc('ctrl_delay'))

    ab = get_package_share_directory('ackermann_bringup')
    asim = get_package_share_directory('ackermann_simulation')
    lb = get_package_share_directory('langrobot_bringup')
    lf = get_package_share_directory('langrobot_formation')
    xacro_file = os.path.join(lb, 'urdf', 'langrobot_robot.urdf.xacro')
    world = lc('world') or os.path.join(asim, 'worlds', 'warehouse.sdf')

    tmp = tempfile.mkdtemp(prefix='langrobot_')
    formation_yaml = os.path.join(lf, 'config', 'formation.yaml')
    import yaml
    with open(formation_yaml) as f:
        fparams = yaml.safe_load(f)['formation']
    fparams['spacing'] = spacing
    fparams.pop('num_followers', None)
    fparams = {k: float(v) for k, v in fparams.items()}

    actions = []
    names = ['leader'] + [f'follower_{i}' for i in range(1, n_f + 1)]

    # ---- Gazebo + clock/scan bridge --------------------------------------------------
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f' -r -v 1 {world}', 'on_exit_shutdown': 'true'}.items()))
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/leader/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']))

    # ---- per robot: description, spawn, controllers ---------------------------------
    leader_ready = None
    for idx, name in enumerate(names):
        is_leader = idx == 0
        ctrl_yaml = config_gen.make_controllers_yaml(
            os.path.join(ab, 'config', 'controllers.yaml'),
            os.path.join(asim, 'config', 'gz_control_sim_time.yaml'),
            name, os.path.join(tmp, f'{name}_controllers.yaml'))
        desc = xacro.process_file(xacro_file, mappings={
            'robot_name': name, 'has_lidar': 'true' if is_leader else 'false',
            'controllers_file': ctrl_yaml}).toxml()

        rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
                   namespace=name, output='screen',
                   parameters=[{'robot_description': desc, 'frame_prefix': f'{name}/',
                                'use_sim_time': True}])
        # spawn pose: in line behind the leader (heading lyaw), `spacing` apart
        sx = lx - idx * spacing * math.cos(lyaw)
        sy = ly - idx * spacing * math.sin(lyaw)
        spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                     arguments=['-topic', f'/{name}/robot_description', '-name', name,
                                '-allow_renaming', 'false', '-x', f'{sx:.3f}', '-y', f'{sy:.3f}',
                                '-z', '0.1', '-Y', f'{lyaw:.4f}'])
        jsb = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['joint_state_broadcaster', '--controller-manager',
                              f'/{name}/controller_manager',
                              '--controller-manager-timeout', '120', '--switch-timeout', '120'])
        ackc = Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=['ackermann_controller', '--controller-manager',
                               f'/{name}/controller_manager',
                               '--controller-manager-timeout', '120', '--switch-timeout', '120'])

        actions.append(rsp)
        # stagger spawns so seven gz_ros2_control instances do not start simultaneously
        actions.append(TimerAction(period=3.0 + idx * spawn_delay, actions=[spawn]))
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=spawn, on_exit=[TimerAction(period=ctrl_delay, actions=[jsb])])))
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=jsb, on_exit=[ackc])))

        if is_leader:
            leader_ready = ackc
        else:
            fparams_i = dict(fparams)
            pred = '' if idx == 1 else f'/{names[idx - 1]}/formation/state'
            fnode = Node(
                package='langrobot_formation', executable='follower_controller',
                namespace=name, output='screen',
                parameters=[fparams_i, {
                    'robot_name': name, 'slot': idx, 'predecessor_topic': pred,
                    'spawn_x': -idx * spacing, 'spawn_y': 0.0, 'spawn_yaw': 0.0,
                    'use_sim_time': True}])
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=ackc, on_exit=[fnode])))

    # ---- leader stack: twist stamper, ONE slam_toolbox, Nav2, state publisher ----------
    slam_yaml = config_gen.make_slam_yaml(os.path.join(ab, 'config', 'slam.yaml'), 'leader',
                                          os.path.join(tmp, 'leader_slam.yaml'))
    nav_yaml = config_gen.make_nav2_yaml(os.path.join(ab, 'config', 'nav2_amcl.yaml'), 'leader',
                                         os.path.join(ab, 'config', 'nav2_bt.xml'),
                                         os.path.join(tmp, 'leader_nav2.yaml'))

    twist_stamper = Node(package='ackermann_bringup', executable='twist_stamper.py',
                         namespace='leader', output='screen',
                         parameters=[{'use_sim_time': True, 'frame_id': 'leader/base_footprint'}])
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                output='screen', parameters=[slam_yaml])
    leader_state = Node(
        package='langrobot_formation', executable='leader_state_publisher', output='screen',
        parameters=[fparams, {'num_followers': n_f, 'use_sim_time': True,
                              'formation_frame': 'leader/odom', 'odom_topic': '/leader/odom'}])

    # Nav2 nodes (same set/remaps as nav2_bringup/navigation_launch.py, Humble), un-namespaced,
    # final velocity goes to /leader/cmd_vel -> twist_stamper -> ackermann_controller
    nav_nodes = []
    lifecycle = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                 'bt_navigator', 'waypoint_follower', 'velocity_smoother']
    common = dict(output='screen', parameters=[nav_yaml])
    nav_nodes += [
        Node(package='nav2_controller', executable='controller_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_smoother', executable='smoother_server', **common),
        Node(package='nav2_planner', executable='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', **common),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', **common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', '/leader/cmd_vel')],
             **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': lifecycle}]),
    ]
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=leader_ready,
        on_exit=[twist_stamper, slam, leader_state] + nav_nodes)))

    if lc('metrics').lower() == 'true':
        actions.append(TimerAction(period=3.0 + n_f * spawn_delay + 60.0, actions=[Node(
            package='langrobot_formation', executable='formation_metrics', output='screen',
            parameters=[{'num_followers': n_f, 'spacing': spacing, 'use_sim_time': True}])]))
    if lc('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', os.path.join(ab, 'config', 'display.rviz')],
                            parameters=[{'use_sim_time': True}]))
    actions.append(LogInfo(msg=f'LangRobot: {len(names)} robots, generated configs in {tmp}'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_followers', default_value='6'),
        DeclareLaunchArgument('spacing', default_value='0.8',
                              description='rear axle to rear axle distance along the path [m]'),
        DeclareLaunchArgument('world', default_value='',
                              description='world SDF; default = ackermann_simulation warehouse.sdf'),
        DeclareLaunchArgument('leader_x', default_value='0.0'),
        DeclareLaunchArgument('leader_y', default_value='0.0'),
        DeclareLaunchArgument('leader_yaw', default_value='0.0'),
        DeclareLaunchArgument('spawn_delay', default_value='4.0',
                              description='seconds between consecutive robot spawns'),
        DeclareLaunchArgument('ctrl_delay', default_value='10.0',
                              description='seconds between spawn and controller start'),
        DeclareLaunchArgument('metrics', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
