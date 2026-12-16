"""Single robot. mapping:=false (default) is exactly ackermann_simulation/sim.launch.py.

  ros2 launch langrobot_stage1 stage1.launch.py                  # unchanged single-robot simulation
  ros2 launch langrobot_stage1 stage1.launch.py mapping:=true    # map an unknown factory, one robot

Mapping mode: one robot with a LiDAR, SLAM Toolbox (online async, empty map), Nav2, the ultrasonic
safety supervisor and the frontier explorer. The world file and the start pose go to Gazebo only.
/eval/ground_truth is bridged for the recorder and scorer; no mapping node subscribes to it.
"""
import os
import sys
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NS = 'leader'       # registry identity of the robot that carries the LiDAR
US_SENSORS = ['front', 'front_left', 'front_right', 'rear', 'rear_left', 'rear_right', 'rear_outer_left',
              'rear_outer_right']


def include(package, name, args):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def controller_yaml(base, out_dir):
    """Same per-robot ros2_control parameters as formation_sim.launch.py uses for a namespaced robot."""
    ack = dict(base['ackermann_controller']['ros__parameters'])
    ack.update({'use_sim_time': True, 'enable_odom_tf': True, 'odom_frame_id': f'{NS}/odom',
                'base_frame_id': f'{NS}/base_footprint', 'reference_timeout': 0.5})
    cm = dict(base['controller_manager']['ros__parameters'], use_sim_time=True)
    path = os.path.join(out_dir, 'controllers.yaml')
    with open(path, 'w') as fh:
        yaml.safe_dump({f'/{NS}/controller_manager': {'ros__parameters': cm},
                        f'/{NS}/ackermann_controller': {'ros__parameters': ack},
                        f'/{NS}/joint_state_broadcaster': {'ros__parameters': {'use_sim_time': True}}},
                       fh, sort_keys=False)
    return path


def mapping_actions(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    from langrobot_formation.robot_registry import load_registry
    sys.path.insert(0, os.path.join(get_package_prefix('langrobot_stage1'), 'lib', 'langrobot_stage1'))
    from logic import nav2_params

    bringup = get_package_share_directory('langrobot_bringup')
    ack = get_package_share_directory('ackermann_bringup')
    reg = load_registry(os.path.join(bringup, 'config', 'robots.yaml'))
    out_dir = tempfile.mkdtemp(prefix='langrobot_stage1_')
    world = lc('world') or os.path.join(bringup, 'worlds', 'factory.sdf')
    with open(os.path.join(ack, 'config', 'controllers.yaml')) as fh:
        ctrl_file = controller_yaml(yaml.safe_load(fh), out_dir)
    with open(os.path.join(bringup, 'config', 'leader_nav2_params.yaml')) as fh:
        nav_cfg = nav2_params(yaml.safe_load(fh))
    nav_file = os.path.join(out_dir, 'nav2_mapping.yaml')
    with open(nav_file, 'w') as fh:
        yaml.safe_dump(nav_cfg, fh, sort_keys=False)

    topics = [('/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', '/clock'),
              (f'/{NS}/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', f'/{NS}/scan'),
              ('/eval/ground_truth', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V',
               f'/model/{NS}/ground_truth/pose')]
    topics += [(f'/{NS}/ultrasonic/{a}/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan',
                f'/{NS}/ultrasonic/{a}/scan') for a in ('front_array', 'rear_array')]
    bridge_file = os.path.join(out_dir, 'bridge.yaml')
    with open(bridge_file, 'w') as fh:
        yaml.safe_dump([{'ros_topic_name': r, 'gz_topic_name': g, 'ros_type_name': rt, 'gz_type_name': gt,
                         'direction': 'GZ_TO_ROS'} for r, rt, gt, g in topics], fh, sort_keys=False)

    urdf = xacro.process_file(
        os.path.join(get_package_share_directory('ackermann_description'), 'urdf', 'robot.xacro'),
        mappings={'hardware': 'false', 'namespace': NS, 'frame_prefix': f'{NS}/', 'enable_lidar': 'true',
                  'enable_camera': 'false', 'lidar_topic': f'/{NS}/scan', 'controllers_file': ctrl_file,
                  'ground_truth_pose': 'true', 'enable_ultrasonic': 'true'}).toxml()
    sim_time = {'use_sim_time': True}

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', NS, '-topic', f'/{NS}/robot_description', '-x', lc('x'), '-y', lc('y'),
                            '-z', '0.05', '-Y', lc('yaw')])
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['joint_state_broadcaster', 'ackermann_controller', '-c', f'/{NS}/controller_manager',
                              '--controller-manager-timeout', '180'])
    stack = [
        Node(package='ackermann_bringup', executable='twist_stamper.py', name='twist_stamper', namespace=NS,
             output='log', remappings=[('cmd_vel_stamped', f'/{NS}/cmd_vel_nominal')],
             parameters=[dict(sim_time, frame_id=f'{NS}/base_footprint')]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             parameters=[os.path.join(ack, 'config', 'slam.yaml'),
                         dict(sim_time, odom_frame=f'{NS}/odom', map_frame='map',
                              base_frame=f'{NS}/base_footprint', scan_topic=f'/{NS}/scan')]),
        TimerAction(period=5.0, actions=[include('langrobot_bringup', 'leader_nav.launch.py',
                                                 {'params_file': nav_file})]),
        Node(package='langrobot_stage1', executable='explorer.py', name='mapping_explorer', output='screen',
             parameters=[dict(sim_time, robot_name=NS, out_dir=lc('out_dir'),
                              time_limit=float(lc('time_limit')))]),
    ]
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                       'gz_sim.launch.py')),
            launch_arguments={'gz_args': f' -r -s -v 1 {world}', 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='stage1_bridge',
             parameters=[dict(sim_time, config_file=bridge_file)], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=NS, output='log',
             parameters=[dict(sim_time, robot_description=urdf, frame_prefix=f'{NS}/')]),
        Node(package='langrobot_formation', executable='ultrasonic_sim_adapter', output='log',
             parameters=[dict(sim_time, robots=[NS], sensors=US_SENSORS,
                              config_file=os.path.join(bringup, 'config', 'ultrasonic.yaml'))]),
        Node(package='langrobot_formation', executable='ultrasonic_safety', name='ultrasonic_safety',
             namespace=NS, output='screen',
             parameters=[dict(sim_time, robot_id=reg.id_of(NS), robot_name=NS, require_safety_authority=False,
                              required_scan_topic=f'/{NS}/scan',
                              config_file=os.path.join(bringup, 'config', 'ultrasonic.yaml'))]),
        TimerAction(period=5.0, actions=[spawn]),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner])),
        RegisterEventHandler(OnProcessExit(target_action=spawner,
                                           on_exit=[TimerAction(period=2.0, actions=stack)])),
    ]


def setup(context):
    if LaunchConfiguration('mapping').perform(context).lower() != 'true':
        world = LaunchConfiguration('world').perform(context)
        return [include('ackermann_simulation', 'sim.launch.py', {'world': world} if world else {})]
    return mapping_actions(context)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mapping', default_value='false', description='single-robot mapping mode'),
        DeclareLaunchArgument('world', default_value='',
                              description="empty: the included launch's world, or factory.sdf in mapping mode"),
        # start pose: factory site 'open' (factory_sites.json). Given to Gazebo only.
        DeclareLaunchArgument('x', default_value='6.0'),
        DeclareLaunchArgument('y', default_value='8.0'),
        DeclareLaunchArgument('yaw', default_value='1.5707963'),
        DeclareLaunchArgument('time_limit', default_value='1200.0', description='[sim s] of exploration'),
        DeclareLaunchArgument('out_dir', default_value='~/.ros/langrobot_stage1'),
        OpaqueFunction(function=setup),
    ])
