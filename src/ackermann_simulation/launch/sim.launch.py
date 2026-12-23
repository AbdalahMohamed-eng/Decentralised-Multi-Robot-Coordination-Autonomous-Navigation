import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    ackermann_bringup_directory = get_package_share_directory('ackermann_bringup')

    ackermann_simulation_directory = get_package_share_directory('ackermann_simulation')

    robot_controllers = os.path.join(
        ackermann_bringup_directory,'config','controllers.yaml'
    )

    pkg_path = get_package_share_directory('ackermann_description')
    xacro_file = os.path.join(pkg_path, 'urdf', 'robot.xacro')
    ackermann_description = Command(['xacro ', xacro_file, ' hardware:=false'])

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ackermann_description, 
            'use_sim_time': True
        }],
        output='screen'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(
            ackermann_simulation_directory,
            'worlds',
            'warehouse.sdf'
        ),
        description='Full path to the world file to load'
    )

    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [os.path.join(
                    get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py')]
                ),
                launch_arguments={'gz_args': [' -r -v 1 ', LaunchConfiguration('world')], 'on_exit_shutdown': 'true'}.items()
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name',
                   'my_robot', '-allow_renaming', 'true',
                   '-z', '0.1'],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120', '--switch-timeout', '120'],
        output='screen',
    )
    
    ackermann_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ackermann_controller', '--controller-manager-timeout', '120', '--switch-timeout', '120'],
        output='screen',
    )

    gz_bridge_param = os.path.join(ackermann_simulation_directory,'config','gz_bridge.yaml')

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={gz_bridge_param}',
        ],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(ackermann_bringup_directory, 'config', 'display.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    
    twist_stamper_node = Node(
        package='ackermann_bringup',
        executable='twist_stamper.py',
        parameters=[{'use_sim_time': True, 'frame_id': 'base_footprint'}],
        output='screen'
    )
    
    return LaunchDescription([
        world_arg,
        rsp_node,
        ros_gz_bridge,
        gazebo,
        # VERY IMPORTANT DELAY; GAZEBO PHYSICS TAKES TIME TO LOAD
        # REMOVING COULD RISK ERROR WITH LIDAR SENSOR
        TimerAction(
            period=3.0,
            actions=[gz_spawn_entity]
        ),
        rviz_node,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=gz_spawn_entity,
                on_exit=[
                    TimerAction(
                        period=12.0,
                        actions=[joint_state_broadcaster_spawner]
                    )
                ],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[ackermann_controller_spawner, twist_stamper_node],
            )
        ),
    ])