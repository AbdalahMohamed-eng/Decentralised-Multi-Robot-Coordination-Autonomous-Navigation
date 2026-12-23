import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart, OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    hardware = LaunchConfiguration('hardware')
    serial_device = LaunchConfiguration('serial_device')
    baud_rate = LaunchConfiguration('baud_rate')
    i2c_device = LaunchConfiguration('i2c_device')
    i2c_address = LaunchConfiguration('i2c_address')
    servo_channel = LaunchConfiguration('servo_channel')
    timeout_ms = LaunchConfiguration('timeout_ms')
    enc_counts_per_rev = LaunchConfiguration('enc_counts_per_rev')

    ackermann_bringup_directory = get_package_share_directory('ackermann_bringup')

    hardware_config_file = os.path.join(
        ackermann_bringup_directory, 'config', 'hardware.yaml'
    )
    with open(hardware_config_file, 'r') as f:
        hardware_config = yaml.safe_load(f)

    robot_controllers = os.path.join(
        ackermann_bringup_directory,'config','controllers.yaml'
    )

    pkg_path = get_package_share_directory('ackermann_description')
    xacro_file = os.path.join(pkg_path, 'urdf', 'robot.xacro')
    ackermann_description = Command(['xacro ', xacro_file, ' hardware:=', hardware, ' serial_device:=', serial_device, ' baud_rate:=', baud_rate, ' i2c_device:=', i2c_device, ' i2c_address:=', i2c_address, ' servo_channel:=', servo_channel, ' timeout_ms:=', timeout_ms, ' enc_counts_per_rev:=', enc_counts_per_rev])

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': ackermann_description, 'use_sim_time': False}],
        output='screen'
    )

    twist_stamper_node = Node(
        package='ackermann_bringup',
        executable='twist_stamper.py',
        parameters=[{'use_sim_time': False, 'frame_id': 'base_footprint'}],
        output='screen'
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': ackermann_description},
            robot_controllers],
        remappings=[
            ('/ackermann_controller/tf_odometry', '/tf'),
            ('/ackermann_controller/reference', '/cmd_vel_stamped'),
        ]
    )

    ekf_config_file = os.path.join(
        ackermann_bringup_directory, 'config', 'ekf.yaml'
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_file],
        remappings=[('/odometry/filtered', '/odom')] 
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )
    
    ackermann_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ackermann_controller',
                   '--param-file', robot_controllers],
        output='screen',
    )

    imu_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_broadcaster',
                   '--param-file', robot_controllers],
        output='screen',
    )
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware',
            default_value='true',
            description='true if using hardware'),
        DeclareLaunchArgument(
            'serial_device',
            default_value=hardware_config['serial_device'],
            description='Path to serial device'),
        DeclareLaunchArgument(
            'baud_rate',
            default_value=str(hardware_config['baud_rate']),
            description='Baud rate for serial communication'),
        DeclareLaunchArgument(
            'i2c_device',
            default_value=hardware_config['i2c_device'],
            description='Path to I2C device'),
        DeclareLaunchArgument(
            'i2c_address',
            default_value=str(hardware_config['i2c_address']),
            description='I2C address'),
        DeclareLaunchArgument(
            'servo_channel',
            default_value=str(hardware_config['servo_channel']),
            description='Servo channel on PCA9685'),
        DeclareLaunchArgument(
            'timeout_ms',
            default_value=str(hardware_config['timeout_ms']),
            description='Serial communication timeout in milliseconds'),
        DeclareLaunchArgument(
            'enc_counts_per_rev',
            default_value=str(hardware_config['enc_counts_per_rev']),
            description='Encoder counts per wheel revolution'),
        rsp_node,
        ekf_node,
        TimerAction(
            period=3.0,
            actions=[controller_manager]
        ),
        RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=controller_manager,
                on_start=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=controller_manager,
                on_start=[ackermann_controller_spawner, imu_broadcaster_spawner, twist_stamper_node],
            )
        ),
    ])