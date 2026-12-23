"""Nav2 for the formation leader in namespace /leader (SmacPlannerHybrid + MPPI, forward only).

Same node set as nav2_bringup/navigation_launch.py (no AMCL / map_server: SLAM Toolbox
provides /map and map -> leader/odom), but declared here because navigation_launch.py
(humble) remaps /tf -> tf. Under a namespace that would move TF to /leader/tf and split it
from the shared /tf tree that holds all seven robots and the map.

Goals: RViz '2D Goal Pose' on /leader/goal_pose, or the /leader/navigate_to_pose action
(langrobot_formation goal_sender).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

NS = 'leader'
LIFECYCLE_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                   'bt_navigator', 'waypoint_follower', 'velocity_smoother']


def generate_launch_description():
    pkg = get_package_share_directory('langrobot_bringup')
    bt = os.path.join(pkg, 'config', 'leader_nav2_bt.xml')
    params = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'), root_key=NS,
        param_rewrites={'default_nav_to_pose_bt_xml': bt, 'default_nav_through_poses_bt_xml': bt,
                        'use_sim_time': 'True'},
        convert_types=True), allow_substs=True)

    def nav_node(package, executable, remaps=()):
        return Node(package=package, executable=executable, name=executable, namespace=NS,
                    output='screen', respawn=False, parameters=[params], remappings=list(remaps),
                    arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'leader_nav2_params.yaml')),
        DeclareLaunchArgument('log_level', default_value='info'),
        # Twist chain: controller_server -> cmd_vel_nav -> velocity_smoother -> /leader/cmd_vel
        #              -> twist_stamper -> /leader/cmd_vel_stamped -> ackermann_controller
        nav_node('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav_node('nav2_smoother', 'smoother_server'),
        nav_node('nav2_planner', 'planner_server'),
        nav_node('nav2_behaviors', 'behavior_server'),
        nav_node('nav2_bt_navigator', 'bt_navigator'),
        nav_node('nav2_waypoint_follower', 'waypoint_follower'),
        nav_node('nav2_velocity_smoother', 'velocity_smoother',
                 [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace=NS, output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': LIFECYCLE_NODES,
                          'bond_timeout': 8.0}]),
    ])
