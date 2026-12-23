"""LangRobot swarm mission in Gazebo: random deployment -> assembly -> exploration -> saved map.

  ros2 launch langrobot_bringup swarm_sim.launch.py                       # rooms world, explore, seed 1
  ros2 launch langrobot_bringup swarm_sim.launch.py environment:=warehouse explore:=false seed:=3
        # warehouse: random spawn -> assembly -> then drive the column with RViz '2D Goal Pose'
  ros2 launch langrobot_bringup swarm_sim.launch.py seed:=7 gui:=false rviz:=false

Thin wrapper around formation_sim.launch.py in swarm mode (swarm_config set).
environment:=rooms     langrobot_rooms world + config/swarm.yaml (default)
environment:=warehouse ackermann_simulation warehouse world + config/swarm_warehouse.yaml
environment:=factory  langrobot_bringup reference factory (worlds/factory.sdf) + config/swarm_factory.yaml
environment:=factory_dense  factory + seeded obstacles in the open area (worlds/factory_dense.sdf)
world:= / swarm_config:= override the environment's defaults.
Reports: ~/.ros/langrobot_missions/<time>/ ; map: exploration.map_save_path in swarm.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


ENVIRONMENTS = {   # environment:=<name> -> (world file, swarm config)
    'rooms': (('langrobot_bringup', 'worlds/langrobot_rooms.sdf'), 'swarm.yaml'),
    'warehouse': (('ackermann_simulation', 'worlds/warehouse.sdf'), 'swarm_warehouse.yaml'),
    'factory': (('langrobot_bringup', 'worlds/factory.sdf'), 'swarm_factory.yaml'),
    'factory_dense': (('langrobot_bringup', 'worlds/factory_dense.sdf'), 'swarm_factory_dense.yaml'),
}


def _include(context):
    pkg = get_package_share_directory('langrobot_bringup')
    env = LaunchConfiguration('environment').perform(context)
    if env not in ENVIRONMENTS:
        raise RuntimeError(f'environment must be one of {sorted(ENVIRONMENTS)}')
    (wpkg, wrel), cfg = ENVIRONMENTS[env]
    args = {a: LaunchConfiguration(a).perform(context) for a in PASS}
    args['world'] = args['world'] or os.path.join(get_package_share_directory(wpkg), wrel)
    args['swarm_config'] = args['swarm_config'] or os.path.join(pkg, 'config', cfg)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'formation_sim.launch.py')),
        launch_arguments=args.items())]


PASS = ['world', 'swarm_config', 'seed', 'gui', 'rviz', 'explore', 'metrics', 'rviz_config',
        'assembly_mode', 'ultrasonic', 'ultrasonic_safety', 'robots_config', 'fleet_monitor', 'formations', 'operator_flow',
        'gui_config', 'rviz_software_gl', 'noise_seed']


def generate_launch_description():
    pkg = get_package_share_directory('langrobot_bringup')
    defaults = {'world': '', 'swarm_config': '', 'seed': '1', 'gui': 'true', 'rviz': 'true',
                'explore': 'true', 'metrics': 'true', 'rviz_config': os.path.join(pkg, 'rviz', 'swarm.rviz'),
                'assembly_mode': 'simultaneous', 'ultrasonic': 'true', 'ultrasonic_safety': 'true', 'fleet_monitor': 'true',
                'formations': 'true', 'operator_flow': 'true',
                'robots_config': os.path.join(pkg, 'config', 'robots.yaml'), 'gui_config': '', 'rviz_software_gl': 'false',
                'noise_seed': '-1'}
    return LaunchDescription(
        [DeclareLaunchArgument('environment', default_value='rooms', description='rooms | warehouse | factory | factory_dense')] +
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in PASS] +
        [OpaqueFunction(function=_include)])
