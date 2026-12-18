from setuptools import find_packages, setup

package_name = 'langrobot_formation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(include=[package_name, package_name + '.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LangRobot',
    maintainer_email='dev@langrobot.local',
    description='Leader-follower formation control for Ackermann robots (path-history tracking).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'leader_state_publisher = langrobot_formation.leader_state_publisher:main',
            'follower_controller = langrobot_formation.follower_controller:main',
            'teammate_scan_filter = langrobot_formation.teammate_scan_filter:main',
            'formation_visualizer = langrobot_formation.formation_visualizer:main',
            'metrics_logger = langrobot_formation.metrics_logger:main',
            'goal_sender = langrobot_formation.goal_sender:main',
            'sim_positioning = langrobot_formation.sim_positioning:main',
            'assemble = langrobot_formation.cli.assemble:main',
            'assembly_plan_spread = langrobot_formation.experiment.assembly_plan_spread:main',
            'swarm_mission = langrobot_formation.swarm_mission:main',
            'fleet_monitor = langrobot_formation.fleet_monitor:main',
            'fleet_cli = langrobot_formation.fleet_cli:main',
            'formation_manager = langrobot_formation.formation_manager:main',
            'formation_cli = langrobot_formation.formation_cli:main',
            'mission_cli = langrobot_formation.mission_cli:main',
            'exploration_cli = langrobot_formation.mission_cli:exploration_main',
            'ultrasonic_safety = langrobot_formation.ultrasonic_safety:main',
            'ultrasonic_sim_adapter = langrobot_formation.ultrasonic_sim_adapter:main',
        ],
    },
)
