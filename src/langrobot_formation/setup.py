from setuptools import setup

package_name = 'langrobot_formation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/formation.yaml']),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='Abdalah',
    maintainer_email='todo@example.com',
    description='Leader-follower column formation control for Ackermann robots.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'leader_state_publisher = langrobot_formation.leader_state_publisher:main',
            'follower_controller = langrobot_formation.follower_controller:main',
            'formation_metrics = langrobot_formation.formation_metrics:main',
            'goal_sender = langrobot_formation.goal_sender:main',
        ],
    },
)
