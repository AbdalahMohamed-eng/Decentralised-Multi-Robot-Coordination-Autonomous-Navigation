from setuptools import setup

name = 'langrobot_mapping'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml']),
                ('share/' + name + '/launch', ['launch/mapping_sim.launch.py'])],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'map_merge = langrobot_mapping.map_merge:main',
        'localisation_bridge = langrobot_mapping.localisation_bridge:main',
        'mapping_coordinator = langrobot_mapping.mapping_coordinator:main',
        'team_obstacles = langrobot_mapping.team_obstacles:main',
    ]},
)
