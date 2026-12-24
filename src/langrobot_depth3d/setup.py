from setuptools import setup

setup(
    name='langrobot_depth3d',
    version='0.1.0',
    packages=['langrobot_depth3d'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/langrobot_depth3d']),
                ('share/langrobot_depth3d', ['package.xml']), ('share/langrobot_depth3d/config', ['config/depth3d.yaml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LangRobot',
    maintainer_email='dev@langrobot.local',
    description='Colour pictures of a run -> 3D model of the hall.',
    license='Apache-2.0',
    tests_require=['pytest'],
)
