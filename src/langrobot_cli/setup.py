from setuptools import setup

setup(
    name='langrobot_cli',
    version='0.1.0',
    packages=['langrobot_cli'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/langrobot_cli']),
                ('share/langrobot_cli', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LangRobot',
    maintainer_email='dev@langrobot.local',
    description='The ./langrobot command.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['langrobot = langrobot_cli.main:main']},
)
