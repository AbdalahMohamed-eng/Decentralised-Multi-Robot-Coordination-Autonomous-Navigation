"""The assemble CLI as a launch file; same arguments, defaults and checks (langrobot_formation/assembly_params.py).

  ros2 launch langrobot_bringup assemble.launch.py formation:=diamond spacing:=0.8 robots:=7 layout:=2 gui:=true"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from langrobot_formation import assembly_params as ap

ARGS = {'formation': ('', 'one of: ' + ', '.join(ap.FORMATIONS)),
        'robots': (str(ap.DEFAULT_ROBOTS), f'{ap.MIN_ROBOTS}..{ap.MAX_ROBOTS}'),
        'spacing': (str(ap.DEFAULT_SPACING_M), f'metres, {ap.MIN_SPACING_M:.2f}..{ap.MAX_SPACING_M:.1f}'),
        'layout': (str(ap.DEFAULT_LAYOUT), 'start layout 1..5'),
        'noise_seed': ('', 'positioning-noise seed (empty = random, logged)'),
        'gui': ('true', 'true | false'), 'mode': ('run', 'run | offline-only | dry-run')}


def _run(context):
    v = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    if v['mode'] not in ('run', 'offline-only', 'dry-run') or v['gui'] not in ('true', 'false'):
        raise RuntimeError('mode must be run, offline-only or dry-run; gui must be true or false')
    cmd = ['ros2', 'run', 'langrobot_formation', 'assemble']
    for k in ('formation', 'robots', 'spacing', 'layout'):
        cmd += [f'--{k}', v[k]]
    cmd += ['--seed', v['noise_seed']] if v['noise_seed'] else []
    cmd += ['--gui' if v['gui'] == 'true' else '--headless']
    cmd += [] if v['mode'] == 'run' else ['--' + v['mode']]
    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in ARGS.items()]
                             + [OpaqueFunction(function=_run)])
