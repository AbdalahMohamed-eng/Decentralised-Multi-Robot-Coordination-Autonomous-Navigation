"""LangRobot from the terminal.

  ./langrobot                        asks for everything, one question after another
  ./langrobot explore  --robots 7 --distance 0.8 --formation wedge --world warehouse --direction auto --watch
  ./langrobot preview  ...           the same mission without Gazebo, in about a minute (planned, not a Gazebo result)
  ./langrobot direction-test ...     is the leader's choice, vertical or horizontal, the best one?
  ./langrobot to-3d RUN              the pictures of a run (explore --sensor rgbd --pictures) become a 3D model of the hall
  ./langrobot replay RUN             plays a finished run in RViz, without Gazebo
  ./langrobot assemble --formation diamond --distance 1.0      scattered robots drive into the formation
  ./langrobot follow                 a leader with LiDAR and six followers without
  ./langrobot formation wedge        a new formation for the running 'follow' simulation
  ./langrobot list | build | test | doctor

Add --dry-run to see the command without starting it, --help after a command for its options.
Exit codes: 0 done, 1 failed, 2 wrong input (nothing was started)."""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import time

import yaml
from langrobot_formation import assembly_params as ap

from langrobot_cli import ask, commands, placement
from langrobot_cli.config import DIRECTIONS, SENSORS, WORLDS, ConfigError, RunConfig

OK, FAILED, USAGE = 0, 1, 2


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        self.exit(USAGE, f'error: {message}\n(./langrobot {self.prog.split()[-1]} --help shows every option)\n')


def _team(p, world=True):
    p.add_argument('--robots', type=int, default=ap.DEFAULT_ROBOTS, metavar='N', help=f'1 to {ap.MAX_ROBOTS} (default %(default)s); 1 only for exploring')
    p.add_argument('--distance', type=float, default=ap.DEFAULT_SPACING_M, metavar='METRES',
                   help=f'between neighbouring robots, {ap.MIN_SPACING_M:g} to {ap.MAX_SPACING_M:g} (default %(default)s)')
    p.add_argument('--formation', default='column', metavar='NAME', help=', '.join(ap.FORMATIONS) + ' (default %(default)s)')
    if world:
        p.add_argument('--world', default='warehouse', metavar='NAME', help=', '.join(WORLDS) + ' (default %(default)s)')
        p.add_argument('--sensor', default='lidar', metavar='NAME', help=', '.join(SENSORS) + ' (default %(default)s)')
        p.add_argument('--time', type=int, default=0, metavar='SECONDS', help='time limit in simulated seconds (default: the usual one)')


def build_parser():
    p = _Parser(prog='langrobot', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='task', metavar='COMMAND')
    e = sub.add_parser('explore', help='the team maps a hall together')
    _team(e)
    e.add_argument('--direction', default='vertical', metavar='NAME', help=', '.join(DIRECTIONS) + ' (default %(default)s)')
    e.add_argument('--watch', action='store_true', help='open Gazebo and RViz')
    e.add_argument('--name', default='', help='name of the run folder (default: from the settings and the time)')
    e.add_argument('--with-tests', action='store_true', help='run the offline tests first')
    e.add_argument('--pictures', action='store_true', help='save colour pictures for a 2D-to-3D model (needs --sensor rgbd or d455)')
    e.add_argument('--camera-errors', action='store_true', help='the simulated camera makes the errors of a real one (needs --pictures)')
    e.add_argument('--video', action='store_true', help='record a video (needs the desktop, takes longer)')
    v = sub.add_parser('preview', help='the same mission without Gazebo')
    _team(v)
    v.add_argument('--direction', default='vertical', metavar='NAME', help=', '.join(DIRECTIONS))
    d = sub.add_parser('direction-test', help="compare the leader's choice with the best one")
    _team(d)
    a = sub.add_parser('assemble', help='scattered robots drive into a formation')
    _team(a, world=False)
    a.add_argument('--start', type=int, default=ap.DEFAULT_LAYOUT, metavar='1-5', help='which scattered start (default %(default)s)')
    a.add_argument('--seed', type=int, default=None, help='seed of the positioning noise (default: random)')
    a.add_argument('--watch', action='store_true', help='open Gazebo and RViz')
    a.add_argument('--plan-only', action='store_true', help='plan it without Gazebo')
    f = sub.add_parser('follow', help='leader with LiDAR, followers without')
    f.add_argument('--world', default='warehouse', choices=['rooms', 'warehouse', 'factory', 'factory_dense'])
    f.add_argument('--seed', type=int, default=1)
    f.add_argument('--no-windows', action='store_true')
    g = sub.add_parser('formation', help="new formation for the running 'follow' simulation")
    g.add_argument('formation', metavar='NAME', help=', '.join(ap.FORMATIONS))
    g.add_argument('--distance', type=float, default=ap.DEFAULT_SPACING_M, metavar='METRES')
    t = sub.add_parser('to-3d', help='the pictures of a run become a 3D model of the hall')
    t.add_argument('run', metavar='RUN', help='run folder, or the name of a run in the folder runs')
    t.add_argument('--source', choices=('model', 'sensor'), default='sensor',
                   help='sensor: the depth the camera measured; model: distances from the colour pictures alone, by the neural network (default %(default)s)')
    t.add_argument('--every', type=int, default=1, metavar='N', help='only every Nth picture: faster, less complete')
    r = sub.add_parser('replay', help='play a finished run in RViz, without Gazebo')
    r.add_argument('run', metavar='RUN', help='run folder, or the name of a run in the folder runs')
    r.add_argument('--speed', type=float, default=1.0, help='1: as fast as the mission itself, 4: four times (default %(default)g)')
    sub.add_parser('list', help='formations, worlds, directions')
    sub.add_parser('build', help='build every package')
    sub.add_parser('test', help='every offline test')
    sub.add_parser('doctor', help='is everything installed?')
    for s in (e, v, d, a, f, g, t, r):
        s.add_argument('--dry-run', action='store_true', help='show the command, start nothing')
    return p


def show(cfg, place=None):
    print('one robot' if cfg.robots == 1 else f'{cfg.robots} robots, {cfg.formation}, {cfg.distance:g} m apart')
    if place:
        w = WORLDS[cfg.world]
        print(f'world {cfg.world} ({w.size}), direction {cfg.direction}, sensor {cfg.sensor}, time limit {cfg.limit_s} simulated s')
        x, y, yaw = place['layout'].split('@')[1].split(',')
        print(f'the leader (1) starts at x {x} m, y {y} m, heading {yaw} deg; every robot has at least {place["room_m"]} m of room')
        print()
        for line in placement.picture(place['poses']):
            print('    ' + line)
        print('    driving direction: to the right\n')
    for text in cfg.warnings():
        print(f'note: {text}')


def start(cmd, root, dry):
    if cmd.note:
        print(cmd.note)
    print('$ ' + cmd.text(), flush=True)
    if dry:
        return OK
    try:
        return subprocess.run(cmd.argv, env={**os.environ, **cmd.env}, cwd=root, check=False).returncode
    except FileNotFoundError:
        print(f'error: {cmd.argv[0]} is not installed or not on the PATH (./langrobot doctor)', file=sys.stderr)
        return FAILED
    except KeyboardInterrupt:
        print('stopped', file=sys.stderr)
        return FAILED


def run_name(cfg):
    return f'{cfg.world}_n{cfg.robots}_{cfg.formation}_{cfg.direction}_{time.strftime("%H%M%S")}'


def out_dir(root, kind):
    d = os.path.join(os.environ.get('LANGROBOT_RUNS') or os.path.join(root, 'runs'), time.strftime('%Y%m%d'), kind)
    os.makedirs(d, exist_ok=True)
    return d


def explore(root, cfg, a):
    place = placement.find(cfg)
    show(cfg, place)
    name = getattr(a, 'name', '') or run_name(cfg)
    if os.path.basename(name) != name or name.startswith('.'):
        raise ConfigError(f'--name {name!r}: letters, digits, _ and - only')
    print(f'about {cfg.limit_s / cfg.real_time_factor / 60:.0f} minutes at most, plus 3 to 5 minutes for starting and scoring')
    return start(commands.explore(root, cfg, place['layout'], name, getattr(a, 'with_tests', False), getattr(a, 'video', False)),
                 root, a.dry_run)


def listing():
    print('formations (robots that can build it)')
    text = ask.formations(ap.MAX_ROBOTS)
    for f in ap.FORMATIONS:
        r = ap.SUPPORTED_ROBOTS[f][0]
        print(f'  {f:<14} {r[0]}-{r[-1]}   {text[f]}')
    print('worlds')
    for k, w in WORLDS.items():
        print(f'  {k:<14} {w.size:<11} {w.text}')
    print('directions of the division')
    for k, t in DIRECTIONS.items():
        print(f'  {k:<14} {t}')
    return OK


def doctor(root):
    """What is missing on this computer, one line each."""
    ok = True

    def line(good, what, fix=''):
        nonlocal ok
        ok = ok and good
        print(('ok       ' if good else 'MISSING  ') + what + ('' if good else f'   -> {fix}'))
    line(os.path.isfile('/opt/ros/humble/setup.bash'), 'ROS 2 Humble', './install.sh')
    line(shutil.which('ign') is not None, 'Gazebo Fortress (ign)', './install.sh')
    line(shutil.which('colcon') is not None, 'colcon', './install.sh')
    prefixes = os.environ.get('AMENT_PREFIX_PATH', '').split(':')
    need = ['slam_toolbox', 'nav2_smac_planner', 'nav2_regulated_pure_pursuit_controller', 'gz_ros2_control', 'ros_gz_bridge', 'ros_gz_sim',
            'ackermann_steering_controller', 'robot_state_publisher', 'rviz2', 'rmw_fastrtps_cpp']
    for pkg in need:
        line(any(os.path.isdir(os.path.join(p, 'share', pkg)) for p in prefixes if p), f'ROS package {pkg}', './install.sh')
    built = os.path.join(root, 'install', 'langrobot_mapscale', 'share', 'langrobot_mapscale', 'package.xml')
    line(os.path.isfile(built), 'this project is built', './langrobot build')
    cores = os.cpu_count() or 1
    print(f'{"ok" if cores >= 8 else "note":<9}{cores} processor cores; 7 robots were run on 8' + ('' if cores >= 8 else ': use fewer robots'))
    return OK if ok else FAILED


def to_3d(root, a):
    if a.every < 1:
        raise ConfigError('--every: 1 or more')
    run = finished_run(root, a.run)
    with open(os.path.join(root, 'src', 'langrobot_depth3d', 'config', 'depth3d.yaml')) as fh:
        python = os.path.expanduser(yaml.safe_load(fh)['network']['python'])
    if a.source == 'model' and not a.dry_run and not os.path.exists(python):
        raise ConfigError(f'{python} is missing: docs/features/2d-to-3d.md says how to set up the neural network; --source sensor works without it')
    return start(commands.to_3d(root, run, a.source, a.every, python), root, a.dry_run)


def replay(root, a):
    if not a.speed > 0:
        raise ConfigError('--speed: more than 0')
    return start(commands.replay(root, finished_run(root, a.run), a.speed), root, a.dry_run)


def finished_run(root, name) -> str:
    """The folder of a run that is given by its folder or by its name in the folder runs."""
    runs = os.environ.get('LANGROBOT_RUNS') or os.path.join(root, 'runs')
    here = os.path.abspath(os.path.expanduser(name))
    found = [here] if os.path.isdir(here) else sorted(glob.glob(os.path.join(runs, '*', '*', glob.escape(name))))
    if not found:
        raise ConfigError(f'no run folder {name!r}, neither here nor in {runs}')
    return found[-1]


def dispatch(a, root):
    if a.task == 'list':
        return listing()
    if a.task == 'doctor':
        return doctor(root)
    if a.task == 'build':
        return start(commands.build(), root, False)
    if a.task == 'test':
        rc = [start(c, root, False) for c in commands.tests(root)]
        print('all offline tests passed' if not any(rc) else 'SOME TESTS FAILED, see above')
        return OK if not any(rc) else FAILED
    if a.task == 'to-3d':
        return to_3d(root, a)
    if a.task == 'replay':
        return replay(root, a)
    if a.task == 'follow':
        return start(commands.follow(root, a.world, a.seed, not a.no_windows), root, a.dry_run)
    if a.task == 'formation':
        return start(commands.change_formation(RunConfig(formation=a.formation, distance=a.distance)), root, a.dry_run)
    if a.task == 'assemble':
        if a.robots == 1:
            raise ConfigError('one robot has no formation: choose 2 to 7 robots')
        cfg = RunConfig(a.robots, a.distance, a.formation, watch=a.watch)
        if a.start not in ap.LAYOUTS:
            raise ConfigError(f'--start {a.start} is not one of {", ".join(map(str, ap.LAYOUTS))}')
        show(cfg)
        return start(commands.assemble(cfg, a.start, a.seed, out_dir(root, 'assembly'), a.plan_only), root, a.dry_run)
    cfg = RunConfig(a.robots, a.distance, a.formation, a.world, getattr(a, 'direction', 'vertical'), a.sensor, a.time, getattr(a, 'watch', False),
                    getattr(a, 'pictures', False), getattr(a, 'camera_errors', False))
    if a.task == 'explore':
        return explore(root, cfg, a)
    place = placement.find(cfg)
    show(cfg, place)
    if a.task == 'preview':
        return start(commands.preview(root, cfg, place['layout'], os.path.join(out_dir(root, 'preview'), run_name(cfg) + '.png')), root, a.dry_run)
    return start(commands.direction_test(root, cfg, place['layout'], os.path.join(out_dir(root, 'direction_test'), run_name(cfg))), root, a.dry_run)


def guided(root, parser):
    if not sys.stdin.isatty():
        parser.print_help()
        return USAGE
    try:
        task, cfg = ask.run()
    except (EOFError, KeyboardInterrupt):
        print('\nnothing was started')
        return USAGE
    a = argparse.Namespace(dry_run=False)
    if task == 'follow':
        return start(commands.follow(root, 'warehouse', 1, cfg.watch), root, False)
    if task == 'assemble':
        show(cfg)
        return start(commands.assemble(cfg, ap.DEFAULT_LAYOUT, None, out_dir(root, 'assembly'), False), root, False)
    return explore(root, cfg, a)


def main(argv=None):
    root = os.environ.get('LANGROBOT_ROOT') or os.path.dirname(placement.SRC)
    parser = build_parser()
    a = parser.parse_args(argv)
    try:
        return dispatch(a, root) if a.task else guided(root, parser)
    except ConfigError as ex:
        print(f'error: {ex}', file=sys.stderr)
        return USAGE


if __name__ == '__main__':
    sys.exit(main())
