"""The commands behind ./langrobot: which script runs with which arguments (pure: nothing is started here)."""
import os
from dataclasses import dataclass, field

from langrobot_cli.config import WORLDS, RunConfig


@dataclass(frozen=True)
class Command:
    argv: list
    env: dict = field(default_factory=dict)     # added to the environment
    note: str = ''

    def text(self) -> str:
        """The command as it can be typed."""
        quote = lambda v: f"'{v}'" if any(c in v for c in ' @:;&') else v      # noqa: E731
        return ' '.join([f'{k}={quote(v)}' for k, v in self.env.items()] + [quote(a) for a in self.argv])


def eval_script(root: str, name: str) -> str:
    return os.path.join(root, 'src', 'langrobot_mapscale', 'eval', name)


def explore(root: str, cfg: RunConfig, layout: str, name: str, tests: bool = False, video: bool = False) -> Command:
    env = {'N': str(cfg.robots), 'WORLD': WORLDS[cfg.world].name, 'LAYOUT': layout, 'SENSOR': cfg.profile,
           'RTF': f'{cfg.real_time_factor:g}', 'ARGS': f'div_direction:={cfg.direction}' + (' pictures:=true' if cfg.pictures else '')
           + (' camera_noise:=true' if cfg.camera_errors else ''),
           'TESTS': str(int(tests)),
           'VIDEO': str(int(video))}
    if cfg.watch:
        env.update(WATCH='1', RECORD='0')
    return Command(['bash', eval_script(root, 'division_go.sh'), name, str(cfg.limit_s)], env,
                   'maps the hall in Gazebo with ' + ('Gazebo and RViz open' if cfg.watch else 'no windows'))


def preview(root: str, cfg: RunConfig, layout: str, out: str) -> Command:
    x, y, yaw = layout.split('@')[1].split(',')
    return Command(['python3', eval_script(root, 'fastsim.py'), '--world', WORLDS[cfg.world].name, '--layout', layout, '-n', str(cfg.robots),
                    '--sensor', cfg.profile, '--limit', str(cfg.limit_s), '--param', f'div_direction={cfg.direction}', '--png', out],
                   note=f'plays the mission without Gazebo, start at x {x} m, y {y} m, heading {yaw} deg')


def direction_test(root: str, cfg: RunConfig, layout: str, out: str) -> Command:
    return Command(['python3', eval_script(root, 'direction_check.py'), '--world', WORLDS[cfg.world].name, '--layout', layout,
                    '-n', str(cfg.robots), '--limit', str(cfg.limit_s), '--out', out],
                   note='plays the mission 3 times vertical, 3 times horizontal and once with the leader deciding, and compares the averages')


def assemble(cfg: RunConfig, start_layout: int, seed: 'int | None', out: str, offline: bool) -> Command:
    argv = ['ros2', 'run', 'langrobot_formation', 'assemble', '--formation', cfg.formation, '--robots', str(cfg.robots),
            '--spacing', f'{cfg.distance:g}', '--layout', str(start_layout), '--out', out]
    argv += ['--seed', str(seed)] if seed is not None else []
    argv += ['--offline-only'] if offline else ['--gui' if cfg.watch else '--headless']
    return Command(argv, note='scattered robots drive into the formation (warehouse)')


def follow(root: str, environment: str, seed: int, watch: bool) -> Command:
    return Command(['bash', os.path.join(root, 'src', 'langrobot_bringup', 'scripts', 'demo.sh'), environment, str(seed)],
                   {} if watch else {'HEADLESS': '1'}, 'leader with LiDAR, six followers without; give goals in RViz')


def change_formation(cfg: RunConfig) -> Command:
    size = ['--radius', f'{cfg.size_parameter():g}'] if cfg.formation == 'circle' else ['--spacing', f'{cfg.distance:g}']
    return Command(['ros2', 'run', 'langrobot_formation', 'formation_cli', 'set', '--formation', cfg.formation, *size, '--execute'],
                   {'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '1'}, 'sends the formation to the running leader-follower simulation')


def to_3d(root: str, run: str, source: str, every: int, python: str) -> Command:
    """python: the one with PyTorch; ROS's own is enough for the depth that the camera measured."""
    src = os.path.join(root, 'src')
    argv = [python if source == 'model' else 'python3', '-m', 'langrobot_depth3d.convert', run, '--source', source]
    return Command(argv + (['--every', str(every)] if every > 1 else []),
                   {'PYTHONPATH': ':'.join(os.path.join(src, p) for p in ('langrobot_depth3d', 'langrobot_mapscale'))},
                   'joins the pictures of a run into one 3D model of the hall')


def replay(root: str, run: str, speed: float) -> Command:
    return Command(['bash', eval_script(root, 'replay.sh'), run, f'{speed:g}'], note='plays a finished run in RViz, without Gazebo')


def build() -> Command:
    return Command(['colcon', 'build', '--base-paths', 'src'], note='builds every package of this repository')


def tests(root: str) -> list:
    """Every offline test suite, one command each."""
    src = os.path.join(root, 'src')
    return [Command(['bash', eval_script(root, 'test_fast.sh')], note='mapping, sector division, safety'),
            Command(['python3', '-m', 'pytest', '-q', '-p', 'no:cacheprovider', os.path.join(src, 'langrobot_formation', 'test')],
                    note='formations, followers, assembly'),
            Command(['python3', '-m', 'pytest', '-q', '-p', 'no:cacheprovider', os.path.join(src, 'langrobot_depth3d', 'test')],
                    note='pictures to 3D'),
            Command(['python3', '-m', 'pytest', '-q', '-p', 'no:cacheprovider', os.path.join(src, 'langrobot_cli', 'test')],
                    note='this command')]
