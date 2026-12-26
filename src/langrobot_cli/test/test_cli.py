"""The ./langrobot command: wrong input is refused before anything starts, right input becomes the right command. Starts nothing."""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [os.path.join(SRC, 'langrobot_cli'), os.path.join(SRC, 'langrobot_formation')]
from langrobot_formation import assembly_params as ap  # noqa: E402

from langrobot_cli import ask, commands, main, placement  # noqa: E402
from langrobot_cli.config import WORLDS, ConfigError, RunConfig  # noqa: E402


@pytest.fixture
def repo(tmp_path, monkeypatch):
    """Runs go to a temporary folder; the code is the real one."""
    monkeypatch.setenv('LANGROBOT_ROOT', os.path.dirname(SRC))
    monkeypatch.setenv('LANGROBOT_RUNS', str(tmp_path))
    started = []
    monkeypatch.setattr(main.subprocess, 'run', lambda *a, **k: started.append(a) or pytest.fail('something was started'))
    return started


# ---------------------------------------------------------------- the values
@pytest.mark.parametrize('kw, words', [
    ({'robots': 0}, 'outside 2..7'), ({'robots': 8}, 'outside 2..7'), ({'robots': 2.5}, 'whole number'), ({'robots': True}, 'whole number'),
    ({'distance': 0.3}, 'outside'), ({'distance': 9.0}, 'outside'), ({'distance': float('nan')}, 'number'),
    ({'formation': 'banana'}, 'column'), ({'formation': 'cross', 'robots': 4}, 'at least 5'), ({'formation': 'diamond', 'robots': 3}, 'at least 4'),
    ({'world': 'moon'}, 'warehouse'), ({'direction': 'diagonal'}, 'horizontal'), ({'sensor': 'radar'}, 'lidar'),
    ({'time_limit': 10}, '60 to'), ({'time_limit': -5}, '60 to'), ({'time_limit': 1.5}, 'whole number')])
def test_wrong_values_are_refused_with_the_way_out(kw, words):
    with pytest.raises(ConfigError, match=words):
        RunConfig(**kw)


def test_names_may_be_typed_in_capitals():
    c = RunConfig(formation=' Wedge ', world='FACTORY', direction='Auto')
    assert (c.formation, c.world, c.direction) == ('wedge', 'factory', 'auto')


def test_the_limits_come_from_the_formation_package():
    assert RunConfig(robots=ap.MIN_ROBOTS).robots == ap.MIN_ROBOTS and RunConfig(distance=ap.MAX_SPACING_M, robots=3).distance == ap.MAX_SPACING_M


def test_time_limit_follows_the_world_and_the_team():
    assert RunConfig().limit_s == 300 and RunConfig(robots=2).limit_s == 900 and RunConfig(world='factory').limit_s == 900
    assert RunConfig(time_limit=500).limit_s == 500


def test_many_camera_robots_get_a_slower_simulation():
    """n7_rgbd_wedge_w1 2026-12-23: seven cameras at 0.2 x real time were too much for 8 cores."""
    assert RunConfig(sensor='rgbd').real_time_factor < RunConfig().real_time_factor
    assert RunConfig(sensor='rgbd', robots=2).real_time_factor == RunConfig(robots=2).real_time_factor


def test_pictures_need_camera_robots():
    with pytest.raises(ConfigError, match='--sensor rgbd'):
        RunConfig(pictures=True)
    c = commands.explore('/r', RunConfig(sensor='rgbd', pictures=True), 'l', 'n')
    assert c.env['SENSOR'] == 'rgbd_mast'                      # the one camera sits higher and looks slightly up
    assert c.env['ARGS'] == 'div_direction:=vertical pictures:=true' and 'pictures' not in commands.explore('/r', RunConfig(), 'l', 'n').env['ARGS']


def test_the_simulated_camera_can_make_the_errors_of_a_real_one():
    c = commands.explore('/r', RunConfig(sensor='rgbd', pictures=True, camera_errors=True), 'l', 'n')
    assert c.env['ARGS'].endswith('pictures:=true camera_noise:=true')
    with pytest.raises(ConfigError, match='--pictures'):
        RunConfig(sensor='rgbd', camera_errors=True)


def test_the_camera_of_the_real_robot():
    """Always on its mast, with or without pictures; the simulation is as slow as with the other camera; and it says that it has not run yet."""
    c = RunConfig(sensor='d455', camera_errors=True)
    assert commands.explore('/r', c, 'l', 'n').env['SENSOR'] == 'd455_mast' == RunConfig(sensor='d455', pictures=True).profile
    assert c.real_time_factor == RunConfig(sensor='rgbd').real_time_factor and any('D455' in w for w in c.warnings())
    ran = RunConfig(robots=7, sensor='d455', pictures=True, world='warehouse')              # n7_pictures_ware1, 2026-12-24
    assert not any('D455' in w for w in ran.warnings())
    assert RunConfig(sensor='rgbd').profile == 'rgbd' and RunConfig().profile == 'lidar'


def test_a_run_becomes_a_3d_model(tmp_path, monkeypatch, repo, capsys):
    run = tmp_path / '20261224' / 'sector_division' / 'my_run'
    run.mkdir(parents=True)
    monkeypatch.setenv('LANGROBOT_RUNS', str(tmp_path))
    for name in ('my_run', str(run)):                          # by its name or by its folder
        assert main.main(['to-3d', name, '--dry-run']) == 0                       # the depth camera, owner 2026-12-26
        out = capsys.readouterr().out
        assert f'python3 -m langrobot_depth3d.convert {run} --source sensor' in out
    assert main.main(['to-3d', 'my_run', '--source', 'model', '--every', '3', '--dry-run']) == 0
    assert 'python -m langrobot_depth3d.convert' in capsys.readouterr().out       # the Python that has PyTorch
    for wrong in (['no_such_run'], ['my_run', '--every', '0']):
        assert main.main(['to-3d', *wrong]) == 2
    capsys.readouterr()
    assert main.main(['replay', 'my_run', '--speed', '4', '--dry-run']) == 0
    assert f'eval/replay.sh {run} 4' in capsys.readouterr().out
    for wrong in (['no_such_run'], ['my_run', '--speed', '0']):
        assert main.main(['replay', *wrong]) == 2
    assert repo == []


def test_untested_choices_are_named():
    assert any('plant' in w for w in RunConfig(world='plant').warnings())
    assert any('camera' in w for w in RunConfig(sensor='rgbd', world='factory').warnings())
    assert not any('camera' in w for w in RunConfig(sensor='rgbd', world='factory', pictures=True).warnings())
    assert RunConfig(sensor='rgbd', robots=1).warnings() == []
    assert RunConfig(direction='vertical').warnings() == []


# ---------------------------------------------------------------- the start place
@pytest.mark.parametrize('world', WORLDS)
def test_the_usual_team_has_a_start_place_in_every_world(world):
    p = placement.find(RunConfig(world=world))
    assert p['room_m'] >= placement.ROOM_M[-1] and len(p['poses']) == 7


def test_warehouse_start_is_the_one_of_the_recorded_runs():
    assert placement.find(RunConfig())['layout'] == 'formation:column:0.8@0,0,0'


def test_distance_is_the_distance_between_neighbours_on_a_circle_too():
    import math
    p = placement.find(RunConfig(formation='circle', distance=1.2))['poses']
    near = [min(math.dist(a[:2], b[:2]) for b in p if b is not a) for a in p]
    assert near == pytest.approx([1.2] * 7, abs=0.02)


def test_a_formation_that_fits_nowhere_is_refused(monkeypatch):
    monkeypatch.setattr(placement, 'ROOM_M', (50.0,))
    with pytest.raises(ConfigError, match='fits nowhere'):
        placement.find(RunConfig())


def test_the_picture_shows_every_robot():
    for f in ap.FORMATIONS:
        text = '\n'.join(placement.picture(placement.find(RunConfig(formation=f))['poses']))
        assert all(str(i) in text for i in range(1, 8)), f


# ---------------------------------------------------------------- the commands
def test_explore_command():
    c = commands.explore('/r', RunConfig(robots=4, world='factory', direction='horizontal', watch=True), 'formation:column:0.8@1,2,0', 'x')
    assert c.argv == ['bash', '/r/src/langrobot_mapscale/eval/division_go.sh', 'x', '1500']
    assert c.env['N'] == '4' and c.env['WORLD'] == 'factory_real' and c.env['ARGS'] == 'div_direction:=horizontal' and c.env['WATCH'] == '1'
    assert "LAYOUT='formation:column:0.8@1,2,0'" in c.text()


def test_the_new_formation_is_sent_as_the_formation_tool_wants_it():
    """It was sent without --formation: formation_cli refused every one."""
    from langrobot_formation import formation_cli_v2 as v2
    for f in ap.FORMATIONS:
        argv = commands.change_formation(RunConfig(formation=f)).argv
        a = v2.build_parser().parse_args(argv[argv.index('formation_cli') + 1:])
        assert a.formation == f and a.execute


def test_every_script_a_command_names_exists():
    root = os.path.dirname(SRC)
    cfg = RunConfig()
    for c in (commands.explore(root, cfg, 'l', 'x'), commands.preview(root, cfg, 'f:c@0,0,0', 'o'), commands.direction_test(root, cfg, 'l', 'o'),
              commands.follow(root, 'rooms', 1, True), *commands.tests(root)):
        for a in c.argv:
            if a.startswith(root) and a != 'o':
                assert os.path.exists(a), a


def test_world_files_exist():
    for w in WORLDS.values():
        assert os.path.exists(os.path.join(SRC, 'langrobot_mapscale', 'worlds', w.name + '.sdf'))


# ---------------------------------------------------------------- the terminal
@pytest.mark.parametrize('argv', [['explore'], ['preview', '--formation', 'v'], ['direction-test', '--world', 'factory'], ['assemble', '--formation', 'row'],
                                  ['follow'], ['formation', 'two_teams']])
def test_dry_run_starts_nothing(argv, repo, capsys):
    assert main.main([*argv, '--dry-run']) == 0
    assert '$ ' in capsys.readouterr().out and repo == []


@pytest.mark.parametrize('argv', [['explore', '--robots', '12'], ['explore', '--name', '../../x'], ['assemble', '--start', '9'], ['formation', 'heart']])
def test_wrong_input_ends_with_code_2_and_one_line(argv, repo, capsys):
    assert main.main(argv) == 2
    assert capsys.readouterr().err.startswith('error: ') and repo == []


def test_an_unknown_command_ends_with_code_2():
    with pytest.raises(SystemExit) as e:
        main.main(['fly'])
    assert e.value.code == 2


def test_a_missing_program_is_reported_not_raised(monkeypatch, capsys):
    monkeypatch.setattr(main.subprocess, 'run', lambda *a, **k: (_ for _ in ()).throw(FileNotFoundError()))
    assert main.start(commands.build(), '/', False) == 1 and 'not installed' in capsys.readouterr().err


# ---------------------------------------------------------------- the questions
def _answers(*lines):
    it = iter(lines)
    return lambda prompt: next(it)


def test_questions_take_numbers_names_and_enter():
    said = []
    task, c = ask.run(_answers('1', '5', '1,2', 'wedge', '2', '', 'n'), said.append)
    assert task == 'explore' and (c.robots, c.distance, c.formation, c.world, c.direction, c.watch) == (5, 1.2, 'wedge', 'factory', 'vertical', False)


def test_a_wrong_answer_is_asked_again():
    said = []
    _, c = ask.run(_answers('', '99', 'abc', '3', '0.1', '1', 'diamond', 'v', '', '', 'maybe', 'y'), said.append)
    assert c.robots == 3 and c.distance == 1.0 and c.formation == 'v' and c.watch
    assert sum('type' in s for s in said) >= 4


def test_only_formations_the_team_can_build_are_offered():
    assert 'cross' not in ask.formations(4) and set(ask.formations(7)) == set(ap.FORMATIONS)
    assert set(ask.formations(2)) == {'column', 'row'}


def test_without_a_terminal_the_help_is_shown(monkeypatch, repo, capsys):
    monkeypatch.setattr(main.sys, 'stdin', open(os.devnull))
    assert main.main([]) == 2 and './langrobot explore' in capsys.readouterr().out


def test_one_robot_explores_but_forms_no_formation(capsys):
    assert main.main(['explore', '--robots', '1', '--sensor', 'rgbd', '--dry-run']) == 0
    assert 'N=1 ' in capsys.readouterr().out
    assert main.main(['assemble', '--robots', '1', '--plan-only']) == 2


def test_a_small_computer_is_a_note_not_a_fault(monkeypatch, capsys):
    """GitHub's 4-core computer: the installer stopped with "missing" although everything was installed."""
    codes = []
    for n in (4, 8):
        monkeypatch.setattr(main.os, 'cpu_count', lambda n=n: n)
        codes.append(main.main(['doctor']))
    assert codes[0] == codes[1]
    assert 'note     4 processor cores' in capsys.readouterr().out
