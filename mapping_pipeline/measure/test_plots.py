import json
import math
import sys

import numpy as np

import plots
import report
import test_report
import worldmap as w


def run(name, rate, t_end=100, rmse=None, verdict='PASS'):
    """Synthetic report: coverage rises linearly with the given rate."""
    curve = [(t, min(rate * t, 1.0)) for t in range(10, t_end + 1, 10)]
    out = {'run': name, 'verdict': verdict,
           'mapping': {'coverage_curve': curve, 'time_to_90_s': next((t for t, c in curve if c >= 0.9), None),
                       'wall_precision': 0.9, 'wall_recall': 0.8, 'free_iou': float('nan')}}
    if rmse:
        out['position_rmse_m'] = {'leader': rmse / 2, 'follower_1': rmse}
    return out


def texts(fig):
    return [t.get_text() for t in fig.findobj(match=lambda a: hasattr(a, 'get_text'))]


def test_both_pngs_are_written(tmp_path):
    reports = [run('fast', 0.02, rmse=0.05), run('slow', 0.005), {'run': 'broken', 'verdict': 'NO RESULT'}]
    paths = plots.save(reports, str(tmp_path / 'fig'), '/w/factory.sdf')
    assert [p.split('/')[-1] for p in paths] == ['coverage_over_time.png', 'speed_accuracy.png']
    for p in paths:
        with open(p, 'rb') as fh:
            assert fh.read(8) == b'\x89PNG\r\n\x1a\n'


def test_coverage_lines_and_missing_runs_are_named():
    fig = plots.coverage_figure([run('a', 0.02), run('b', 0.005, verdict='FAIL'), {'run': 'broken'}])
    ax = fig.axes[0]
    curves = {line.get_label(): list(line.get_ydata()) for line in ax.lines if len(line.get_xdata()) == 10}
    assert curves['a'][-1] == 100 and curves['b (FAIL)'][-1] == 50
    assert any('Not plotted' in t and 'broken' in t for t in texts(fig))


def test_timeout_is_drawn_hollow_at_end_of_run():
    fig = plots.speed_accuracy_figure([run('fast', 0.02, rmse=0.05), run('slow', 0.005, t_end=80)])
    precision = fig.axes[0]
    points = {float(line.get_xdata()[0]): line for line in precision.lines}
    assert set(points) == {50.0, 80.0}                     # reached at 50 s; timeout at its last map
    assert points[80.0].get_markerfacecolor() == plots.SURFACE
    assert points[50.0].get_markerfacecolor() == plots.SERIES[0]
    assert len([a for a in fig.axes if a.get_visible()]) == 4      # RMSE panel included
    assert [float(p.get_ydata()[0]) for p in fig.axes[3].lines] == [0.05]      # worst robot
    assert any('slow in "Position RMSE' in t for t in texts(fig))


def test_nan_score_and_no_rmse():
    fig = plots.speed_accuracy_figure([run('a', 0.02)])
    assert len([a for a in fig.axes if a.get_visible()]) == 3 and len(fig.axes[2].lines) == 0
    assert math.isnan(run('a', 0.02)['mapping']['free_iou'])


def test_many_runs_use_small_multiples_and_numbered_points():
    reports = [run(f'r{i}', 0.01 + 0.001 * i) for i in range(10)]
    assert len([a for a in plots.coverage_figure(reports).axes if a.get_visible()]) == 10
    assert any('10 = r9' in t for t in texts(plots.speed_accuracy_figure(reports)))


def test_nothing_to_plot(tmp_path):
    assert plots.save([{'run': 'x', 'verdict': 'PASS'}], str(tmp_path)) == []


def test_report_command_writes_tables_and_plots(tmp_path, monkeypatch, capsys):
    world = tmp_path / 't.sdf'
    world.write_text(test_report.WORLD)
    truth = w.true_map(str(world))
    for name in ('run_a', 'run_b'):
        d = tmp_path / name
        d.mkdir()
        np.savez(d / 'map.npz', data=truth.data, res=truth.res, origin=truth.origin, t=20)
        (d / 'poses.jsonl').write_text(json.dumps(
            {'t': 1.0, 'p': {'leader': [0, 0, 0]}, 'e': {'leader': [0.03, 0.04, 0, 1.0]}}) + '\n')
    monkeypatch.setattr(sys, 'argv', ['report.py', str(tmp_path / 'run_a'), str(tmp_path / 'run_b'),
                                      '--world', str(world), '--plots', str(tmp_path / 'fig'),
                                      '--summary', str(tmp_path / 's.md')])
    report.main()
    assert '| run_a | 0.05 |' in (tmp_path / 's.md').read_text()
    assert sorted(p.name for p in (tmp_path / 'fig').iterdir()) == ['coverage_over_time.png', 'speed_accuracy.png']


def test_long_run_names_are_numbered_and_do_not_squash_the_panels():
    long = 'teamfix_demo_nav_warehouse_s1_sim'
    fig = plots.speed_accuracy_figure([run(long, 0.02), run('b', 0.005)])
    assert any(f'1 = {long}' in t for t in texts(fig))
    fig.canvas.draw()
    assert all(a.get_position().width > 0.35 for a in fig.axes if a.get_visible())
