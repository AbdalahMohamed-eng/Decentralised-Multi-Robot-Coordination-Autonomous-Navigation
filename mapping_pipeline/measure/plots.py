"""PNG figures from the per-run reports of report.py (dicts as written to report.json).

coverage_over_time.png  share of the reachable space known to the map, against simulation time.
speed_accuracy.png      time to 90 % coverage (speed) against scores of the run's final map and,
                        where estimates were recorded, the worst robot's position RMSE.

Runs that never reach 90 % are drawn at their last map time with a hollow marker: a timeout is a
result. Runs without mapping scores are named under the figure, never silently left out.
"""
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

LEVEL = 0.90
# validated categorical order on a white surface (dataviz reference palette); fixed, never cycled
SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
INK, INK2, GRID, SURFACE = '#191919', '#666666', '#e6e6e6', '#ffffff'
STYLE = {'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE, 'savefig.facecolor': SURFACE,
         'font.size': 9, 'text.color': INK, 'axes.labelcolor': INK2, 'axes.edgecolor': GRID,
         'xtick.color': INK2, 'ytick.color': INK2, 'axes.grid': True, 'grid.color': GRID,
         'grid.linewidth': 0.8, 'axes.axisbelow': True, 'axes.spines.top': False,
         'axes.spines.right': False, 'legend.frameon': False, 'axes.titlesize': 10}


def _name(report):
    verdict = report.get('verdict')
    return report['run'] + {'FAIL': ' (FAIL)', 'NO RESULT': ' (no result)'}.get(verdict, '')


def _split(reports):
    have = [r for r in reports if r.get('mapping', {}).get('coverage_curve')]
    return have, [_name(r) for r in reports if r not in have]


def _footnote(fig, lines):
    if lines:
        fig.text(0.01, -0.01, '\n'.join(lines), ha='left', va='top', fontsize=8, color=INK2)


def _title(text, world):
    return f'{text}, world {os.path.splitext(os.path.basename(world))[0]}' if world else text


def _level_line(ax):
    ax.axhline(100 * LEVEL, color=INK2, linewidth=0.8)
    ax.annotate(f'{LEVEL:.0%}'.replace('%', ' %'), (0, 100 * LEVEL), xytext=(3, 3),
                textcoords='offset points', fontsize=8, color=INK2)


def _curve(ax, report, color):
    t, c = zip(*report['mapping']['coverage_curve'])
    c = [100 * v for v in c]
    ax.plot(t, c, color=color, linewidth=1.8, solid_capstyle='round', label=_name(report))
    ax.plot(t[-1], c[-1], 'o', color=color, markersize=6, markeredgecolor=SURFACE, markeredgewidth=1.2)
    return t[-1], c[-1]


def coverage_figure(reports, world=None):
    have, missing = _split(reports)
    if not have:
        return None
    if len(have) <= len(SERIES):
        fig, ax = plt.subplots(figsize=(8, 4.5))
        ends = [(_curve(ax, r, SERIES[i]), r) for i, r in enumerate(have)]
        _level_line(ax)
        ax.set_xlim(left=0)
        ax.set_ylim(0, 105)
        ax.set_xlabel('Simulation time [s]')
        ax.set_ylabel('Coverage of reachable space [%]')
        ax.set_title(_title('Coverage over time', world), loc='left')
        if len(have) > 1:
            ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1), fontsize=8)
        if len(have) <= 4:
            placed = []
            for (t, c), r in sorted(ends, key=lambda e: e[0][1]):
                if all(abs(c - other) > 6 for other in placed):      # the legend names the rest
                    ax.annotate(f'{c:.0f} %', (t, c), xytext=(6, 0), textcoords='offset points',
                                va='center', fontsize=8, color=INK)
                    placed.append(c)
    else:       # more series than distinct colours: one small panel per run
        cols = 4
        rows = math.ceil(len(have) / cols)
        fig, axes = plt.subplots(rows, cols, figsize=(11, 2.3 * rows + 0.6), sharex=True, sharey=True,
                                 squeeze=False)
        for ax in axes.flat[len(have):]:
            ax.set_visible(False)
        for ax, r in zip(axes.flat, have):
            _curve(ax, r, SERIES[0])
            _level_line(ax)
            ax.set_title(_name(r), loc='left', fontsize=8)
            ax.set_ylim(0, 105)
        axes[0][0].set_xlim(left=0)
        fig.suptitle(_title('Coverage over time [%]', world), x=0.01, ha='left')
        fig.supxlabel('Simulation time [s]', color=INK2, fontsize=9)
        fig.tight_layout()
    _footnote(fig, ['Not plotted (no mapping scores): ' + ', '.join(missing)] if missing else [])
    return fig


def speed_accuracy_figure(reports, world=None):
    have, missing = _split(reports)
    if not have:
        return None
    panels = [('Wall precision (higher is better)', lambda r: r['mapping'].get('wall_precision')),
              ('Wall recall (higher is better)', lambda r: r['mapping'].get('wall_recall')),
              ('Free-space IoU (higher is better)', lambda r: r['mapping'].get('free_iou'))]
    if any(r.get('position_rmse_m') for r in have):
        panels.append(('Position RMSE, worst robot [m] (lower is better)',
                       lambda r: max(r.get('position_rmse_m', {}).values(), default=None)))
    reached = [r['mapping'].get('time_to_90_s') is not None for r in have]
    xs = [r['mapping']['time_to_90_s'] if ok else r['mapping']['coverage_curve'][-1][0]
          for r, ok in zip(have, reached)]
    # many runs or long names would collide in the panels: number the points, key under the figure
    numbered = len(have) > 6 or any(len(_name(r)) > 16 for r in have)
    short = [str(i + 1) if numbered else _name(r) for i, r in enumerate(have)]

    cols = 2
    rows = math.ceil(len(panels) / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(10, 3.4 * rows + 0.6), sharex=True, squeeze=False)
    for ax in axes.flat[len(panels):]:
        ax.set_visible(False)
    skipped = []
    for ax, (title, value) in zip(axes.flat, panels):
        spots = {}
        for x, ok, r, label in zip(xs, reached, have, short):
            y = value(r)
            if y is None or math.isnan(y):
                skipped.append(f'{_name(r)} in "{title.split(" (")[0]}"')
                continue
            ax.plot(x, y, 'o', markersize=8, markerfacecolor=SERIES[0] if ok else SURFACE,
                    markeredgecolor=SURFACE if ok else SERIES[0], markeredgewidth=1.6)
            spots.setdefault((round(x, 1), round(y, 4)), []).append(label)
        for spot, labels in spots.items():      # coinciding runs share one label
            ax.annotate(', '.join(labels), spot, xytext=(7, 3), textcoords='offset points',
                        fontsize=8, color=INK).set_in_layout(False)     # must not shrink the panel
        ax.set_title(title, loc='left', fontsize=9)
        ax.margins(x=0.15, y=0.18)
    for col in range(cols):     # label the lowest visible panel of each column
        ax = [a for a in axes[:, col] if a.get_visible()][-1]
        ax.set_xlabel('Time to 90 % coverage [s]  (left = faster)')
        ax.tick_params(labelbottom=True)
    fig.suptitle(_title('Speed against accuracy', world), x=0.01, ha='left')
    if not all(reached):
        fig.legend(handles=[
            Line2D([], [], marker='o', linestyle='', markersize=8, color=SERIES[0], label='reached 90 %'),
            Line2D([], [], marker='o', linestyle='', markersize=8, markerfacecolor=SURFACE,
                   markeredgecolor=SERIES[0], markeredgewidth=1.6,
                   label='90 % never reached (drawn at end of run)')],
            loc='upper right', ncol=2, fontsize=8)
    fig.tight_layout()
    notes = ['Accuracy is that of the final map and of the whole run.']
    if numbered:
        notes += ['   '.join(f'{i + 1} = {_name(r)}' for i, r in enumerate(have) if j <= i < j + 2)
                  for j in range(0, len(have), 2)]
    if missing:
        notes.append('Not plotted (no mapping scores): ' + ', '.join(missing))
    if skipped:
        notes.append('No value: ' + ', '.join(skipped))
    _footnote(fig, notes)
    return fig


def save(reports, out_dir, world=None):
    """Write the figures, return their paths (empty if no run has mapping scores)."""
    os.makedirs(out_dir, exist_ok=True)
    paths = []
    with plt.rc_context(STYLE):
        for name, build in (('coverage_over_time', coverage_figure), ('speed_accuracy', speed_accuracy_figure)):
            fig = build(reports, world)
            if fig is None:
                continue
            paths.append(os.path.join(out_dir, name + '.png'))
            fig.savefig(paths[-1], dpi=150, bbox_inches='tight')
            plt.close(fig)
    if not paths:
        print('no plots: no run has mapping scores (--world and a recorded map.npz are needed)', file=sys.stderr)
    return paths
