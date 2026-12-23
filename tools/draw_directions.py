#!/usr/bin/env python3
"""Draws who gets which area with a vertical and a horizontal division, from two recorded missions (Gazebo or offline).

    python3 tools/draw_directions.py <world.sdf> <vertical run> <horizontal run> <out.png>

A run is a folder with division.json. Grey: obstacles from the world file; dots: where the robots started."""
import json
import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'langrobot_mapscale', p) for p in ('langrobot_mapscale', 'eval')]
import bands  # noqa: E402
import worldmap  # noqa: E402

COLORS = {'robot1': '#d1495b', 'robot2': '#2e86ab', 'robot3': '#7fb7d3', 'robot4': '#3b8b5a', 'robot5': '#93c6a3', 'robot6': '#d98e04', 'robot7': '#f2c572'}
FREE = '#bdbdbd'


def draw(ax, truth, run: str, title: str) -> None:
    with open(os.path.join(run, 'division.json')) as fh:
        d = json.load(fh)
    f, box = d['frame'], d['box']
    frame = bands.Frame(f['x0'], f['y0'], f['heading_rad'])
    wall = (truth.data > 0).astype(float)
    x0, y0 = truth.origin[:2]
    ax.imshow(wall, origin='lower', cmap='Greys', vmin=0, vmax=1.5, zorder=3, alpha=wall,
              extent=(x0, x0 + wall.shape[1] * truth.res, y0, y0 + wall.shape[0] * truth.res))
    for r in d['regions'].values():
        u0, u1 = (box['u_rear'] if r['u_min'] is None else r['u_min']), (box['u_front'] if r['u_max'] is None else r['u_max'])
        split = r['v_split']
        v0, v1 = (split, box['v_left']) if r['side'] == 'left' else (box['v_right'], split)
        corners = [frame.xy(u, v) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]
        owner = r['owner'] if r['owner'] in COLORS else None
        ax.fill(*zip(*corners, strict=True), color=COLORS.get(owner, FREE), alpha=0.55, zorder=1)
        ax.plot(*zip(*corners, corners[0], strict=True), color='white', lw=2, zorder=2)
        cx, cy = (sum(c[i] for c in corners) / 4 for i in (0, 1))
        ax.text(cx, cy, owner.replace('robot', 'robot ') if owner else 'first to finish', ha='center', va='center', fontsize=11, weight='bold', zorder=5,
                bbox={'fc': 'white', 'ec': 'none', 'alpha': 0.8, 'pad': 2})
    ax.set_title(title, fontsize=13, loc='left')
    ax.set_aspect('equal')
    ax.set_xlabel('metres')


def main() -> int:
    if len(sys.argv) != 5:
        sys.stderr.write(__doc__)
        return 2
    world, vertical, horizontal, out = sys.argv[1:]
    truth = worldmap.true_map(world)
    fig, axes = plt.subplots(2, 1, figsize=(10, 11.2), constrained_layout=True)
    draw(axes[0], truth, vertical, 'Vertical: cut across the leader\'s way')
    draw(axes[1], truth, horizontal, 'Horizontal: cut along the leader\'s way')
    fig.savefig(out, dpi=90)
    return 0


if __name__ == '__main__':
    sys.exit(main())
