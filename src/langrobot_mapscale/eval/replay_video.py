#!/usr/bin/env python3
"""A short video of a recorded run, drawn from its files (map every few seconds, robot paths, regions, orders). It shows what the
team knew and where the robots were; it is NOT a screen recording of Gazebo or RViz, and the picture says so.

    replay_video.py <run folder> <out.mp4> [--seconds 24] [--png still.png]"""
import argparse
import csv
import glob
import json
import math
import os
import subprocess
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import layouts  # noqa: E402

FPS, WIDTH = 12, 960
FONT = cv2.FONT_HERSHEY_SIMPLEX


def rows(run, name):
    p = os.path.join(run, name)
    if not os.path.exists(p):
        return []
    with open(p) as fh:
        return [json.loads(x) for x in fh if x.strip()]


def table(run, name):
    p = os.path.join(run, name)
    if not os.path.exists(p):
        return {}
    with open(p) as fh:
        return json.load(fh)


def poses(run):
    out = {}
    for name in ('truth.csv', 'estimate.csv'):
        p = os.path.join(run, name)
        if os.path.exists(p):
            with open(p) as fh:
                for q in csv.DictReader(fh):
                    try:
                        out.setdefault(q['robot'], []).append(tuple(float(q[k]) for k in ('t', 'x', 'y', 'yaw')))
                    except (TypeError, ValueError):
                        continue
        if out:
            break
    return {r: np.array(v) for r, v in sorted(out.items())}


def maps(run):
    """[(t, occupancy, (resolution, x0, y0))] sorted by time."""
    out = []
    for f in glob.glob(os.path.join(run, 'coverage_maps', '*.npz')):
        z = np.load(f)
        if 'merged' in z:
            out.append((int(os.path.basename(f)[:-4]), z['merged'], tuple(float(v) for v in z['merged_info'])))
    return sorted(out, key=lambda m: m[0])


class View:
    def __init__(self, ms, tracks):
        res, x0, y0 = ms[-1][2]
        known = np.argwhere(ms[-1][1] >= 0)
        xs, ys = x0 + known[:, 1] * res, y0 + known[:, 0] * res
        self.x0, self.x1, self.y0, self.y1 = xs.min() - 0.6, xs.max() + 0.6, ys.min() - 0.6, ys.max() + 0.6
        self.k = min(WIDTH / (self.x1 - self.x0), 720 / (self.y1 - self.y0))
        self.w = int((self.x1 - self.x0) * self.k) // 2 * 2
        self.h = int((self.y1 - self.y0) * self.k) // 2 * 2

    def px(self, x, y):
        return int(round((x - self.x0) * self.k)), int(round((self.y1 - y) * self.k))

    def grid(self, data, info):
        res, x0, y0 = info
        img = np.full((*data.shape, 3), 200, np.uint8)
        img[(data >= 0) & (data < 25)] = 255
        img[data >= 65] = 40
        m = np.float32([[self.k * res, 0, (x0 - self.x0) * self.k], [0, -self.k * res, (self.y1 - y0) * self.k]])
        return cv2.warpAffine(img, m, (self.w, self.h), flags=cv2.INTER_NEAREST, borderValue=(200, 200, 200))


def region_lines(d):
    """[(corners in the map frame, name)] of the regions of a /team/division."""
    fr, b = d.get('frame'), d.get('box')
    if not fr or not b:
        return []
    c, s = math.cos(fr['heading_rad']), math.sin(fr['heading_rad'])
    out = []
    for name, r in d['regions'].items():
        u0 = b['u_rear'] if r['u_min'] is None else max(r['u_min'], b['u_rear'])
        u1 = b['u_front'] if r['u_max'] is None else min(r['u_max'], b['u_front'])
        v0, v1 = {'left': (r['v_split'], b['v_left']), 'right': (b['v_right'], r['v_split']), 'both': (b['v_right'], b['v_left'])}[r['side']]
        out.append(([(fr['x0'] + u * c - v * s, fr['y0'] + u * s + v * c) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))], name))
    return out


def frame(view, base, t, t0, tracks, regions, done, title, cols):
    img = base.copy()
    for corners, name in regions:
        pts = np.array([view.px(*p) for p in corners])
        if name in done:
            tint = img.copy()
            cv2.fillPoly(tint, [pts], (190, 235, 190))
            img = cv2.addWeighted(tint, 0.35, img, 0.65, 0)
        cv2.polylines(img, [pts], True, (200, 120, 0), 2, cv2.LINE_AA)
        x, y = pts.min(axis=0)
        cv2.putText(img, name + (' done' if name in done else ''), (int(x) + 8, int(y) + 20), FONT, 0.48,
                    (40, 120, 20) if name in done else (150, 80, 0), 1, cv2.LINE_AA)
    for i, (robot, q) in enumerate(tracks.items()):
        n = int(np.searchsorted(q[:, 0], t, side='right'))
        if n == 0:
            continue
        col, trail = cols[i % len(cols)], q[:n][::max(1, n // 400)]
        cv2.polylines(img, [np.array([view.px(a[1], a[2]) for a in trail] + [view.px(q[n - 1, 1], q[n - 1, 2])])], False, col, 2, cv2.LINE_AA)
        _, x, y, yaw = q[n - 1]
        nose = [(0.35, 0), (-0.25, 0.22), (-0.25, -0.22)]
        tri = [view.px(x + a * math.cos(yaw) - b * math.sin(yaw), y + a * math.sin(yaw) + b * math.cos(yaw)) for a, b in nose]
        cv2.fillPoly(img, [np.array(tri)], col, cv2.LINE_AA)
        cv2.polylines(img, [np.array(tri)], True, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.putText(img, robot.replace('robot', ''), (tri[0][0] + 6, tri[0][1] - 6), FONT, 0.55, (0, 0, 0), 2, cv2.LINE_AA)
    bar = np.full((54, view.w, 3), 255, np.uint8)
    cv2.putText(bar, title, (10, 21), FONT, 0.55, (20, 20, 20), 1, cv2.LINE_AA)
    cv2.putText(bar, f'mission time {max(0, t - t0):5.0f} s      replay drawn from the recorded data, not a screen recording', (10, 44), FONT, 0.47,
                (90, 90, 90), 1, cv2.LINE_AA)
    return np.vstack([bar, img])


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('run')
    p.add_argument('out')
    p.add_argument('--seconds', type=float, default=24.0)
    p.add_argument('--png', default='')
    p.add_argument('--title', default='')
    a = p.parse_args()
    ms, tracks = maps(a.run), poses(a.run)
    if not ms or not tracks:
        sys.exit(f'{a.run}: no recorded maps or no poses, nothing to draw')
    run = table(a.run, 'run.json')
    t0 = run.get('t_start') or ms[0][0]
    t1 = run.get('t_end') or max(q[-1, 0] for q in tracks.values())
    view = View(ms, tracks)
    grids = [(t, view.grid(d, i)) for t, d, i in ms]
    ev = rows(a.run, 'allocation.jsonl')
    done = sorted((e['t'], e['name'], e['event'] == 'region_done') for e in ev if e.get('event') in ('region_done', 'region_reopened') and 'name' in e)
    div = table(a.run, 'division.json')
    t_div = [e['t'] for e in div.get('events', []) if e.get('event') == 'divide' and e.get('kind') != 'provisional']
    regions = region_lines(div) if div else []
    cols = layouts.colours_bgr(max(7, len(tracks)))
    title = a.title or os.path.basename(a.run.rstrip('/'))
    n = int(a.seconds * FPS)
    ff = None
    for k in range(n + FPS):                                  # one more second on the last picture
        t = t0 + (t1 - t0) * min(1.0, k / max(1, n - 1))
        base = next((g for tm, g in reversed(grids) if tm <= t), grids[0][1])
        closed = set()
        for te, name, on in done:
            if te <= t:
                (closed.add if on else closed.discard)(name)
        img = frame(view, base, t, t0, tracks, regions if t_div and t >= t_div[-1] else [], closed, title, cols)
        if ff is None:
            ff = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{img.shape[1]}x{img.shape[0]}',
                                   '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '30', '-preset', 'slow',
                                   '-movflags', '+faststart', a.out], stdin=subprocess.PIPE)
        ff.stdin.write(img.tobytes())
    ff.stdin.close()
    if ff.wait():
        sys.exit('ffmpeg failed')
    if a.png:
        cv2.imwrite(a.png, img, [cv2.IMWRITE_JPEG_QUALITY, 82])


if __name__ == '__main__':
    main()
