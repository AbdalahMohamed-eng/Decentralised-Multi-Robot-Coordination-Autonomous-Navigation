#!/usr/bin/env python3
"""Render a recorded run to a top-down MP4 (an animation of logged ground truth, not camera footage).

    render.py <run_dir> --world <file.sdf> [--title T] [--speed 10]

Reads <run_dir>/poses.jsonl and, if present, <run_dir>/result.json. Writes <run_dir>/video.mp4.
"""
import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np

W, H, HEAD, FPS = 1280, 720, 70, 20
LEN, WID = 0.34, 0.20
COLORS = [(40, 40, 220), (220, 120, 30), (40, 160, 40), (0, 150, 230), (170, 50, 170), (160, 160, 0), (90, 90, 90)]
NAMES = ['leader'] + [f'follower_{i}' for i in range(1, 7)]


def pose_of(el):
    v = [float(x) for x in (el.findtext('pose') or '0 0 0 0 0 0').split()]
    return v[0], v[1], v[5]


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def boxes(world):
    """(x, y, yaw, sx, sy) of every box collision in the world, ground planes excluded."""
    out = []
    for model in ET.parse(world).getroot().iter('model'):
        m = pose_of(model)
        for link in model.findall('link'):
            lk = compose(m, pose_of(link))
            for col in link.findall('collision'):
                size = col.findtext('geometry/box/size')
                if not size:
                    radius = col.findtext('geometry/cylinder/radius')
                    if radius:
                        d = 2 * float(radius)
                        out.append((*compose(lk, pose_of(col)), d, d))   # drawn as a square
                    continue
                sx, sy, _ = (float(x) for x in size.split())
                if sx < 50 and sy < 50:
                    out.append((*compose(lk, pose_of(col)), sx, sy))
    return out


def corners(x, y, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2), (sx / 2, -sy / 2))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--world', required=True)
    ap.add_argument('--title', default='')
    ap.add_argument('--speed', type=float, default=10.0, help='playback speed, x simulation time')
    args = ap.parse_args()

    with open(os.path.join(args.run_dir, 'poses.jsonl')) as fh:
        rows = [json.loads(line) for line in fh if line.endswith('\n')]
    rows = [r for r in rows if r['p']]
    if not rows:
        raise SystemExit(f'no poses recorded in {args.run_dir}')
    verdict = 'no result file'
    res_path = os.path.join(args.run_dir, 'result.json')
    if os.path.exists(res_path):
        with open(res_path) as fh:
            res = json.load(fh)
        verdict = 'PASS' if res.get('pass') else 'FAIL'
        verdict += f"  collisions={len(res.get('_collisions', []))}"

    # view: the area the robots used, plus a margin
    xs = [p[0] for r in rows for p in r['p'].values()]
    ys = [p[1] for r in rows for p in r['p'].values()]
    x0, x1, y0, y1 = min(xs) - 2, max(xs) + 2, min(ys) - 2, max(ys) + 2
    scale = min(W / (x1 - x0), (H - HEAD) / (y1 - y0))
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2

    def px(x, y):
        return int(W / 2 + (x - cx) * scale), int(HEAD + (H - HEAD) / 2 - (y - cy) * scale)

    base = np.full((H, W, 3), 245, np.uint8)
    for b in boxes(args.world):
        cv2.fillPoly(base, [np.array([px(*p) for p in corners(*b)])], (170, 165, 160))
    trails = base.copy()

    out = os.path.join(args.run_dir, 'video.mp4')
    video = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
    step = args.speed / FPS
    next_t, last = rows[0]['t'], {}
    font = cv2.FONT_HERSHEY_SIMPLEX
    frame = base
    for r in rows:
        for name, p in r['p'].items():
            color = COLORS[NAMES.index(name)] if name in NAMES else (0, 0, 0)
            if name in last:
                cv2.line(trails, px(*last[name][:2]), px(*p[:2]), color, 1, cv2.LINE_AA)
            last[name] = p
        if r['t'] < next_t:
            continue
        while next_t <= r['t']:
            next_t += step
        frame = trails.copy()
        for name, (x, y, yaw) in r['p'].items():
            i = NAMES.index(name) if name in NAMES else 6
            cv2.fillPoly(frame, [np.array([px(*p) for p in corners(x, y, yaw, LEN, WID)])], COLORS[i], cv2.LINE_AA)
            cv2.line(frame, px(x, y), px(x + 0.3 * math.cos(yaw), y + 0.3 * math.sin(yaw)), (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(frame, 'L' if i == 0 else str(i), px(x - 0.05, y + 0.25), font, 0.5, COLORS[i], 1, cv2.LINE_AA)
        cv2.putText(frame, args.title or os.path.basename(args.run_dir), (16, 28), font, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(frame, f"sim {r['t']:.0f} s   {r['phase'][:60]}   ({args.speed:g}x, top-down from ground truth)",
                    (16, 56), font, 0.55, (60, 60, 60), 1, cv2.LINE_AA)
        video.write(frame)

    end = frame.copy()
    cv2.rectangle(end, (W // 2 - 260, H // 2 - 45), (W // 2 + 260, H // 2 + 35), (255, 255, 255), -1)
    cv2.putText(end, f'RESULT: {verdict}', (W // 2 - 240, H // 2 + 8), font, 0.9, (0, 0, 0), 2, cv2.LINE_AA)
    for _ in range(FPS * 4):
        video.write(end)
    video.release()
    print(out)


if __name__ == '__main__':
    main()
