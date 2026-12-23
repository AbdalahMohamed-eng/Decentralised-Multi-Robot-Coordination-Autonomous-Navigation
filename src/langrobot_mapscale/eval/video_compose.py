#!/usr/bin/env python3
"""EVAL ONLY (eval/make_video.sh): frames captured from the replay (video_capture.py) -> MP4, RViz on the left, the
overhead Gazebo camera on the right, captions: speed-up factor, sim time since the team start, and the real coverage
of the true map from metrics.json (coverage_over_time_s_pct). Nothing is drawn that the run did not produce.

    video_compose.py <run_dir> <frames_dir> <out.mp4> <fps>
Writes with ffmpeg (libx264) if it is installed, otherwise OpenCV (mp4v).
"""
import csv
import json
import os
import shutil
import subprocess
import sys

import cv2
import numpy as np

HEIGHT = 720              # [px] output frame height
FONT = cv2.FONT_HERSHEY_SIMPLEX


def coverage_at(curve, t):
    """Coverage [%] of the last sample at or before t (since the team start); None before the first sample."""
    best = None
    for ts, pct in curve:
        if ts <= t:
            best = pct
    return best


def fit(img, h):
    return cv2.resize(img, (int(img.shape[1] * h / img.shape[0]), h), interpolation=cv2.INTER_AREA)


def caption(img, lines):
    bar = np.full((40 * len(lines) + 16, img.shape[1], 3), 255, np.uint8)
    for k, text in enumerate(lines):
        cv2.putText(bar, text, (16, 36 + 40 * k), FONT, 0.9, (20, 20, 20), 2, cv2.LINE_AA)
    return np.vstack([bar, img])


def main():
    run, frames, out, fps = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
    metrics = json.load(open(os.path.join(run, 'metrics.json')))
    t_start = float(json.load(open(os.path.join(run, 'run.json')))['t_start'])
    curve = metrics.get('coverage_over_time_s_pct') or []
    rows = list(csv.DictReader(open(os.path.join(frames, 'index.csv'))))
    rows = [r for r in rows if float(r['sim_t']) >= t_start]
    if len(rows) < 2:
        raise SystemExit('fewer than 2 captured frames after the team start')
    step = float(np.median(np.diff([float(r['sim_t']) for r in rows])))
    speed = step * fps
    blank_cam = None
    writer, proc, size = None, None, None
    for r in rows:
        t = float(r['sim_t']) - t_start
        left = fit(cv2.imread(os.path.join(frames, r['rviz'])), HEIGHT)
        cam = cv2.imread(os.path.join(frames, r['cam'])) if r['cam'] else None
        if cam is None:
            blank_cam = blank_cam if blank_cam is not None else np.full((HEIGHT, HEIGHT, 3), 200, np.uint8)
            right = blank_cam
        else:
            right = fit(cam, HEIGHT)
        frame = np.hstack([left, right])
        cov = coverage_at(curve, t)
        frame = caption(frame, [
            f'{speed:.1f}x speed-up of simulation time  |  sim time since team start {t:6.1f} s  |  '
            f'coverage of the true map {cov:.1f} %' if cov is not None else
            f'{speed:.1f}x speed-up of simulation time  |  sim time since team start {t:6.1f} s',
            'left: RViz replay of the run bag (division, robots, frontiers, goals, plans)  |  right: overhead camera'])
        if frame.shape[1] % 2:
            frame = frame[:, :-1]
        if frame.shape[0] % 2:
            frame = frame[:-1]
        if size is None:
            size = (frame.shape[1], frame.shape[0])
            if shutil.which('ffmpeg'):
                proc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                                         '-s', f'{size[0]}x{size[1]}', '-r', str(fps), '-i', '-', '-c:v', 'libx264',
                                         '-pix_fmt', 'yuv420p', '-crf', '23', out], stdin=subprocess.PIPE)
            else:
                writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, size)
        frame = cv2.resize(frame, size)
        if proc:
            proc.stdin.write(frame.tobytes())
        else:
            writer.write(frame)
    if proc:
        proc.stdin.close()
        proc.wait()
    else:
        writer.release()
    print(f'{out}: {len(rows)} frames at {fps} fps = {len(rows) / fps:.0f} s, {speed:.1f}x sim time, '
          f'writer {"ffmpeg" if proc else "OpenCV mp4v"}')


if __name__ == '__main__':
    main()
