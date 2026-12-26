"""The recording that every run makes for ./langrobot replay (eval/rviz_check.sh, eval/replay.sh). No ROS."""
import json
import os
import re
import subprocess
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def text(*path):
    with open(os.path.join(HERE, '..', *path)) as fh:
        return fh.read()


def test_everything_that_rviz_shows_is_recorded():
    """Owner 2026-12-26: a run has to be checked in RViz, also afterwards. n7_fast3 to n7_fact_dc3 left nothing that RViz can play."""
    script = text('eval', 'rviz_check.sh')
    part = script[script.index('REPLAY_BAG:-1'):script.index('bag replay_bag')]
    recorded = {t.replace('$i', '1') for t in re.findall(r'/[A-Za-z_$/]+[a-z]', part)}
    shown = {t for t in re.findall(r'Value: (/\S+)', text('rviz', 'division.rviz')) if not re.match('/robot[2-7]/', t)}
    made = {t for t in re.findall(r"'(/video/\w+)'", text('eval', 'video_feed.py'))}             # at the replay, from /map and /team/pose
    assert shown - recorded - made == set() and {'/clock', '/map', '/team/pose'} <= recorded
    assert not any(k in t for t in recorded for k in ('scan', 'image', 'color', 'depth')), 'the recording stays small'


def test_the_replay_has_the_fixed_frame_of_the_view():
    """Owner 2026-12-27, replay of n7_ware_v5: Global Status said "Fixed Frame: No tf data". The recording has no frames: the replay gives RViz one."""
    frame = yaml.safe_load(text('rviz', 'division.rviz'))['Visualization Manager']['Global Options']['Fixed Frame']
    script = text('eval', 'replay.sh')
    at = script.index(f'static_transform_publisher" --frame-id {frame} ')
    assert at < script.index('rviz2 -d "$VIEW"') and script[at:].splitlines()[0].endswith('& P+=($!)'), 'it ends with the replay'


def test_the_speed_counts_in_mission_time_and_the_view_shows_the_whole_hall(tmp_path):
    """n7_fact_dc4: a run takes 7.8 times as long as its mission, so --speed 4 was half as fast as the mission; and the view stood in a corner of the factory.
    The two small programs inside eval/replay.sh, run as they stand there."""
    script = text('eval', 'replay.sh')
    run = tmp_path / 'run.json'
    run.write_text(json.dumps(dict(robots=['robot1'], t_start=14.0, t_end=326.0, wall_elapsed_s=2433.0)))
    code = re.search(r"RATE=\$\(python3 -c '([^']+)'", script)[1]
    out = subprocess.run([sys.executable, '-c', code, str(run), '4'], capture_output=True, text=True, check=True).stdout
    assert float(out) == pytest.approx(4 * 2433 / 312, abs=0.01)
    hall = np.full((800, 1000), -1, np.int8)                     # 50 x 40 m, zero point at x -10, y -10; known: x 0 to 30, y 0 to 20
    hall[200:601, 200:801] = 0
    np.savez(tmp_path / 'maps.npz', merged=hall, merged_info=np.array([0.05, -10.0, -10.0]))
    code = script[script.index("<<'PY'"):script.index('\nPY\n')].split('\n', 1)[1]
    files = [os.path.join(HERE, '..', 'rviz', 'division.rviz'), str(tmp_path / 'maps.npz'), str(tmp_path / 'v.rviz')]
    subprocess.run([sys.executable, '-c', code, *files], check=True)
    now = yaml.safe_load((tmp_path / 'v.rviz').read_text())['Visualization Manager']['Views']['Current']
    assert (now['X'], now['Y']) == pytest.approx((15.0, 10.0), abs=0.1) and 30 * now['Scale'] <= 900 and 20 * now['Scale'] <= 590 and now['Scale'] > 20
