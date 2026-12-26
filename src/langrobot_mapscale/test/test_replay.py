"""The recording that every run makes for ./langrobot replay (eval/rviz_check.sh, eval/replay.sh). No ROS."""
import os
import re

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
