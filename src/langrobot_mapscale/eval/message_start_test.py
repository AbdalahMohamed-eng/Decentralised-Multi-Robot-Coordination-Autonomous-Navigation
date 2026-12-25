#!/usr/bin/env python3
"""Does every program hear the others after a start like that of a run? Without Gazebo, 15 s per start.

message_start_test.py [--search] [--clean-end] [--starts 5] [--early 25] [--burst 60] [--domain 60]
The early programs send; a helper program (as a controller spawner) starts and ends without a good-bye; then the burst starts at once and listens, as
in mapscale.launch.py. Every program has a number of its own (langrobot_mapscale/dds_numbers.py), as in the launch file. --search: Fast DDS searches
for free numbers, as until 2026-12-25; then one program per start hears nothing (docs/TEST_RESULTS.md 5cj). --clean-end: the helper says good-bye.
Exit status 1 if a program heard nothing. Needs ros-humble-demo-nodes-cpp. Every start uses another ROS domain."""
import argparse
import os
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
from dds_numbers import ENV, Numbers  # noqa: E402

PROFILE = os.path.join(HERE, '..', 'config', 'dds_one_computer.xml')
PROGRAMS = '/opt/ros/humble/lib/demo_nodes_cpp/'
SETTLE_S, HELPER_S, LISTEN_S = 2.0, 1.2, 11.0        # [s] wall: the early programs find each other; life of the helper; time to listen


def one_start(a, domain, tmp):
    """Messages heard by each program of the burst."""
    numbers = None if a.search else Numbers(PROFILE, tmp)
    base = {**os.environ, 'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', ENV: PROFILE}
    running, logs = [], []

    def start(name):
        logs.append(tempfile.TemporaryFile(mode='w+', dir=tmp))
        running.append(subprocess.Popen([PROGRAMS + name], env={**base, **(numbers.env() if numbers else {})}, stdout=logs[-1], stderr=subprocess.STDOUT))
        return running[-1]
    try:
        for _ in range(a.early):
            start('talker')
            time.sleep(0.03)
        time.sleep(SETTLE_S)
        helper = start('listener')
        time.sleep(HELPER_S)
        helper.send_signal(signal.SIGINT if a.clean_end else signal.SIGKILL)
        helper.wait()
        for _ in range(a.burst):
            start('listener')
        time.sleep(LISTEN_S)
    finally:
        for p in running:
            p.kill()
        for p in running:
            p.wait()
    heard = []
    for log in logs[a.early + 1:]:
        log.seek(0)
        heard.append(log.read().count('I heard'))
    return heard


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--search', action='store_true')
    p.add_argument('--clean-end', action='store_true')
    for name, value in (('starts', 5), ('early', 25), ('burst', 60), ('domain', 60)):
        p.add_argument(f'--{name}', type=int, default=value)
    a = p.parse_args()
    lost = 0
    for k in range(a.starts):
        with tempfile.TemporaryDirectory() as tmp:
            heard = one_start(a, a.domain + k, tmp)
        deaf = [i for i, n in enumerate(heard) if n == 0]
        lost += bool(deaf)
        print(f'start {k + 1}: {len(heard)} programs listen to {a.early}, heard {min(heard)} to {max(heard)} messages, deaf {len(deaf)} {deaf[:5]}', flush=True)
    print(f"{'searched numbers' if a.search else 'own numbers'}, helper ends {'cleanly' if a.clean_end else 'uncleanly'}: "
          f'{lost} of {a.starts} starts with a deaf program')
    return 1 if lost else 0


if __name__ == '__main__':
    sys.exit(main())
