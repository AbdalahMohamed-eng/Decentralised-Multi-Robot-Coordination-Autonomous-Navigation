"""Ultrasonic board protocol (usonic.py) and its node against a simulated board on a pseudo terminal. Not a test of real sensors."""
import math
import os
import pty
import subprocess
import sys
import time
import tty

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import usonic  # noqa: E402


def test_round_trip_and_the_two_kinds_of_no_distance():
    assert usonic.parse(usonic.encode(7, 2, 431, 12)) == usonic.Reading(7, 2, 0.431, 0.012)
    assert usonic.parse(usonic.encode(7, 2, usonic.NO_ECHO, 0)).range_m == math.inf
    assert math.isnan(usonic.parse(usonic.encode(7, 2, usonic.BROKEN, 0)).range_m)


@pytest.mark.parametrize('line', ['', '$US,1,2,431,12*00', '$US,1,2,431*', 'US,1,2,431,12', usonic.encode(1, 9, 431, 12), usonic.encode(1, 2, -3, 12),
                                  usonic.encode(1, 2, 431, 5000), usonic.encode(1, 2, 431, 12)[:-4], usonic.encode(1, 2, 431, 12).replace('431', '931')])
def test_damaged_or_implausible_lines_are_refused(line):
    assert usonic.parse(line) is None


def test_stream_in_pieces_with_noise_and_a_hanging_board():
    s, text = usonic.Stream(), b''.join(usonic.encode(k, k % 8, 100 * k + 50, 5).encode() for k in range(20))
    data = b'\x00\xffgarbage\n' + text
    got = [r for i in range(0, len(data), 7) for r in s.feed(data[i:i + 7])]
    assert [r.seq for r in got] == list(range(20)) and (s.bad, s.repeated, s.lost) == (1, 0, 0)
    assert not s.feed(usonic.encode(19, 3, 900, 5).encode() * 5) and s.repeated == 5          # the same line again and again


def test_every_sensor_is_heard_within_the_stale_time():
    times = {}
    for k in range(40):
        for i in usonic.SLOTS[k % len(usonic.SLOTS)]:
            times.setdefault(i, []).append(0.03 * k)
    assert sorted(times) == list(range(8))
    assert max(b - a for t in times.values() for a, b in zip(t, t[1:], strict=False)) <= 0.15 + 1e-9        # stale_timeout 0.3 s
    front = {0, 1, 2}
    assert all(len(front & set(s)) == 1 for s in usonic.SLOTS)                                              # never two on one side


def test_node_publishes_what_the_supervisor_reads_and_nothing_from_a_silent_board(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Range
    master, slave = pty.openpty()
    tty.setraw(slave)
    env = dict(os.environ, ROS_DOMAIN_ID='91', ROS_LOCALHOST_ONLY='1',
               PYTHONPATH=os.path.join(HERE, '..', 'langrobot_mapscale') + ':' + os.environ.get('PYTHONPATH', ''))
    os.environ.update(ROS_DOMAIN_ID='91', ROS_LOCALHOST_ONLY='1')
    cfg = os.path.join(HERE, '..', '..', 'langrobot_bringup', 'config', 'ultrasonic.yaml')
    params = tmp_path / 'p.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': usonic.node_params(yaml.safe_load(open(cfg))['sensors'])}}))
    p = subprocess.Popen([sys.executable, os.path.join(HERE, '..', 'scripts', 'ultrasonic_serial.py'), '--ros-args', '-r', '__ns:=/robot1',
                          '-p', f'port:={os.ttyname(slave)}', '--params-file', str(params)], env=env)
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    node, got = rclpy.create_node('listener', context=ctx), {}
    ex = rclpy.executors.SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    for n in usonic.NAMES:
        node.create_subscription(Range, f'/robot1/ultrasonic/{n}', lambda m, n=n: got.setdefault(n, []).append(m), qos_profile_sensor_data)
    try:
        seq, end = 0, time.monotonic() + 15.0
        while len(got) < 8 and time.monotonic() < end:
            for i in range(8):
                os.write(master, usonic.encode(seq, i, [300, usonic.NO_ECHO, usonic.BROKEN, 4000, 500, 600, 700, 800][i], 20).encode())
                seq += 1
            ex.spin_once(timeout_sec=0.03)
        assert len(got) == 8
        assert got['front'][-1].range == pytest.approx(0.3) and got['front'][-1].header.frame_id == 'robot1/ultrasonic_front_link'
        assert got['front_left'][-1].range == math.inf and math.isnan(got['front_right'][-1].range) and got['rear'][-1].range == math.inf
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.05)
        got.clear()
        end = time.monotonic() + 0.6
        while time.monotonic() < end:                                      # the board says nothing: no old value is repeated
            ex.spin_once(timeout_sec=0.05)
        assert not got
    finally:
        p.terminate()
        p.wait(10)
        node.destroy_node()
        rclpy.shutdown(context=ctx)
        os.close(master)
