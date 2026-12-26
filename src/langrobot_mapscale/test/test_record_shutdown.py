"""record.py must save the newest map when the run script stops it with SIGINT (regression: maps.npz stayed
up to 30 s old; run 20261219/n7_fix/s2b_n7_headless_rtf0.1_slamlight was scored on the map 15 sim s before its stop).

The run scripts start record.py with `&`. A non-interactive bash starts such a job with SIGINT ignored, so Python
raises no KeyboardInterrupt; only rclpy's handler acts, and spin raises ExternalShutdownException. The test therefore
starts the recorder with SIGINT ignored; without that it passes on the broken code.

Needs a sourced ROS 2 workspace (skipped without one); no Gazebo. Runs on its own ROS domain, localhost only."""
import os
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('langrobot_msgs.msg')
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402

RECORD = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'eval', 'record.py')
DOMAIN = 87                 # not the default domain 0 of the runs
DEADLINE_S = 20.0           # [wall s] limit of each wait; the waits end as soon as the file is there
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def grid(value):
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    m.info.resolution, m.info.width, m.info.height = 0.05, 2, 2
    m.data = [value] * 4
    return m


def saved(path):
    return np.load(path)['merged'].flatten().tolist() if os.path.exists(path) else None


def test_sigint_saves_the_newest_map(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=DOMAIN)
    node = rclpy.create_node('record_shutdown_test', context=context)
    maps, clock = node.create_publisher(OccupancyGrid, '/map', LATCHED), node.create_publisher(Clock, '/clock', 10)
    log = open(tmp_path / 'record.log', 'w')
    recorder = subprocess.Popen([sys.executable, RECORD, str(tmp_path), '1'], stdout=log, stderr=log,
                                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))

    def wait_until_it_listens():
        """The clock below stands still after 80 steps (1.6 s). On a busy computer the recorder starts later than that and never saw time pass."""
        end = time.monotonic() + DEADLINE_S
        while not (clock.get_subscription_count() and maps.get_subscription_count()):
            assert recorder.poll() is None, (tmp_path / 'record.log').read_text()
            assert time.monotonic() < end, 'the recorder does not listen'
            time.sleep(0.02)

    def run_until(sim_s, snapshot, value):
        """Publish /clock from sim_s on (within one 5 s snapshot interval) until the snapshot holds value."""
        end, t = time.monotonic() + DEADLINE_S, sim_s
        while time.monotonic() < end:
            msg = Clock()
            msg.clock.sec, msg.clock.nanosec = int(t), int((t % 1) * 1e9)
            clock.publish(msg)
            t = min(t + 0.05, sim_s + 4.0)
            if any(saved(p) == [value] * 4 for p in (tmp_path / 'coverage_maps').glob(snapshot)):
                return
            assert recorder.poll() is None, (tmp_path / 'record.log').read_text()
            time.sleep(0.02)
        pytest.fail(f'no snapshot {snapshot} with value {value}')

    try:
        wait_until_it_listens()
        maps.publish(grid(0))
        run_until(30.0, '00003[0-4].npz', 0)            # 30 s: a periodic save of maps.npz
        maps.publish(grid(100))
        time.sleep(0.5)                                 # let the map arrive before the next snapshot interval opens
        run_until(35.0, '00003[5-9].npz', 100)          # 35 s: a snapshot, but no periodic save of maps.npz
        assert saved(tmp_path / 'maps.npz') == [0] * 4
        recorder.send_signal(signal.SIGINT)
        code = recorder.wait(timeout=DEADLINE_S)
        assert saved(tmp_path / 'maps.npz') == [100] * 4
        assert code == 0, (tmp_path / 'record.log').read_text()
    finally:
        if recorder.poll() is None:
            recorder.kill()
            recorder.wait()
        log.close()
        node.destroy_node()
        rclpy.shutdown(context=context)
