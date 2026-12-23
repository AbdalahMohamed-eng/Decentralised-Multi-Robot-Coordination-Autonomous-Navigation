"""tools/mcu_watchdog_check.py against a simulated motor controller on a pseudo terminal. Not a test of a real one."""
import os
import pty
import struct
import subprocess
import sys
import threading
import time
import tty

import pytest

TOOL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools', 'mcu_watchdog_check.py')


class FakeMcu(threading.Thread):
    """50 packets per s; the wheels follow the last command. watchdog_s: stops them after so long without one (None: never)."""

    def __init__(self, watchdog_s, talks=True, right_wheel=True):
        super().__init__(daemon=True)
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        tty.setraw(self.master)
        os.set_blocking(self.master, False)
        self.path, self.slave = os.ttyname(slave), slave
        self.watchdog_s, self.talks, self.right_wheel, self.speed, self.run_on, self.top = watchdog_s, talks, right_wheel, 0.0, True, 0.0

    def run(self):
        ticks, last, text, k = 0.0, time.monotonic(), b'', 0
        while self.run_on:
            try:
                text += os.read(self.master, 4096)
            except BlockingIOError:
                pass
            *lines, text = text.split(b'\n')
            if lines:
                self.speed, last = float(lines[-1].split()[0]), time.monotonic()
                self.top = max(self.top, self.speed)
            if self.watchdog_s is not None and time.monotonic() - last > self.watchdog_s:
                self.speed = 0.0
            ticks += self.speed * 4.0
            k += 1
            if self.talks:
                p = b'\xaa\x55' + struct.pack('<ii6fB', int(ticks), int(ticks) if self.right_wheel else 0, *[0.1] * 6, 0)
                noise = b'\xaa\x55\x01' if k % 7 == 0 else b''
                os.write(self.master, noise + p + bytes([sum(p) & 0xFF]))
            time.sleep(0.02)


def run(mcu, *args):
    mcu.start()
    r = subprocess.run([sys.executable, TOOL, mcu.path, *args], capture_output=True, text=True, timeout=30)
    time.sleep(0.1)
    mcu.run_on = False
    return r


@pytest.mark.parametrize('watchdog, code, word', [(0.2, 0, 'PASS'), (1.5, 1, 'FAIL'), (None, 1, 'DO NOT DRIVE')])
def test_verdict_and_the_wheels_stand_still_afterwards(watchdog, code, word):
    mcu = FakeMcu(watchdog)
    r = run(mcu, '--wheels-off-ground')
    assert r.returncode == code and word in r.stdout, r.stdout + r.stderr
    assert 'timeout_ms' in r.stdout and mcu.top == 3.0 and mcu.speed == 0.0


def test_no_verdict_without_packets_or_with_a_dead_wheel():
    mcu = FakeMcu(0.2, talks=False)
    r = run(mcu, '--wheels-off-ground')
    assert r.returncode == 2 and 'Nothing was driven' in r.stdout and mcu.top == 0.0
    r = run(FakeMcu(0.2, right_wheel=False), '--wheels-off-ground')
    assert r.returncode == 2 and 'did not turn' in r.stdout


def test_refused_on_the_ground_or_too_fast():
    for args in ((), ('--wheels-off-ground', '--speed', '20')):
        mcu = FakeMcu(0.2)
        assert run(mcu, *args).returncode == 2 and mcu.top == 0.0
