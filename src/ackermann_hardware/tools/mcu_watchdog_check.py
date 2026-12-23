#!/usr/bin/env python3
"""Does the motor controller stop the wheels by itself when the computer goes silent? Bench check on ONE robot.

    PUT THE ROBOT ON A STAND, WHEELS OFF THE GROUND. Keep the battery switch within reach. Stop ros2_control first.
    python3 mcu_watchdog_check.py /dev/ttyUSB0 --wheels-off-ground [--baud 115200] [--speed 3.0] [--limit 0.5]

What it does: (1) listens and measures the packet rate, (2) turns both wheels slowly for 2 s, (3) sends NOTHING and watches the encoders,
(4) sends zero speed, whatever happened. Exit status 0: the wheels stopped by themselves within --limit s. 1: they did not. 2: no answer possible.
A pass covers a silent computer or a pulled cable. It says nothing about a hanging motor controller and does not replace an emergency stop.
Protocol: src/include/ackermann_hardware/serial_comms.hpp (36-byte packets with encoder ticks; "<left> <right>\\n" in rad/s)."""
import argparse
import os
import select
import struct
import sys
import termios
import time

PACKET, HEADER = 36, b'\xaa\x55'
SEND_PERIOD_S = 0.05     # commands at 20 Hz while the wheels are to turn
TURN_S = 2.0
WATCH_S = 5.0            # silence is watched this long at most
STILL_S = 0.3            # no tick for this long = standing
MAX_SPEED = 5.0          # [rad/s] refused above: about 0.16 m/s at a wheel radius of 0.0325 m
BAUDS = {b: getattr(termios, f'B{b}') for b in (9600, 19200, 38400, 57600, 115200, 230400)}


def take_packets(buf: bytearray) -> list:
    """(left ticks, right ticks) of every valid packet at the front of buf; used and broken bytes are removed."""
    out = []
    while True:
        i = buf.find(HEADER)
        if i < 0:
            del buf[:max(0, len(buf) - 1)]
            return out
        del buf[:i]
        if len(buf) < PACKET:
            return out
        if sum(buf[:PACKET - 1]) & 0xFF == buf[PACKET - 1]:
            out.append(struct.unpack_from('<ii', buf, 2))
            del buf[:PACKET]
        else:
            del buf[:1]


class Link:
    def __init__(self, device: str, baud: int):
        self.fd, self.buf, self.log = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK), bytearray(), []
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = BAUDS[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW, a)

    def send(self, speed: float) -> None:
        os.write(self.fd, f'{speed:.2f} {speed:.2f}\n'.encode())

    def listen(self, seconds: float) -> None:
        """Adds (time, left, right) of every packet to log."""
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            if select.select([self.fd], [], [], left)[0]:
                self.buf += os.read(self.fd, 4096)
                self.log += [(time.monotonic(), *p) for p in take_packets(self.buf)]


def last_motion(log: list, since: float) -> float:
    """Time of the last packet after `since` whose ticks differ from the packet before; `since` if there is none."""
    t = since
    for a, b in zip(log, log[1:], strict=False):
        if b[0] > since and b[1:] != a[1:]:
            t = b[0]
    return t


def check(link: Link, speed: float, limit: float) -> tuple:
    """(exit status, text). Always ends with zero speed commands."""
    try:
        link.listen(1.0)
        if len(link.log) < 5:
            return 2, 'no valid packets from the motor controller: device, baud rate, power? Nothing was driven.'
        gaps = sorted(b[0] - a[0] for a, b in zip(link.log, link.log[1:], strict=False))
        rate = (len(link.log) - 1) / (link.log[-1][0] - link.log[0][0])
        text = (f'packets: {rate:.0f} per s, longest gap {1000 * gaps[-1]:.0f} ms -> hardware.yaml timeout_ms: '
                f'{max(50, round(5000 / rate))} (5 packet periods; now 1000)\n')
        t0, start = time.monotonic(), link.log[-1][1:]
        while time.monotonic() - t0 < TURN_S:
            link.send(speed)
            link.listen(SEND_PERIOD_S)
        silent = time.monotonic()
        if any(a == b for a, b in zip(start, link.log[-1][1:], strict=True)):
            return 2, text + 'a wheel did not turn (or its encoder does not count): no statement possible.'
        while time.monotonic() - silent < WATCH_S:
            link.listen(0.05)
            now = time.monotonic()
            if link.log[-1][0] < silent or now - link.log[-1][0] > 1.0:
                if now - silent > 1.0:
                    return 2, text + 'the packets stopped when the commands stopped: the encoders cannot be watched. Look at the wheels.'
            elif now - max(silent, last_motion(link.log, silent)) > STILL_S:
                took = last_motion(link.log, silent) - silent
                ok = took <= limit
                return (0 if ok else 1), text + (f'{"PASS" if ok else "FAIL"}: the wheels stood still {took:.2f} s after the last command '
                                                 f'(limit {limit} s)')
        return 1, text + f'FAIL: the wheels still turned {WATCH_S:.0f} s after the last command. DO NOT DRIVE THIS ROBOT ON THE GROUND.'
    finally:
        for _ in range(10):
            link.send(0.0)
            link.listen(SEND_PERIOD_S)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('device')
    p.add_argument('--wheels-off-ground', action='store_true', help='required: you have checked it')
    p.add_argument('--baud', type=int, choices=sorted(BAUDS), default=115200)
    p.add_argument('--speed', type=float, default=3.0, help='[rad/s] wheel speed of the check')
    p.add_argument('--limit', type=float, default=0.5, help='[s] allowed time to stand still')
    a = p.parse_args()
    if not a.wheels_off_ground:
        sys.stderr.write('refused: put the robot on a stand and add --wheels-off-ground\n')
        return 2
    if not 0.0 < a.speed <= MAX_SPEED:
        sys.stderr.write(f'refused: --speed must be above 0 and at most {MAX_SPEED} rad/s\n')
        return 2
    code, text = check(Link(a.device, a.baud), a.speed, a.limit)
    sys.stdout.write(text + '\n')
    return code


if __name__ == '__main__':
    sys.exit(main())
