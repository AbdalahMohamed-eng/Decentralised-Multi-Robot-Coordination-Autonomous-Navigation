"""Text protocol between a small board that reads the ultrasonic sensors and scripts/ultrasonic_serial.py. ROS-free.

One line per measurement, 115200 baud, ASCII:   $US,<seq>,<index>,<mm>,<age_ms>*<hh>\\n
  seq     0..255, one more with every line, so that a board that repeats old data is noticed
  index   0..7, the order of `sensors` in langrobot_bringup/config/ultrasonic.yaml
  mm      distance in mm;  -1 = measured, no echo (nothing in range);  -2 = the sensor does not answer
  age_ms  time from the measurement to the sending of the line
  hh      two hex digits: XOR of all characters between $ and *
-1 and -2 must not be mixed up: a broken sensor reported as 'nothing there' lets the robot drive into things. (HC-SR04 type: the echo line
goes high and stays high until its time-out = no echo; it never goes high = not connected.)

Firing plan: SLOTS. One sensor after the other needs 8 x 30 ms = 240 ms for a round, too close to the supervisor's stale_timeout of 0.3 s. A
front and a rear sensor do not hear each other, so they fire together: 5 slots, 150 ms. ultrasonic.yaml assumes 67 ms (`latency` 0.15 s):
measure the real delay and raise `latency` before driving."""
import math
from dataclasses import dataclass

NAMES = ['front', 'front_left', 'front_right', 'rear', 'rear_left', 'rear_right', 'rear_outer_left', 'rear_outer_right']
SLOTS = [(0, 3), (1, 7), (2, 6), (0, 4), (1, 5)]     # indices fired together; 30 ms per slot (2.5 m and back: 15 ms, then the echoes die)
NO_ECHO, BROKEN = -1, -2
MAX_AGE_MS = 200
MAX_LINE = 64


@dataclass(frozen=True)
class Reading:
    seq: int
    index: int
    range_m: float          # inf: nothing in range; nan: the sensor does not answer
    age_s: float


def node_params(s: list) -> dict:
    """Parameters of ultrasonic_serial.py from the list `sensors` of ultrasonic.yaml."""
    return {'names': [x['name'] for x in s], **{k: [float(x[k]) for x in s] for k in ('fov', 'min_range', 'max_range')}}


def checksum(body: str) -> int:
    x = 0
    for c in body.encode('ascii', 'replace'):
        x ^= c
    return x


def encode(seq: int, index: int, mm: int, age_ms: int) -> str:
    """What the board sends (used by the tests; the reference for the firmware)."""
    body = f'US,{seq % 256},{index},{mm},{age_ms}'
    return f'${body}*{checksum(body):02X}\n'


def parse(line: str):
    """Reading, or None for anything that is not a complete, plausible line."""
    line = line.strip()
    if len(line) > MAX_LINE or not line.startswith('$US,') or line[-3:-2] != '*':
        return None
    body = line[1:-3]
    try:
        if int(line[-2:], 16) != checksum(body):
            return None
        seq, index, mm, age = (int(v) for v in body.split(',')[1:])
    except ValueError:
        return None
    if not (0 <= seq < 256 and 0 <= index < len(NAMES) and BROKEN <= mm <= 10000 and 0 <= age <= MAX_AGE_MS):
        return None
    return Reading(seq, index, math.nan if mm == BROKEN else math.inf if mm == NO_ECHO else mm / 1000.0, age / 1000.0)


class Stream:
    """Bytes from the port -> readings. Refuses a line with the seq of the line before (a board that hangs in its send loop)."""

    def __init__(self):
        self.rest, self.seq, self.bad, self.repeated, self.lost = b'', None, 0, 0, 0

    def feed(self, data: bytes) -> list:
        *lines, self.rest = (self.rest + data).split(b'\n')
        self.rest = self.rest[-MAX_LINE:]
        out = []
        for raw in lines:
            r = parse(raw.decode('ascii', 'replace'))
            if r is None:
                self.bad += bool(raw.strip())
            elif r.seq == self.seq:
                self.repeated += 1
            else:
                self.lost += 0 if self.seq is None else (r.seq - self.seq - 1) % 256
                self.seq = r.seq
                out.append(r)
        return out
