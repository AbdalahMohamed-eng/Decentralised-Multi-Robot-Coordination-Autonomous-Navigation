"""Heading of a robot from the direction of the walls it sees. ROS-free; used by scripts/wheel_gyro_odometry.py for depth cameras (ADR 0004).

Walls, racks and machines in a hall stand parallel or at right angles ("Manhattan world"). One straight wall in the picture is enough to measure the heading
up to quarter turns, and the gyro knows the quarter turn. That bounds the heading error, which causes most of the position error of a robot without
scan matching: 5 degrees are 0.9 m after 10 m of driving.
The direction of the walls in the common frame is not given; it is learned from the first walls, while the heading is still exact. State of the Kalman
filter: correction c (true heading = odometry heading + c) and wall direction w (0 to 90 degrees). A wall that fits neither direction changes nothing.
A robot that sees its first wall late learns its own drift as the wall direction (offline replay of n4_rgbd_c8: robot1 after 247 s, 4 degrees). So the
robots tell each other w and how well they know it, and a robot takes over a clearly better value (tell)."""
import math
from collections import deque

import numpy as np

QUARTER = math.pi / 2
BREAK_M = 0.25                # [m] a gap between neighbouring rays ends a wall
SPLIT_M = 0.05                # [m] a point farther than this from the line splits it (two walls in a corner)
MIN_LENGTH_M = 0.8            # [m] shorter pieces (pillars, boxes, robots) say too little about a direction
MIN_POINTS = 12
MAX_ROUGH_M = 0.025           # [m] scatter about the line close by: a shelf front with pallets is no straight wall
NOISE_M2 = 0.003              # [1/m] ... and what a depth camera's noise adds at distance d: NOISE_M2 * d^2 (7 cm at 5 m)
MAX_SD = math.radians(1.5)    # a piece whose direction is known worse than this is left out
FLOOR_SD = math.radians(0.7)  # PROVISIONAL a wall in the picture is never known better: lens, mounting, a rack not quite straight
SAME_WALL_M = 1.0             # [m] driven until the same surface counts as a new measurement; looks in between count for their share, standing still for
#                               nothing. n1_rgbd_w5 (2026-12-23): one surface 2.7 degrees off, seen in 40 pictures from nearly one place, turned the
#                               heading by 2.4 degrees. Replay of n1_rgbd_w2 to w5: worst heading 3.2 -> 2.1 deg; 1 to 4 m give the same
START_SD = math.radians(0.5)  # error of the known start heading
DRIFT_SD = math.radians(0.35)     # per sqrt(m): recorded 1 to 10 deg after 50 to 190 m (n4_rgbd_c8, c9)
DRIFT_TURN_SD = math.radians(0.35)    # per sqrt(rad) turned: scale error of the gyro
BETTER = 0.7                  # a teammate's w is taken over when its standard deviation is below this share of the own one
AGREE_SHARE = 0.05            # of the way to the team's mean, per message (1 a second from every robot): after some seconds all hold the same w
HEARD_LOOKS = 300             # own messages heard until a silent teammate's value no longer counts
LEARN = 6                     # walls that must agree before w counts as known
AGREE = math.radians(3.0)
GATE = 3.0                    # standard deviations
MAX_STEP = math.radians(8.0)  # more is not drift between two looks at a wall: refused
RELEARN = 24                  # that many refused walls in a row that agree with each other: w was learned wrongly, or the walls here stand oblique
RELEARN_STEP_M = 0.3          # [m] ... each seen from a new place, so 7 m of driving. n1_rgbd_w4 (2026-12-23): 5 s in front of ONE oblique crate were
#                               24 pictures; w went from 0.3 to -3.5 degrees and the walls then turned a right heading 3 degrees wrong


def quarter(a: float) -> float:
    """a modulo 90 degrees, from -45 to +45."""
    return math.remainder(a, QUARTER)


def walls(pts):
    """Straight walls in one scan: points (n x 2, robot frame, in the order of the rays) -> [(direction [rad], length [m], sd of the direction [rad])]."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) < MIN_POINTS:
        return []
    cut = np.flatnonzero(np.hypot(*np.diff(pts, axis=0).T) > BREAK_M) + 1
    todo, out = [p for p in np.split(pts, cut) if len(p) >= MIN_POINTS], []
    while todo:
        p = todo.pop()
        chord = p[-1] - p[0]
        length = math.hypot(*chord)
        if length < MIN_LENGTH_M:
            continue
        off = np.abs((p - p[0]) @ np.array([-chord[1], chord[0]])) / length
        k = int(off.argmax())
        noise = NOISE_M2 * float((p ** 2).sum(axis=1).mean())
        if off[k] > SPLIT_M + 3 * noise and MIN_POINTS <= k <= len(p) - MIN_POINTS:
            todo += [p[:k], p[k:]]
            continue
        q = p - p.mean(axis=0)
        angle = 0.5 * math.atan2(2 * (q[:, 0] * q[:, 1]).sum(), (q[:, 0] ** 2 - q[:, 1] ** 2).sum())
        rough = float(np.std(q @ np.array([-math.sin(angle), math.cos(angle)])))
        sd = math.hypot(FLOOR_SD, rough * math.sqrt(12 / len(p)) / length)
        if rough <= MAX_ROUGH_M + noise and sd <= MAX_SD:
            out.append((angle, length, sd))
    return out


class WallHeading:

    def __init__(self):
        self.w = None                                       # direction of the walls, None until learned
        self.p = np.diag([START_SD ** 2, 0.0])              # covariance of (c, w)
        self.first = deque(maxlen=RELEARN)                  # directions seen while w is unknown, or refused since the last wall that fitted
        self.used, self.refused, self.relearned = 0, 0, 0
        self.team, self.heard = {}, 0                       # teammate -> (w, sd, when heard)
        self.way, self.looked, self.counted = 0.0, -math.inf, -math.inf     # [m] driven so far, at the last look, at the last counted refusal

    def moved(self, way: float, turned: float) -> None:
        """The heading's uncertainty grows with the way [m] and the angle turned [rad]."""
        self.way += abs(way)
        self.p[0, 0] += DRIFT_SD ** 2 * abs(way) + DRIFT_TURN_SD ** 2 * abs(turned)

    def look(self, yaw: float, pts) -> float:
        """One scan taken at the odometry heading yaw (all earlier corrections included). Returns the correction to add to the heading now [rad]."""
        total, fresh = 0.0, min(1.0, (self.way - self.looked) / SAME_WALL_M)
        self.looked = self.way
        for angle, _, sd in walls(pts):
            seen = quarter(yaw + total + angle)
            if self.w is None:
                self._learn(seen, sd, LEARN)
                continue
            miss = quarter(self.w - seen)                   # what the heading lacks
            h = np.array([-1.0, 1.0])                       # d miss / d (c, w)
            s = float(h @ self.p @ h) + sd ** 2
            if abs(miss) > min(GATE * math.sqrt(s), MAX_STEP):
                self.refused += 1
                if self.way - self.counted >= RELEARN_STEP_M:
                    self.counted = self.way
                    self._learn(seen, sd, RELEARN)
                continue
            self.used += 1
            self.first.clear()
            if fresh <= 0.0:
                continue
            gain = self.p @ h / (float(h @ self.p @ h) + sd ** 2 / fresh)
            total -= gain[0] * miss
            self.w = quarter(self.w - gain[1] * miss)
            self.p = self.p - np.outer(gain, h @ self.p)
            self.p[0, 0] = max(self.p[0, 0], math.radians(0.1) ** 2)
        return total

    def tell(self, w: float, sd: float, who: str = '') -> None:
        """A teammate's wall direction in this robot's odometry frame. A clearly better one is taken over. Otherwise w moves a little to the mean of the team,
        weighted by how well each robot knows its own; the own uncertainty stays, because the same messages come again and again. Without that
        every robot kept a value of its own once all were equally sure: in n7_pictures_front5 (2026-12-23) from -0.8 to 1.1 degrees, for the whole run,
        and the merged map had double walls 0.3 m apart."""
        if not (sd > 0.0 and math.isfinite(w)):
            return
        self.heard += 1
        self.team[who] = (w, sd, self.heard)
        if self.w is None or sd < BETTER * self.sd:
            self.w = quarter(w)
            self.p = np.diag([self.p[0, 0], sd ** 2])
            return
        # left out: one that knows clearly less (it takes over a better value itself, as above), and one that is farther off than both can be wrong
        others = [(d, s ** -2) for d, s in ((quarter(v - self.w), s) for v, s, at in self.team.values() if self.heard - at <= HEARD_LOOKS)
                  if BETTER * s <= self.sd and abs(d) <= max(GATE * math.hypot(s, self.sd), AGREE)]
        mean = sum(d * k for d, k in others) / (sum(k for _, k in others) + self.sd ** -2)
        self.w = quarter(self.w + AGREE_SHARE * mean)

    @property
    def sd(self) -> float:
        """Standard deviation of w; infinite before anything is known."""
        return math.inf if self.w is None else math.sqrt(self.p[1, 1])

    def _learn(self, seen: float, sd: float, need: int) -> None:
        """Takes w from the walls seen when enough of them agree. Learned again, w is as uncertain as the heading is now, so the heading is held
        from here on and a teammate that knows better corrects it."""
        self.first.append(seen)
        same = [quarter(s - seen) for s in self.first if abs(quarter(s - seen)) < AGREE]
        if len(same) >= max(need * 0.8, len(self.first) / 2):
            self.relearned += self.w is not None
            self.first.clear()
            self.w = quarter(seen + sum(same) / len(same))
            var = self.p[0, 0]                              # w was measured with the heading: they share its error
            self.p = np.array([[var, var], [var, var + sd ** 2 / 2]])
