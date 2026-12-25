"""Heading of a robot from the direction of the walls it sees. ROS-free; used by scripts/wheel_gyro_odometry.py for depth cameras (ADR 0004).

Walls, racks and machines in a hall stand parallel or at right angles ("Manhattan world"). One straight wall in the picture is enough to measure the heading
up to quarter turns, and the gyro knows the quarter turn. That bounds the heading error, which causes most of the position error of a robot without
scan matching: 5 degrees are 0.9 m after 10 m of driving.
The direction w of the walls in the common frame is not given. Each robot learns it from its first walls, while its heading is still nearly exact, and what it
has learned contains its own drift until then. In n7_fast1 (2026-12-24) robot1 saw a wall first, 24 s after the start and 1 to 2 degrees off already; all took
over its value and the whole map was turned by 1.1 degrees. So every robot measures w itself BEFORE it uses what the others say (own), tells them this one
measurement, and all work with the same weighted mean: the drifts of seven gyros have nothing to do with each other. After that the walls only correct the
heading (Kalman filter of one number, c: true heading = odometry heading + c); w stays, it IS the direction of the map. A wall that fits neither direction
changes nothing."""
import math

import numpy as np

QUARTER = math.pi / 2
BREAK_M = 0.25                # [m] a gap between neighbouring rays ends a wall
SPLIT_M = 0.05                # [m] a point farther than this from the line splits it (two walls in a corner)
MIN_LENGTH_M = 0.8            # [m] shorter pieces (pillars, boxes, robots) say too little about a direction
MIN_POINTS = 12
MAX_ROUGH_M = 0.025           # [m] scatter about the line close by: a shelf front with pallets is no straight wall
NOISE_M2 = 0.003              # [1/m] ... and what a depth camera's noise adds at distance d: NOISE_M2 * d^2 (7 cm at 5 m)
MAX_SD = math.radians(2.5)    # a piece whose direction is known worse than this is left out
FLOOR_SD = math.radians(0.2)  # a wall in the picture is never known better: lens, mounting. Measured with the true headings of 5 runs: 0.15
UNEVEN_M = 0.02              # [m] ... nor is a front quite straight: a pallet or a post this far out at one end. Measured (2026-12-24, 19600 pieces): 1 m of
#                               rack end 0.3 to 1.9 degrees off, 1 m of a shelf front 1.1 to 1.8, a wall of 4 m 0.2 to 0.7
TOGETHER = 3                  # neighbouring rays have the same error (a stereo camera compares patches): so many of them count as one
SAME_WALL_M = 1.0             # [m] driven until the same surface counts as a new measurement; looks in between count for their share, standing still for
#                               nothing. n1_rgbd_w5 (2026-12-23): one surface 2.7 degrees off, seen in 40 pictures from nearly one place, turned the
#                               heading by 2.4 degrees. Replay of n1_rgbd_w2 to w5: worst heading 3.2 -> 2.1 deg; 1 to 4 m give the same
START_SD = math.radians(0.5)  # error of the known start heading
DRIFT_SD = math.radians(0.35)     # per sqrt(m): recorded 1 to 10 deg after 50 to 190 m (n4_rgbd_c8, c9)
DRIFT_TURN_SD = math.radians(0.35)    # per sqrt(rad) turned: scale error of the gyro
LEARN = 6                     # looks that must agree before w counts as measured
LEARN_SD = math.radians(0.8)  # ... and so well must the walls themselves be measured by then: one of 2 m, or several shorter ones from different places.
#                               Replay of 5 runs: 0.8 is better than 0.5, because the gyro drifts while a robot waits for a better wall
AGREE = math.radians(3.0)
GATE = 3.0                    # standard deviations
MAX_STEP = math.radians(8.0)  # more is not drift between two looks at a wall: refused
JOIN_SD = math.radians(1.5)   # a robot whose heading is this uncertain (after some 15 m) and that has not measured w yet uses what the others say
KEEP_LOOKS = 100              # [looks] kept while w is not known well enough
MIN_SD = math.radians(0.1)    # the heading is never known better
RELEARN = 24                  # that many refused walls in a row that agree with each other: w was learned wrongly, or the walls here stand oblique
RELEARN_STEP_M = 0.3          # [m] ... each seen from a new place, so 7 m of driving. n1_rgbd_w4 (2026-12-23): 5 s in front of ONE oblique crate were
#                               24 pictures; w went from 0.3 to -3.5 degrees and the walls then turned a right heading 3 degrees wrong


def quarter(a: float) -> float:
    """a modulo 90 degrees, from -45 to +45."""
    return math.remainder(a, QUARTER)


def walls(pts):
    """Straight walls in one scan: points (n x 2, robot frame, in the order of the rays) -> [(direction [rad], length [m], sd of the direction [rad],
    the two ends of the fitted line (2 x 2))]."""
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
        sd = math.hypot(FLOOR_SD, UNEVEN_M / length, rough * math.sqrt(12 * TOGETHER / len(p)) / length)
        if rough <= MAX_ROUGH_M + noise and sd <= MAX_SD:
            along = np.array([math.cos(angle), math.sin(angle)])
            t = q @ along
            out.append((angle, length, sd, p.mean(axis=0) + np.outer([t.min(), t.max()], along)))
    return out


class WallHeading:

    def __init__(self):
        self.w = None                                       # direction of the walls all robots work with; None until this robot has measured it itself
        self.own = None                                     # (w, sd) as this robot has measured it: what the others are told
        self.team = {}                                      # teammate -> (w, sd) as it has measured it
        self.var = START_SD ** 2                            # of the heading's correction c
        self.first = []                                     # looks while w is unknown, or refused since the last wall that fitted: (direction, sd, weight)
        self.used, self.refused, self.relearned = 0, 0, 0
        self.pieces = []                                    # the straight walls of the last scan (walls())
        self.way, self.looked, self.counted = 0.0, -math.inf, -math.inf     # [m] driven so far, at the last look, at the last counted refusal

    def moved(self, way: float, turned: float) -> None:
        """The heading's uncertainty grows with the way [m] and the angle turned [rad]."""
        self.way += abs(way)
        self.var += DRIFT_SD ** 2 * abs(way) + DRIFT_TURN_SD ** 2 * abs(turned)

    def look(self, yaw: float, pts) -> float:
        """One scan taken at the odometry heading yaw (all earlier corrections included). Returns the correction to add to the heading now [rad]."""
        total, fresh = 0.0, min(1.0, (self.way - self.looked) / SAME_WALL_M)
        self.pieces = walls(pts)
        if self.pieces:                                     # a look at nothing does not use up the first look at the next wall
            self.looked = self.way
        for angle, _, sd, _ in self.pieces:
            seen = quarter(yaw + total + angle)
            if self.w is None and self.team and self.var > JOIN_SD ** 2:
                self._agree()
            if self.w is None:
                self._learn(seen, sd, fresh, LEARN)
                continue
            miss = quarter(self.w - seen)                   # what the heading lacks
            if abs(miss) > min(GATE * math.hypot(math.sqrt(self.var), sd), MAX_STEP):
                self.refused += 1
                if self.way - self.counted >= RELEARN_STEP_M:
                    self.counted = self.way
                    self._learn(seen, sd, 1.0, RELEARN)
                continue
            self.used += 1
            self.first.clear()
            if fresh <= 0.0:
                continue
            gain = self.var / (self.var + sd ** 2 / fresh)
            total += gain * miss
            self.var = max((1 - gain) * self.var, MIN_SD ** 2)
        return total

    def tell(self, w: float, sd: float, who: str = '') -> None:
        """What a teammate has measured (its own), in this robot's odometry frame. Hearing the same again changes nothing."""
        if sd > 0.0 and math.isfinite(w) and math.isfinite(sd):
            self.team[who] = (quarter(w), sd)
            self._agree()

    @property
    def sd(self) -> float:
        """Standard deviation of the own measurement; infinite before there is one."""
        return math.inf if self.own is None else self.own[1]

    def _agree(self) -> None:
        """w: the mean of all measurements, weighted by how well each is known. All robots have heard the same, so all get the same. Left out is one that lies
        farther from the weighted median than its uncertainty explains: it learned an oblique thing."""
        heard = [q for q in (self.own, *self.team.values()) if q]
        if not heard or self.own is None and self.var <= JOIN_SD ** 2:
            return
        near = heard[0][0]
        said = sorted((quarter(w - near), sd ** -2) for w, sd in heard)
        half, middle = sum(k for _, k in said) / 2, 0.0
        for d, k in said:
            half -= k
            if half <= 0:
                middle = d
                break
        good = [(d, k) for d, k in said if abs(d - middle) <= max(GATE / math.sqrt(k), AGREE)]
        w = quarter(near + sum(d * k for d, k in good) / sum(k for _, k in good))
        if self.w is not None:
            self.var += quarter(w - self.w) ** 2            # the heading was held at the old value
        self.w = w

    def _learn(self, seen: float, sd: float, weight: float, need: int) -> None:
        """Measures w with the walls seen when enough of them agree. The heading's own error goes into it: they share it. Measured again after many refusals it
        is as uncertain as the heading is by now, so a team hardly listens to it and corrects this robot instead."""
        self.first = [*self.first[-(KEEP_LOOKS - 1):], (seen, sd, weight)]
        looks = self.first if need == LEARN else self.first[-RELEARN:]
        same = [(quarter(s - seen), k / q ** 2, 1 / q ** 2) for s, q, k in looks if abs(quarter(s - seen)) < AGREE]
        known = sum(k for _, k, _ in same)
        if len(same) >= max(need * 0.8, len(looks) / 2) and known >= LEARN_SD ** -2:
            self.relearned += self.own is not None
            w = quarter(seen + sum(d * k for d, _, k in same) / sum(k for *_, k in same))
            self.own = (w, math.sqrt(self.var + 1 / known))
            self.first = []
            if self.w is not None:
                self.w = w
            self._agree()
