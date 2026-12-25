"""Place of a robot from its distance to walls that it or a teammate has seen before. ROS-free; used by scripts/wheel_gyro_odometry.py for depth cameras.

wallheading.py corrects the direction, but nothing corrected the place: it is the sum of all wheel turns. In n7_pictures_real1, real2 and ware1 (2026-12-24) the
error grew from 0.03 m to 0.3 to 0.4 m, and the merged map got double walls.

Walls run in two directions at right angles. The first look at a wall stores it, with the robot's own uncertainty at that moment; every later look measures the
robot's place at right angles to the wall. Along the wall nothing is known, that needs one of the other direction. All robots start at known places, so their
walls are in one frame and they can use each other's. State: the place, a Kalman filter with a 2 x 2 covariance.
The error of a stored wall never shrinks: this keeps the map as it was at the beginning, when the places were still exact, instead of proving it right
with itself."""
import math
from dataclasses import dataclass, replace

import numpy as np

START_SD = 0.03               # [m] error of the start place
DRIFT_SD = 0.022              # [m per sqrt(m)] recorded: 0.1 to 0.4 m after 100 to 250 m
LOOK_SD = 0.03                # [m] offset of a wall in one scan; measured with the true places of n7_pictures_real1 and ware1: 0.02 to 0.035
RANGE_SD = 0.01               # share of the distance: calibration of the camera
GATE = 3.0                    # standard deviations
MAX_MISS_M = 0.45             # farther off it is another wall (an aisle is wider, a shelf deeper)
OTHER_M = 0.25                # stored walls closer together than this are the same one, stored by several robots
MIN_LENGTH_M = 1.0            # shorter pieces are boxes, which look alike and may be moved
OBLIQUE = 0.09                # [tan] 5 degrees beside both directions of the walls: not used
NEW_M = 0.20                  # a wall is stored as new only when no known one of the same side is this close
SAME_WALL_M = 1.0             # [m] driven until the same wall counts as a new measurement (as wallheading.SAME_WALL_M)
MIN_FRESH = 0.05              # share of it below which a look says nothing new: a robot that stands still learns nothing
MARGIN_M = 0.3                # the seen piece must overlap the stored one after both are made longer by this
MIN_OVERLAP_M = 0.5
MAX_STEP_M = 0.05             # correction per scan: the driving controller must not see a jump
MAX_WALLS = 400


@dataclass
class Wall:
    """ends: 2 x 2, common frame. (A wall kept as a number x would be wrong at its far end as soon as the direction of the walls is corrected: 0.3 degrees are
    0.13 m after 25 m.) front: unit vector to the side it was seen from. who: the teammate that stored it; '': this robot."""
    ends: np.ndarray
    front: np.ndarray
    sd: float
    who: str = ''

    def line(self, into) -> tuple:
        """In the frame of the walls: axis (0: a line x = const, 1: y = const), side it is seen from (-1, +1), the constant, from where to where it reaches."""
        q, front = self.ends @ into.T, into @ self.front
        axis = int(np.argmax(np.abs(front)))
        along = q[:, 1 - axis]
        return axis, 1 if front[axis] > 0 else -1, float(q[:, axis].mean()), float(along.min()), float(along.max())


def _wall(into, axis, side, at, a, b, sd) -> Wall:
    q, front = np.zeros((2, 2)), np.zeros(2)
    q[:, axis], q[:, 1 - axis], front[axis] = at, (a, b), side
    return Wall(q @ into, front @ into, sd)


class WallPlace:

    def __init__(self):
        self.walls = []
        self.p = np.eye(2) * START_SD ** 2                  # covariance of the place, common frame
        self.way, self.counted = 0.0, {}                    # [m]; id of a wall -> way at its last measurement
        self.used, self.refused, self.owed = 0, 0, np.zeros(2)

    def moved(self, way: float) -> None:
        self.way += abs(way)
        self.p += np.eye(2) * DRIFT_SD ** 2 * abs(way) / 2

    def look(self, place, yaw: float, w: float, pieces) -> tuple:
        """One scan. place, yaw: of the robot in the common frame, all earlier corrections included; w: direction of the walls in that frame, quarter turns do
        not matter; pieces: ends (2 x 2) of the straight walls in the robot frame. Returns the correction to add to the place now (x, y) [m]."""
        c, s = math.cos(w), math.sin(w)
        into = np.array([[c, s], [-s, c]])                  # common frame -> frame of the walls
        cy, sy = math.cos(yaw), math.sin(yaw)
        turn = into @ np.array([[cy, -sy], [sy, cy]])
        here = np.asarray(place, float) + self.owed         # what is still owed counts as done
        seen, known = [], [k.line(into) for k in self.walls]
        for piece in pieces:
            q = np.asarray(piece, float) @ turn.T
            d = np.abs(q[1] - q[0])
            axis = int(d[1] < d[0])                         # changes little in x: a wall at x = const
            if d[1 - axis] < MIN_LENGTH_M or d[axis] > OBLIQUE * d[1 - axis]:
                continue
            seen.append((axis, float(q[:, axis].mean()), q[:, 1 - axis]))
        for axis, off, along in sorted(seen, key=lambda k: -float(np.ptp(k[2]))):
            across, side = into[axis], 1 if off < 0 else -1
            p = into @ here
            at, a, b = p[axis] + off, float(along.min() + p[1 - axis]), float(along.max() + p[1 - axis])
            noise, var = LOOK_SD ** 2 + (RANGE_SD * off) ** 2, float(across @ self.p @ across)
            i, miss = self._which(known, axis, side, at, a, b)
            if i is None:
                if miss is None and self._is_new(known, axis, side, at, a, b) and len(self.walls) < MAX_WALLS:
                    self.walls.append(_wall(into, axis, side, at, a, b, math.sqrt(var + noise)))
                    known.append((axis, side, at, a, b))
                continue
            wall, (_, _, there, low, high) = self.walls[i], known[i]
            if abs(miss) > GATE * math.sqrt(var + noise + wall.sd ** 2):
                self.refused += 1
                continue
            if not wall.who and (a < low or b > high):
                low, high = min(a, low), max(b, high)
                wall.ends, known[i] = _wall(into, axis, side, there, low, high, wall.sd).ends, (axis, side, there, low, high)
            key = id(wall) if not wall.who else (wall.who, round(there / OTHER_M), axis, side)
            fresh = min(1.0, (self.way - self.counted.get(key, -math.inf)) / SAME_WALL_M)
            if fresh <= MIN_FRESH:
                continue
            self.counted[key] = self.way
            gain = self.p @ across / (var + (noise + wall.sd ** 2) / fresh)
            self.owed, here = self.owed + gain * miss, here + gain * miss
            self.p -= np.outer(gain, across @ self.p)
            self.used += 1
        step = self.owed * min(1.0, MAX_STEP_M / max(1e-9, float(np.hypot(*self.owed))))
        self.owed = self.owed - step
        return float(step[0]), float(step[1])

    def own(self) -> list:
        """The walls this robot has stored itself, for its teammates."""
        return [w for w in self.walls if not w.who]

    def tell(self, who: str, walls) -> None:
        """All walls that a teammate has stored itself; they replace what it said before."""
        self.walls = [w for w in self.walls if w.who != who] + [replace(w, who=who) for w in walls]

    def to_rows(self) -> list:
        """The own walls as numbers, for a message: x1, y1, x2, y2, front x, front y, standard deviation."""
        return [[round(float(v), 3) for v in (*w.ends.reshape(-1), *w.front, w.sd)] for w in self.own()]

    def from_rows(self, who: str, rows) -> None:
        """What a teammate's to_rows() said. ValueError when it is no list of walls; nothing is changed then."""
        new = []
        for q in rows:
            v = np.array(q, float)
            if v.shape != (7,) or not np.isfinite(v).all() or v[6] <= 0 or not 0.9 < math.hypot(v[4], v[5]) < 1.1:
                raise ValueError(f'not a wall: {q}')
            new.append(Wall(v[:4].reshape(2, 2), v[4:6], float(v[6])))
        self.tell(who, new[:MAX_WALLS])

    def _which(self, known, axis, side, at, a, b):
        """(number of the stored wall this is, how much the robot must move so that it fits); (None, None): a new wall; (None, 0): not clear."""
        near = []
        for i, (k_axis, k_side, there, low, high) in enumerate(known):
            if k_axis != axis or k_side != side or abs(there - at) > MAX_MISS_M:
                continue
            if min(b, high + MARGIN_M) - max(a, low - MARGIN_M) >= MIN_OVERLAP_M:
                near.append((abs(there - at), there - at, i))
        if not near:
            return None, None
        best = min(near)
        same = [q for q in near if abs(q[1] - best[1]) < OTHER_M]                   # what others stored of the same wall
        if any(q[0] - best[0] < OTHER_M and q not in same for q in near):
            return None, 0
        _, miss, i = min(same, key=lambda q: self.walls[q[2]].sd)                   # the one known best, not the one that flatters
        return i, miss

    @staticmethod
    def _is_new(known, axis, side, at, a, b) -> bool:
        return not any(k[0] == axis and k[1] == side and abs(k[2] - at) < NEW_M and min(k[4], b) > max(k[3], a) for k in known)
