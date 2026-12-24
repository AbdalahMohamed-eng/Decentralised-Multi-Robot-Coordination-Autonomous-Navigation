"""Does the scan change the way the robot says it has moved? ROS-free (scripts/explorer.py asks while it drives).

Run n7_rel_r11 2026-12-22: robot1 stood against an obstacle and its wheels went on turning. The odometry turned the position estimate by
104 deg and moved it by 1.4 m, and nothing noticed. Replayed on five recorded runs (scans cast in the true maps, about 7000 checks): the
mismatch was 1.7 to 2.1 m while the wheels were slipping and at most 0.36 m in normal driving."""
import math

import numpy as np

WINDOW_S = 1.5          # [s] the two scans compared are this far apart
MIN_MOTION_M = 0.15     # [m] claimed motion (turning counts TURN_M per rad); below it there is nothing to compare
TURN_M = 0.3
MISMATCH_M = 0.6        # PROVISIONAL [m] median mismatch that means slipping (see above)
IN_A_ROW = 2            # checks in a row above it
MIN_BEAMS = 30          # fewer beams seen in both scans: no statement (a narrow camera after a sharp turn)


def mismatch(ranges0, pose0, ranges1, pose1, angle_min, angle_inc, lidar=(0.0, 0.0, 0.0)) -> float:
    """Median distance [m] between what scan 1 shows and what scan 0 predicts for it, given the robot poses (x, y, yaw) that go with
    them. lidar: sensor pose in the robot frame. 0.0 when too few beams overlap."""
    def sensor(p):
        c, s = math.cos(p[2]), math.sin(p[2])
        return p[0] + c * lidar[0] - s * lidar[1], p[1] + s * lidar[0] + c * lidar[1], p[2] + lidar[2]
    r0, r1 = np.asarray(ranges0, float), np.asarray(ranges1, float)
    (x0, y0, a0), (x1, y1, a1) = sensor(pose0), sensor(pose1)
    ok = np.isfinite(r0) & (r0 > 0.0)
    ang = a0 + angle_min + angle_inc * np.flatnonzero(ok)
    dx, dy = x0 + r0[ok] * np.cos(ang) - x1, y0 + r0[ok] * np.sin(ang) - y1
    turn = (np.arctan2(dy, dx) - a1 - angle_min) % (2 * math.pi)
    k = np.rint(turn / angle_inc).astype(int)
    if r1.size * angle_inc > 2 * math.pi - 2 * angle_inc:
        k %= r1.size                                    # all round
    seen = k < r1.size
    k, d = k[seen], np.hypot(dx, dy)[seen]
    near = np.stack([np.abs(r1[np.clip(k + j, 0, r1.size - 1)] - d) for j in (-1, 0, 1)]) if k.size else np.empty((3, 0))
    e = near.min(axis=0) if k.size else np.empty(0)
    e = e[np.isfinite(e)]
    return float(np.median(e)) if e.size >= MIN_BEAMS else 0.0


class PoseTrack:
    """Where the robot was at the moment of a scan. Positions and scans both come 5 times a second, but not at the same time. Compared as they came,
    the mismatch of a robot that does not slip reached 0.73 m in curves, with the position at the moment of the scan 0.29 m (tools hall_test 2026-12-23,
    one camera robot, 220 s, messages 0.14 s late in the middle). Whether this caused the false alarm of n7_rgbd_wedge_w4 at 293 s is not known."""

    def __init__(self, keep_s: float = 3.0):
        self.keep, self.poses = keep_s, []

    def add(self, t: float, pose) -> None:
        if self.poses and t <= self.poses[-1][0]:
            if t > self.poses[-1][0] - 1.0:
                return                                          # the same transform once more
            self.poses = []                                     # the clock was set back
        self.poses = [p for p in self.poses if t - p[0] <= self.keep] + [(t, pose)]

    def at(self, t: float):
        """(x, y, yaw) at time t between two positions, or None: outside of them, or a gap of more than 1 s."""
        for (ta, a), (tb, b) in zip(self.poses, self.poses[1:]):              # noqa: B905 (neighbours)
            if ta <= t <= tb and tb - ta <= 1.0:
                f = (t - ta) / (tb - ta)
                turn = math.remainder(b[2] - a[2], 2 * math.pi)
                return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * turn
        return None


class SlipWatch:
    """Feed it (time, pose, scan) while driving; True: the wheels turn but the robot does not go where the pose says."""

    def __init__(self, lidar=(0.0, 0.0, 0.0)):
        self.lidar = lidar
        self.reset()

    def reset(self) -> None:
        self.past, self.bad, self.last = [], 0, 0.0

    def step(self, t, pose, ranges, angle_min, angle_inc) -> bool:
        self.past = [p for p in self.past if t - p[0] <= 2 * WINDOW_S]
        old = [p for p in self.past if t - p[0] >= WINDOW_S - 1e-6]
        self.past.append((t, pose, np.asarray(ranges, float)))
        if not old:
            return False
        _, p0, r0 = old[-1]
        turn = abs((pose[2] - p0[2] + math.pi) % (2 * math.pi) - math.pi)
        if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) + TURN_M * turn < MIN_MOTION_M or r0.size != len(ranges):
            self.bad = 0
            return False
        self.last = mismatch(r0, p0, ranges, pose, angle_min, angle_inc, self.lidar)
        self.bad = self.bad + 1 if self.last > MISMATCH_M else 0
        return self.bad >= IN_A_ROW
