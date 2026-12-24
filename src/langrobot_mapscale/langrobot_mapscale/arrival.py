"""Arriving at a goal: a finish line instead of a point. Pure logic, no ROS (used by scripts/explorer.py).

The path follower (Regulated Pure Pursuit) steers at a point 0.6 m ahead on the path. On the last 0.6 m that point IS the goal,
so the robot takes the shortest way to the goal and the end heading of the path is lost. A 360 degree LiDAR does not care. A
forward camera (87 degrees) does: in Gazebo run n1_rgbd_w1 (2026-12-23) the heading at the goal was up to 75 degrees wrong, the
camera missed what it was sent to see, and the same place was offered again. And a robot that misses the goal by more than the
0.25 m tolerance circles around it, because the goal lies inside its turning circle (153 s and 112 s in the same run).

run_out():  straight piece behind the goal along its heading: the point ahead stays on the final line.
Arrival:    the goal is reached when its line is crossed near it; or when the robot came near and moves away again (it cannot
            come nearer without a full circle); and a drive much longer than its path is given up."""
import math

RUN_OUT_M = 0.6           # [m] the follower's lookahead_dist
STEP_M = 0.05
MATE_CLEAR_M = 0.9        # [m] no run-out toward a teammate: guard stop distance 0.65 m plus the distance covered in one pose update
SIDE_M = 0.4              # [m] the finish line reaches this far to both sides of the goal
EARLY_M = 0.1             # [m] crossing counts from here: pose at 5 Hz and 0.45 m/s = 0.09 m between two poses
NEAR_M = 0.5              # [m] nearer than the turning radius (0.60 m): missed, but as near as this robot gets
LEAVING_M = 0.15          # [m] farther than the nearest point by this: it is moving away
END_PART_M = 1.0          # [m] only on the last part of the path: a path may cross its own end in a loop
STILL_NEAR_M = 0.6        # [m] a robot that stands still this near to its goal for STILL_POSES poses (3 s) will not come nearer: the point ahead lies beside
STILL_POSES = 15          #     or just behind it and the follower sends it to and fro (hall_test 2026-12-23, 6 s until Nav2 gave up)
TOO_FAR_M = 4.5           # [m] longer than the path by more than one full circle (2 pi 0.60 = 3.8 m)


def run_out(goal, usable, mates=(), length=RUN_OUT_M, way=1):
    """Points behind the goal (x, y, yaw), as far as usable(x, y) and away from the teammates [(x, y)]; [] if less than half fits. way -1: the robot
    comes to the goal backward, so the points go on backward."""
    out, (x, y, yaw) = [], goal
    for k in range(1, int(round(length / STEP_M)) + 1):
        q = (x + way * k * STEP_M * math.cos(yaw), y + way * k * STEP_M * math.sin(yaw))
        if not usable(*q) or any(math.dist(q, m) < MATE_CLEAR_M for m in mates):
            break
        out.append(q)
    return out if len(out) * STEP_M >= length / 2 - 1e-9 else []


class Arrival:

    def __init__(self, goal, path, line, way=1):
        """goal (x, y, yaw); path [(x, y)] up to the goal; line: its finish line counts (the path has a run-out, or it is a leg that another one
        follows); way: 1 the robot arrives forward, -1 backward."""
        self.goal, self.line, self.way = goal, line, way
        self.length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))      # noqa: B905 (neighbours)
        self.driven, self.last, self.nearest, self.still = 0.0, None, math.inf, 0

    def step(self, pose):
        """'' = still driving, 'line' | 'passed' = arrived, 'circling' = give up. pose (x, y, yaw)."""
        p = (pose[0], pose[1])
        if self.last is None:
            self.last = p
        if math.dist(p, self.last) >= STEP_M:              # less is noise of a standing robot
            self.driven, self.last, self.still = self.driven + math.dist(p, self.last), p, 0
        else:
            self.still += 1
        if self.driven < self.length - END_PART_M:
            return ''
        gx, gy, yaw = self.goal
        along = self.way * ((p[0] - gx) * math.cos(yaw) + (p[1] - gy) * math.sin(yaw))
        side = -(p[0] - gx) * math.sin(yaw) + (p[1] - gy) * math.cos(yaw)
        turned = abs(math.remainder(pose[2] - yaw, 2 * math.pi))
        if self.line and -EARLY_M <= along <= NEAR_M and abs(side) <= SIDE_M and turned < math.pi / 2:
            return 'line'
        d = math.hypot(along, side)
        self.nearest = min(self.nearest, d)
        if self.nearest <= NEAR_M and d > self.nearest + LEAVING_M or d <= STILL_NEAR_M and self.still >= STILL_POSES:
            return 'passed'
        return 'circling' if self.driven > self.length + TOO_FAR_M else ''

    def turned_deg(self, pose):
        """[deg] by how much the robot looks past the wanted direction."""
        return math.degrees(math.remainder(pose[2] - self.goal[2], 2 * math.pi))
