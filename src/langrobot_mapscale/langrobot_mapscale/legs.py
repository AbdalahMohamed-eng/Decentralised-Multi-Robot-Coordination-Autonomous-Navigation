"""A planned path cut into legs that go only forward or only backward. Pure logic, no ROS (used by scripts/explorer.py).

A car in front of a wall has to back out. In n7_pictures_front3 (2026-12-23) the planner knew forward driving only: 63 of 118 goals were refused, the
robots stood with the nose at a rack. With reverse gear (nav_params reverse) the real planner finds a path for 73 of 76 of those cases, 1.3 m of it
backward on average. Each leg is driven as a path of its own with its own finish line (arrival.py): the path follower steers at a point ahead, and
where the path turns back on itself it would take the short cut."""
import math

REAR_M = 0.17           # [m] from the middle of the robot to its rear edge
LOOK_BACK_M = 0.12      # [m] so far behind the rear edge ...
FREE_BACK_M = 0.05      # [m] ... there must be so much room, else the drive backward ends
HALF_WIDTH_M = 0.10     # [m]
NOSE_M = 0.17           # [m] from the middle to the front edge
BESIDE_M = 0.22         # [m] so near the outline may come to a thing on the map while the robot drives backward. Cells and the believed position are
#                         0.05 to 0.10 m off, and it needs up to 0.07 m to stop
SHORT_M = 0.15          # [m] a shorter leg is not driven for itself: it is within what the robot misses a point by


def split(poses, short=SHORT_M):
    """[(way, [(x, y, yaw), ...])] with way 1 = forward, -1 = backward. poses: the path, yaw = where the robot looks. A leg shorter than `short` becomes
    part of the one before it (the first: of the one after it), so the last leg always ends at the goal."""
    if len(poses) < 2:
        return [(1, list(poses))] if poses else []
    runs = []
    for a, b in zip(poses, poses[1:]):                  # noqa: B905 (neighbours)
        ahead = (b[0] - a[0]) * math.cos(a[2]) + (b[1] - a[1]) * math.sin(a[2])
        way = 0 if abs(ahead) < 1e-6 else 1 if ahead > 0 else -1
        if runs and way in (0, runs[-1][0]):
            runs[-1][1].append(b)
        elif runs and runs[-1][0] == 0:
            runs[-1] = (way, [*runs[-1][1], b])
        else:
            runs.append((way, [a, b]))
    out = []
    for way, leg in runs:
        way = way or 1
        if out and (out[-1][0] == way or length(leg) < short):
            out[-1][1].extend(leg[1:])
        elif out and len(out) == 1 and length(out[0][1]) < short:
            out[0] = (way, [*out[0][1], *leg[1:]])
        else:
            out.append((way, list(leg)))
    return out


def length(leg) -> float:
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(leg, leg[1:]))          # noqa: B905 (neighbours)


class Behind:
    """Ends a drive backward before the robot is close to what the map shows behind it.

    A camera robot is blind to the rear, its path was allowed to come within 0.28 m of its middle (0.11 m of its rear edge), and it does not follow the path
    exactly. n7_pictures_real1 (2026-12-24, robot1, t 514): 1.05 m driven backward instead of 0.87 m, 0.06 m from a rack, with a position only 0.04 m wrong.
    Replayed over the 326 backward drives of that run and n7_pictures_front5, this rule ends 4: the three closest to a rack about 0.17 m from it, 1 s
    earlier, and one more at 0.18 m or less. The ultrasonic supervisor stays the last line of defence.

    That looks at one point behind the middle. In n7_ware_v2 (2026-12-25, robot1, t 270) a rear corner came within 0.04 m of a thin post on the map
    for 30 s and that no ultrasonic sensor saw: the drive had begun 20 deg beside its path. So the whole outline is watched too. Replayed over the 213 backward
    drives of four runs, BESIDE_M ends that one 0.15 m from the post, and 9 others, 5 of them needlessly: the robot plans again from there."""

    def __init__(self, clearance, res, origin, wall=None):
        """clearance: [m] from every map cell to the nearest one that is not known to be free; wall: to the nearest one where a thing stands."""
        self.clearance, self.res, self.origin, self.last = clearance, res, origin, math.inf
        self.wall, self.nearest = wall, math.inf

    def step(self, pose) -> bool:
        """pose (x, y, yaw) while driving backward. True: stop. A robot that starts close and moves away is not stopped."""
        back = REAR_M + LOOK_BACK_M
        c = math.floor((pose[0] - back * math.cos(pose[2]) - self.origin[0]) / self.res)
        r = math.floor((pose[1] - back * math.sin(pose[2]) - self.origin[1]) / self.res)
        inside = 0 <= r < self.clearance.shape[0] and 0 <= c < self.clearance.shape[1]
        room, before = float(self.clearance[r, c]) if inside else 0.0, self.last
        self.last = room
        return room < FREE_BACK_M and before != math.inf and room <= before or self._beside(pose)

    def _beside(self, pose) -> bool:
        """The outline is within BESIDE_M of a thing on the map and has come nearer to it."""
        if self.wall is None:
            return False
        s, c, gap = math.sin(pose[2]), math.cos(pose[2]), math.inf
        for u in (-REAR_M, -REAR_M / 2, 0.0, NOSE_M / 2, NOSE_M):
            for v in (-HALF_WIDTH_M, 0.0, HALF_WIDTH_M):
                col = math.floor((pose[0] + u * c - v * s - self.origin[0]) / self.res)
                row = math.floor((pose[1] + u * s + v * c - self.origin[1]) / self.res)
                if 0 <= row < self.wall.shape[0] and 0 <= col < self.wall.shape[1]:
                    gap = min(gap, float(self.wall[row, col]))
        before, self.nearest = self.nearest, min(gap, self.nearest)
        return gap < BESIDE_M and before != math.inf and gap < before
