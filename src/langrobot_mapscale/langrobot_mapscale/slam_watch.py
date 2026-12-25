"""Which robot's SLAM program came up deaf and has to be started again. Pure logic, no ROS (used by scripts/slam_guard.py).

3 of 66 recorded starts of seven robots (2026-12-20, -23 and -25) had one slam_toolbox that never took in a scan: alive, no error, silent to the end.
In n7_ware_v2 the mission ran with six robots. The likely cause, not proven, is a race in Fast DDS 2.6 when many programs start at once
(eProsima/Fast-DDS issue 6569).
Only before the start of the mission: a new SLAM begins with an empty map. A robot that loses its SLAM later is taken out of the team (health.py: no_map).
Times are wall time: the programs start in wall time, and the simulated clock runs at 0.15 of it."""
import math

AFTER_MATE_S = 30.0     # [s] silent for so long after the first teammate was placed by its SLAM: 97 SLAM programs of 14 runs came within 22 s
ALONE_S = 60.0          # [s] the same without a teammate, from the first pose of the robot on
AGAIN_S = 45.0          # [s] a program that was started again gets so long: 2 s delay, 5 to 10 s start, the scans of 20 s
TRIES = 3               # then the robot stays out (start_timeout_s of the coordinator) and the log says so


class SlamWatch:

    def __init__(self, names):
        self.names = list(names)
        self.heard, self.placed, self.tries, self.last, self.given_up = {}, {}, {}, {}, set()

    def on_pose(self, robot, by_slam, t):
        """A pose of the robot, placed by its own SLAM or by odometry alone."""
        self.heard.setdefault(robot, t)
        if by_slam:
            self.placed.setdefault(robot, t)

    def due(self, t) -> list:
        """Robots whose SLAM is to be started again now. Each call that returns a robot counts as one try."""
        first, out = min(self.placed.values(), default=math.inf), []
        for r in self.names:
            if r in self.placed or r not in self.heard or r in self.given_up:
                continue
            silent = t - max(first, self.heard[r]) > AFTER_MATE_S or t - self.heard[r] > ALONE_S
            if r in self.last:
                silent = t - self.last[r] > AGAIN_S
            if not silent:
                continue
            if self.tries.get(r, 0) >= TRIES:
                self.given_up.add(r)
                continue
            self.tries[r], self.last[r] = self.tries.get(r, 0) + 1, t
            out.append(r)
        return out
