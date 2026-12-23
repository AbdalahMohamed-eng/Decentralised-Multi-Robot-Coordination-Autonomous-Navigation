"""Which robots of the team can be given work now. Pure logic, no ROS (used by scripts/allocator.py).

LOST:  nothing heard (no /team/pose, no /team/status) for lost_s: power, computer or radio failure.
UNFIT: FAILS_UNFIT goals in a row failed while the robot moved less than MOVED_M: blocked wheels, a dead sensor (the
       supervisor holds it), wedged. It is rested for unfit_s, then tried again.
Both mean: no goals, its claim is released, its region goes to somebody else; its last pose stays an obstacle. A lost robot
that is heard again is available at once. All numbers PROVISIONAL (offline fastsim failures suite, 2026-12-22)."""
import math

DEFAULT_LOST_S = 8.0          # [s] status comes at 2 Hz, pose at 5 Hz; the largest TF lag accepted in a run is 0.5 s
DEFAULT_UNFIT_S = 120.0       # [s] rest of an unfit robot (= the black-list expiry of the runs)
FAILS_UNFIT = 5               # failed goals in a row without moving
MOVED_M = 0.3                 # [m] the explorer's own 'did not move' distance


class TeamHealth:

    def __init__(self, names, lost_s=DEFAULT_LOST_S, unfit_s=DEFAULT_UNFIT_S):
        if lost_s <= 0 or unfit_s <= 0:
            raise ValueError('lost_s and unfit_s must be positive')
        self.names, self.lost_s, self.unfit_s = list(names), float(lost_s), float(unfit_s)
        self.heard, self.fails, self.unfit_until, self.t0 = {}, {}, {}, None
        self.unavailable, self.events = {}, []             # robot -> 'lost' | 'unfit'; events not yet taken

    def start(self, t):
        """The mission starts: a robot never heard is lost lost_s from now."""
        if self.t0 is None:
            self.t0 = t

    def on_heard(self, robot, t):
        self.heard[robot] = t

    def on_result(self, robot, result, t, pose):
        """End of a goal. pose (x, y, ...) or None."""
        if result in ('DECLINED', 'BLOCKED', 'CANCELED'):          # busy, a teammate in the way, taken back: not its fault
            return
        xy = None if pose is None else (pose[0], pose[1])
        n, start = self.fails.get(robot, (0, xy))
        if result == 'SUCCEEDED' or start is None or (xy is not None and math.dist(xy, start) > MOVED_M):
            n, start = 0, xy
        if result != 'SUCCEEDED':
            n += 1
        self.fails[robot] = (n, start)
        if n >= FAILS_UNFIT:
            self.unfit_until[robot] = t + self.unfit_s
            self.fails[robot] = (0, xy)

    def update(self, t):
        """Present state: {robot: 'lost' | 'unfit'}. Every change is one event {'robot', 'state'} ('available' = back)."""
        now = {}
        if self.t0 is not None:
            for r in self.names:
                if t - self.heard.get(r, self.t0) > self.lost_s:
                    now[r] = 'lost'
                elif self.unfit_until.get(r, -math.inf) > t:
                    now[r] = 'unfit'
        for r in self.names:
            if now.get(r) != self.unavailable.get(r):
                self.events.append({'robot': r, 'state': now.get(r, 'available')})
        self.unavailable = now
        return now

    def take_events(self):
        out, self.events = self.events, []
        return out
