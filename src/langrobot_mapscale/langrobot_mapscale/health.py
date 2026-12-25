"""Which robots of the team can be given work now. Pure logic, no ROS (used by scripts/allocator.py).

LOST:  nothing heard (no /team/pose, no /team/status) for lost_s: power, computer or radio failure; or no /team/status for QUIET_S: its explorer hangs.
UNFIT: FAILS_UNFIT goals in a row failed while the robot moved less than MOVED_M: blocked wheels, a dead sensor (the
       supervisor holds it), wedged. It is rested for unfit_s, then tried again. A teammate that stood beside it and drives
       away changes the situation: the count starts again and the rest ends (n7_clean_auto1 2026-12-23: robots 3 and 4,
       boxed in between teammates in the start column, rested for 120 s although the way had just become free).
       Or REFUSED_UNFIT goals in a row without a way from its planner, creeps between them or not.
NO_MAP: its own SLAM does not place it in 'map' (/team/pose: slam false or an old stamp) for lost_s: Nav2 cannot plan a single way.
All mean: no goals, its claim is released, its region goes to somebody else; its last pose stays an obstacle. A lost robot
that is heard again is available at once. All numbers PROVISIONAL (offline fastsim failures suite, 2026-12-22)."""
import math

DEFAULT_LOST_S = 8.0          # [s] status comes at 2 Hz, pose at 5 Hz; the largest TF lag accepted in a run is 0.5 s
DEFAULT_UNFIT_S = 120.0       # [s] rest of an unfit robot (= the black-list expiry of the runs)
FAILS_UNFIT = 5               # failed goals in a row without moving
REFUSED_UNFIT = 8             # goals in a row that its planner refused: in 55 recorded runs of 7 robots at most 7 for a robot that went on driving, 9 to 27 for
#                               the 5 that did nothing more. n7_ware_v2: robot4 22; it crept 0.7 m now and then, so FAILS_UNFIT never counted to 5
QUIET_S = 24.0                # [s] 3 x DEFAULT_LOST_S: the pose goes on (another program sends it), the status does not
MOVED_M = 0.3                 # [m] the explorer's own 'did not move' distance
BESIDE_M = 1.5                # PROVISIONAL [m] a teammate this near can be what blocks a robot (turning radius 0.6 m, bodies 0.34 m)


class TeamHealth:

    def __init__(self, names, lost_s=DEFAULT_LOST_S, unfit_s=DEFAULT_UNFIT_S):
        if lost_s <= 0 or unfit_s <= 0:
            raise ValueError('lost_s and unfit_s must be positive')
        self.names, self.lost_s, self.unfit_s = list(names), float(lost_s), float(unfit_s)
        self.heard, self.fails, self.unfit_until, self.t0 = {}, {}, {}, None
        self.spoke = {}                                    # robot -> its last /team/status
        self.placed, self.refused = {}, {}                 # robot -> when its SLAM last placed it; refusals of its planner in a row
        self.beside = {}                                   # robot -> {teammate: (x, y)} when its failures began
        self.unavailable, self.events = {}, []             # robot -> 'lost' | 'no_map' | 'unfit'; events not yet taken

    def start(self, t):
        """The mission starts: a robot never heard is lost lost_s from now."""
        if self.t0 is None:
            self.t0 = t

    def on_heard(self, robot, t):
        self.heard[robot] = t

    def on_spoke(self, robot, t):
        self.heard[robot] = self.spoke[robot] = t

    def on_placed(self, robot, by_slam, stamp, t):
        """A pose of the robot: placed by its own SLAM (or by odometry alone), stamp: of that transform."""
        if by_slam:
            self.placed[robot] = min(stamp, t)
        else:
            self.placed.setdefault(robot, -math.inf)

    def _way_changed(self, robot, poses):
        """A teammate that stood beside the robot when its failures began has moved."""
        return any(m in poses and math.dist(poses[m][:2], at) > MOVED_M for m, at in self.beside.get(robot, {}).items())

    def on_result(self, robot, result, t, pose, poses=None, no_way=False):
        """End of a goal. pose (x, y, ...) or None; poses: {robot: (x, y, ...)} of the team now; no_way: its planner found none."""
        if result in ('DECLINED', 'BLOCKED', 'CANCELED'):          # busy, a teammate in the way, taken back: not its fault
            return
        self.refused[robot] = self.refused.get(robot, 0) + 1 if no_way else 0
        if self.refused[robot] >= REFUSED_UNFIT:
            self.unfit_until[robot], self.refused[robot] = t + self.unfit_s, 0
        xy = None if pose is None else (pose[0], pose[1])
        n, start = self.fails.get(robot, (0, xy))
        if result == 'SUCCEEDED' or start is None or (xy is not None and math.dist(xy, start) > MOVED_M):
            n, start = 0, xy
        if self._way_changed(robot, poses or {}):
            n = 0
        if result != 'SUCCEEDED':
            n += 1
        if n <= 1:
            self.beside[robot] = {} if xy is None else {
                m: tuple(p[:2]) for m, p in (poses or {}).items() if m != robot and math.dist(p[:2], xy) <= BESIDE_M}
        self.fails[robot] = (n, start)
        if n >= FAILS_UNFIT:
            self.unfit_until[robot] = t + self.unfit_s
            self.fails[robot] = (0, xy)

    def update(self, t, poses=None):
        """Present state: {robot: 'lost' | 'no_map' | 'unfit'}. Every change is one event {'robot', 'state'} ('available' = back)."""
        now = {}
        for r in [r for r, until in self.unfit_until.items() if until > t and self._way_changed(r, poses or {})]:
            del self.unfit_until[r]
        if self.t0 is not None:
            for r in self.names:
                if t - self.heard.get(r, self.t0) > self.lost_s or r in self.spoke and t - max(self.spoke[r], self.t0) > QUIET_S:
                    now[r] = 'lost'
                elif r in self.placed and t - max(self.placed[r], self.t0) > self.lost_s:
                    now[r] = 'no_map'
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
