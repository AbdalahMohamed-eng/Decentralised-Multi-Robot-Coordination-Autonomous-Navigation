"""ROS-independent core of the LangRobot column-formation follower controller.

Everything here is plain Python (math only) so it can be unit-tested and simulated
without ROS. The ROS nodes in this package are thin wrappers around it.

Model and assumptions
---------------------
* Each robot is a kinematic bicycle (Ackermann) with the reference point at the
  rear-axle centre, which is what ``ackermann_steering_controller`` integrates its
  odometry about. (Assumption to verify on the real stack, see docs.)
* ``ackermann_steering_controller`` takes (v, omega) and derives the steering angle
  from tan(delta) = omega * L / v. The follower therefore plans a steering angle
  delta (pure pursuit), and the node sends omega = v * tan(delta) / L.
  At v == 0 the commanded steering is undefined, hence "stop" means v = 0.
* The reference trajectory is the leader's *executed* path (a breadcrumb trail
  ending at the leader). Follower ``slot`` k tracks the point k * spacing behind
  the leader, measured along that path. Using the executed path means the followers
  only ever drive over ground the leader (the only robot with a LiDAR) has already
  cleared.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


@dataclass
class FormationParams:
    wheelbase: float = 0.23529          # m, from ackermann_description/base.xacro
    max_steering: float = 0.373302      # rad, URDF joint limit / controller limit
    steering_rate_max: float = 1.0      # rad/s, URDF steering joint velocity limit
    spacing: float = 0.8                # m between consecutive rear axles along the path
    v_max: float = 0.5                  # m/s, URDF wheel limit ~0.5 m/s
    a_max: float = 0.4                  # m/s^2 acceleration limit
    a_brake: float = 0.8                # m/s^2 deceleration limit
    a_lat_max: float = 0.5              # m/s^2 lateral acceleration limit
    k_gap: float = 1.0                  # 1/s, gain on along-path spacing error
    ld_min: float = 0.30                # m, pure-pursuit lookahead bounds
    ld_max: float = 0.80
    k_ld: float = 1.0                   # s, lookahead = ld_min + k_ld * v
    min_gap: float = 0.50               # m, straight-line distance to robot ahead: hard stop
    slow_gap: float = 0.65              # m, below this the speed is scaled down linearly
    comm_timeout: float = 0.5           # s, leader data older than this is "stale"


class Trail:
    """Polyline of leader poses, ordered oldest -> newest (last point = leader)."""

    def __init__(self, pts: Sequence[Point]):
        self.pts: List[Point] = [(float(x), float(y)) for x, y in pts]
        n = len(self.pts)
        # s[k] = path length from point k to the end of the trail (s[-1] == 0)
        self.s: List[float] = [0.0] * n
        for k in range(n - 2, -1, -1):
            self.s[k] = self.s[k + 1] + math.dist(self.pts[k], self.pts[k + 1])

    def __len__(self) -> int:
        return len(self.pts)

    @property
    def length(self) -> float:
        return self.s[0] if self.pts else 0.0

    def project(self, x: float, y: float) -> Tuple[float, float]:
        """Return (s, cross_track): arc length from the projection to the trail end,
        and the distance from (x, y) to the trail."""
        n = len(self.pts)
        if n == 0:
            return 0.0, float('inf')
        if n == 1:
            return 0.0, math.dist((x, y), self.pts[0])
        best = (float('inf'), 0.0)
        for k in range(n - 1):
            ax, ay = self.pts[k]
            bx, by = self.pts[k + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            if seg2 < 1e-12:
                continue
            t = clip(((x - ax) * dx + (y - ay) * dy) / seg2, 0.0, 1.0)
            d = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
            if d < best[0]:
                best = (d, self.s[k + 1] + (1.0 - t) * math.sqrt(seg2))
        return best[1], best[0]

    def point_at(self, s: float) -> Point:
        """Point at arc length s measured backwards from the trail end (clamped)."""
        n = len(self.pts)
        if n == 0:
            return (0.0, 0.0)
        if s <= 0.0 or n == 1:
            return self.pts[-1]
        if s >= self.s[0]:
            return self.pts[0]
        for k in range(n - 1):
            if self.s[k + 1] <= s <= self.s[k]:
                seg = self.s[k] - self.s[k + 1]
                t = 0.0 if seg < 1e-12 else (self.s[k] - s) / seg
                ax, ay = self.pts[k]
                bx, by = self.pts[k + 1]
                return (ax + t * (bx - ax), ay + t * (by - ay))
        return self.pts[-1]


class TrailBuilder:
    """Leader-side: builds the breadcrumb trail, with a straight virtual tail so that
    followers that start behind the leader have a path to track from t = 0."""

    def __init__(self, ds: float, tail_length: float):
        self.ds = ds
        self.tail_length = tail_length
        self.pts: List[Point] = []
        self.max_len = tail_length

    def reset(self, x: float, y: float, yaw: float):
        n = max(1, int(math.ceil(self.tail_length / self.ds)))
        self.pts = [(x - k * self.ds * math.cos(yaw), y - k * self.ds * math.sin(yaw))
                    for k in range(n, -1, -1)]  # oldest ... leader

    def update(self, x: float, y: float, forward_speed: float, backing_eps: float = 0.02):
        if not self.pts:
            return
        # While reversing the trail is frozen (followers must not follow a reversing leader).
        if forward_speed < -backing_eps:
            return
        if math.dist(self.pts[-1], (x, y)) >= self.ds:
            self.pts.append((x, y))
            self._trim()

    def _trim(self):
        # keep at least tail_length of path behind the leader
        t = Trail(self.pts)
        while len(self.pts) > 2 and t.s[1] >= self.max_len:
            self.pts.pop(0)
            t = Trail(self.pts)


class FollowerController:
    """Pure-pursuit path tracker + along-path spacing regulator for one follower."""

    def __init__(self, params: FormationParams, slot: int):
        self.p = params
        self.slot = slot
        self.v = 0.0       # current commanded speed (after rate limiting)
        self.delta = 0.0   # current commanded steering angle (after rate limiting)

    def step(self, dt: float, x: float, y: float, yaw: float, trail: Optional[Trail],
             v_leader: float, ahead_xy: Optional[Point], stale: bool) -> dict:
        p = self.p
        diag = dict(e_s=0.0, cross=0.0, ld=0.0, state='ok')

        delta_des = self.delta
        v_des = 0.0

        if stale or trail is None or len(trail) < 2:
            diag['state'] = 'stale'            # safe state: brake to zero, hold steering
        else:
            s_self, cross = trail.project(x, y)
            e_s = s_self - self.slot * p.spacing        # >0: lagging behind its slot
            ld = clip(p.ld_min + p.k_ld * self.v, p.ld_min, p.ld_max)
            tx, ty = trail.point_at(max(s_self - ld, 0.0))
            alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
            ld_act = max(math.hypot(tx - x, ty - y), 1e-3)
            delta_des = clip(math.atan2(2.0 * p.wheelbase * math.sin(alpha), ld_act),
                             -p.max_steering, p.max_steering)

            v_des = clip(max(v_leader, 0.0) + p.k_gap * e_s, 0.0, p.v_max)
            if abs(alpha) > math.pi / 2:
                v_des = 0.0                    # target behind the robot: Ackermann cannot turn in place
                diag['state'] = 'target_behind'
            kappa = abs(math.tan(delta_des)) / p.wheelbase
            if kappa > 1e-6:
                v_des = min(v_des, math.sqrt(p.a_lat_max / kappa))
            diag.update(e_s=e_s, cross=cross, ld=ld_act)

        if ahead_xy is not None:                # safety spacing to the robot in front
            d = math.hypot(ahead_xy[0] - x, ahead_xy[1] - y)
            diag['d_ahead'] = d
            if d <= p.min_gap:
                v_des = 0.0
                diag['state'] = 'too_close'
            elif d < p.slow_gap:
                v_des *= (d - p.min_gap) / (p.slow_gap - p.min_gap)

        # rate limits (acceleration / braking / steering slew)
        dv = v_des - self.v
        self.v += clip(dv, -p.a_brake * dt, p.a_max * dt)
        self.v = max(self.v, 0.0)
        self.delta += clip(delta_des - self.delta, -p.steering_rate_max * dt,
                           p.steering_rate_max * dt)

        omega = self.v * math.tan(self.delta) / p.wheelbase
        diag.update(v=self.v, delta=self.delta, omega=omega)
        return diag
