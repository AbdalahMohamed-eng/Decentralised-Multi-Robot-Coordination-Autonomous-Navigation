"""Inter-robot safety: pure logic (no ROS), two separate layers.

  SEPARATION GUARD  (per robot, in the command path, in front of the ultrasonic supervisor)
      predicts where the teammates will be and stops this robot short of the minimum separation.
  ROUTE RESERVATION (one central node, independent of the frontier allocation in alloc.py)
      a robot reserves the space-time corridor of its planned path before it departs.

Numbers and why (all fixed before any measured run, none tuned on results):
  FOOTPRINT_R = 0.20 m   circumscribed circle of the 0.34 x 0.20 m outline (half diagonal 0.197 m).
  MARGIN      = 0.25 m   0.12 m for pose age + motion (5 Hz poses, two robots at up to 0.3 m/s: 2 x 0.3 x 0.2 s)
                         + 0.13 m for SLAM/odometry error between two robots' own map frames and stopping distance.
  D_HARD      = 2 x FOOTPRINT_R + MARGIN = 0.65 m  centre to centre: never be closer than this on purpose.
                         (Contact is counted when the true outlines are within 5 mm; the circles are 0.25 m apart here.)
  D_SLOW      = 1.25 m   inside it the guard looks ahead, outside it the guard does nothing.
  HORIZON     = 2.0 s    >> the stopping time of a 0.3 m/s robot (about 0.5 s); covers the 0.25 s command latency.
  R_RES       = 0.90 m   reservation corridor radius: larger than D_HARD so that the guard is the second line, not the first.
  T_WIN       = 8 s      two reserved passes through one place must be at least this far apart in time.
  R_PARK      = 0.90 m   a route keeps this far from a parked robot (was 0.75: tracking error took the passing robot to
                         0.68-0.85 m, the guard, D_HARD 0.65, held it and Nav2 aborted after 5 s; 12 aborts in the
                         sector_division runs of 2026-12-21). A robot that starts closer may leave (never below 0.75).
  V_RES       = 0.25 m/s expected speed of a route (RPP desired 0.3 m/s, slower in curves). For another nav_speed:
                         V_RES_SHARE x nav_speed. The runs with 0.45 m/s used 0.25 until 2026-12-22: a robot was at a place
                         almost twice as early as its reservation said.
"""
import math

FOOTPRINT_R = 0.20
MARGIN = 0.25
D_HARD = 2 * FOOTPRINT_R + MARGIN
D_SLOW = D_HARD + 0.60
HORIZON = 2.0
STEP = 0.1
MAX_SPEED = 0.5            # [m/s] clamp on an estimated teammate speed
YIELD_AFTER = 8.0          # [s] held this long by a teammate: the higher-numbered robot backs out
YIELD_SPEED = -0.12        # [m/s]

R_RES = 0.90
T_WIN = 8.0
V_RES = 0.25
V_RES_SHARE = V_RES / 0.3
R_PARK = 0.90
R_PARK_MIN = 0.75          # [m] the old R_PARK: floor when the robot already stands closer than R_PARK to the parked one
SAMPLE = 0.25              # [m] spacing of reserved route points


def rollout(pose, v, w, t):
    """Unicycle (bicycle at the rear axle for the small steering of these robots) after time t."""
    x, y, yaw = pose
    if abs(w) < 1e-6:
        return x + v * t * math.cos(yaw), y + v * t * math.sin(yaw)
    return (x + v / w * (math.sin(yaw + w * t) - math.sin(yaw)),
            y - v / w * (math.cos(yaw + w * t) - math.cos(yaw)))


def estimate_velocity(history):
    """Velocity vector from the last pose samples [(t, x, y)], clamped. None when there is nothing to go on."""
    if len(history) < 2:
        return (0.0, 0.0)
    t1, x1, y1 = history[-1]
    for t0, x0, y0 in reversed(history[:-1]):
        if t1 - t0 >= 0.35:
            vx, vy = (x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0)
            s = math.hypot(vx, vy)
            if s > MAX_SPEED:
                vx, vy = vx * MAX_SPEED / s, vy * MAX_SPEED / s
            return (vx, vy)
    return (0.0, 0.0)


def min_separation(me, v, w, others, horizon=HORIZON):
    """Smallest predicted centre distance to any teammate over the horizon, when I command (v, w).
    others: [(name, (x, y, yaw), (vx, vy), age_s)]. A teammate's pose is aged: it may have moved age*speed further."""
    best, who, when = math.inf, None, 0.0
    t = 0.0
    while t <= horizon + 1e-9:
        mx, my = rollout(me, v, w, t)
        for name, (ox, oy, _), (vx, vy), age in others:
            d = math.hypot(mx - (ox + vx * (t + age)), my - (oy + vy * (t + age)))
            if d < best:
                best, who, when = d, name, t
        t += STEP
    return best, who, when


def guard(me, v, w, others, held_s=0.0, i_yield=False):
    """Command after the separation term. Returns (v, w, info) with info = {'action', 'dist', 'other'}.

    1. Nothing within D_SLOW (now, or at any predicted time): unchanged.
    2. Otherwise scale the speed down (1, .75, .5, .25, 0) until the predicted separation over the horizon is
       at least D_HARD.
    3. If even standing still is predicted to end inside D_HARD (a teammate drives into me), or I am already
       inside D_HARD: only a command that does not reduce the separation is allowed; otherwise stop.
    4. Held for YIELD_AFTER s and I am the higher-numbered robot: back out slowly if that increases the separation."""
    if not others:
        return v, w, {'action': 'none', 'dist': math.inf, 'other': None}
    now_d, who, _ = min_separation(me, 0.0, 0.0, others, horizon=0.0)
    far, who_f, _ = min_separation(me, v, w, others)
    info = {'action': 'none', 'dist': round(now_d, 3), 'other': who}
    if min(now_d, far) >= D_SLOW and now_d >= D_SLOW:
        return v, w, info
    if far >= D_HARD and now_d >= D_HARD:
        return v, w, info
    if now_d >= D_HARD:
        for k in (0.75, 0.5, 0.25, 0.0):
            if min_separation(me, v * k, w, others)[0] >= D_HARD:
                info.update(action='slow' if k else 'stop', other=who_f)
                return v * k, (w if k else 0.0), info
        info.update(action='stop', other=who_f)
        return 0.0, 0.0, info
    # already inside D_HARD
    near_now = min_separation(me, v, w, others, horizon=0.5)[0]
    if near_now >= now_d - 1e-3:                  # the command does not close the distance
        info.update(action='inside_ok')
        return v, w, info
    if i_yield and held_s >= YIELD_AFTER:
        back = min_separation(me, YIELD_SPEED, 0.0, others, horizon=0.5)[0]
        if back >= now_d - 1e-6:                   # t = 0 is part of the minimum: it must not get closer
            info.update(action='yield_back')
            return YIELD_SPEED, 0.0, info
    info.update(action='stop_inside')
    return 0.0, 0.0, info


def teammate_ahead(pose, mates, radius, half_angle=0.6 * math.pi):
    """The nearest teammate {name: (x, y)} within radius of pose (x, y, yaw) and not behind it (bearing within
    half_angle), as (name, (x, y)), or None. Used to tell 'held by a teammate' from other failures."""
    if pose is None:
        return None
    best = None
    for name, (x, y) in mates.items():
        d = math.hypot(x - pose[0], y - pose[1])
        b = math.atan2(y - pose[1], x - pose[0]) - pose[2]
        if d <= radius and abs(math.atan2(math.sin(b), math.cos(b))) <= half_angle and (best is None or d < best[0]):
            best = (d, name, (x, y))
    return None if best is None else best[1:]


# ------------------------------------------------------------------ route reservation
def sample_path(points):
    """Route points every SAMPLE metres, with the arc length s of each: [(x, y, s)]."""
    out, s, last = [], 0.0, None
    for x, y in points:
        if last is not None:
            s += math.hypot(x - last[0], y - last[1])
        if not out or s - out[-1][2] >= SAMPLE:
            out.append((x, y, s))
        last = (x, y)
    if out and (last[0], last[1]) != (out[-1][0], out[-1][1]):
        out.append((last[0], last[1], s))
    return out


class Reservation:
    def __init__(self, robot, ident, pts, t0, ttl, v_res=V_RES):
        self.v_res = v_res
        self.robot, self.ident, self.pts, self.t0, self.expires = robot, ident, pts, t0, t0 + ttl
        self.first = 0                              # index of the first point not yet driven past

    def remaining(self):
        return self.pts[self.first:]

    def advance(self, pose):
        """Drop route points behind the robot (progressive release)."""
        if self.first >= len(self.pts):
            return
        best, bi = math.inf, self.first
        for i in range(self.first, min(len(self.pts), self.first + 40)):
            d = math.hypot(self.pts[i][0] - pose[0], self.pts[i][1] - pose[1])
            if d < best:
                best, bi = d, i
        if best < 0.6:
            self.first = max(self.first, bi - 1)

    def eta(self, k, now):
        """Expected time the robot is at point k (relative to the arc length of its first remaining point)."""
        rem = self.remaining()
        return now + (rem[k][2] - rem[0][2]) / self.v_res


class ReservationBook:
    """Space-time reservations. Separate from alloc.ClaimRegistry (which owns frontiers): this one owns corridors."""

    def __init__(self, v_res=V_RES):
        if v_res <= 0:
            raise ValueError('v_res must be positive')
        self.v_res = float(v_res)
        self.res = {}                               # robot -> Reservation

    def conflict(self, robot, pts, now, poses, r_park=R_PARK):
        """None if the route is free, else {'with', 'at': (x, y), 'dt'} for the first conflict.
        poses: current pose of every robot; a robot without a reservation is parked and occupies r_park (R_PARK; R_PARK_MIN
        for a robot that found no way around it, e.g. inside a tight start formation).
        The end of a route is a parking place: whoever passes it after the arrival finds a parked robot there, however
        far apart in time (n7_final_r4 2026-12-21: robot2 was sent to park on the corridor robot7 was driving)."""
        for other, pose in poses.items():
            if other == robot or other in self.res:
                continue
            start = math.hypot(pts[0][0] - pose[0], pts[0][1] - pose[1]) if pts else math.inf
            keep = min(r_park, max(R_PARK_MIN, start))
            for x, y, s in pts:
                if math.hypot(x - pose[0], y - pose[1]) < keep and s > 0.5:
                    return {'with': other, 'at': (round(x, 2), round(y, 2)), 'dt': None, 'kind': 'parked'}
        for other, r in self.res.items():
            if other == robot:
                continue
            rem = r.remaining()
            if not rem:
                continue
            for x, y, s in pts:
                ta = now + s / self.v_res
                for k, (qx, qy, _) in enumerate(rem):
                    if math.hypot(x - qx, y - qy) < R_RES and abs(ta - r.eta(k, now)) < T_WIN:
                        return {'with': other, 'at': (round(x, 2), round(y, 2)),
                                'dt': round(ta - r.eta(k, now), 1), 'kind': 'route'}
            c = self._end_conflict(pts, rem, now, r)
            if c is not None:
                return {'with': other, **c}
        return None

    def _end_conflict(self, pts, rem, now, r):
        """Conflict at a parking place: this route's end on the other's way after this robot has arrived, or the
        other's end on this route after the other has arrived. {'at', 'dt', 'kind': 'route'} or None."""
        ex, ey, es = pts[-1]
        arrive = now + es / self.v_res
        for k, (qx, qy, _) in enumerate(rem):
            if math.hypot(ex - qx, ey - qy) < R_PARK and r.eta(k, now) > arrive - T_WIN:
                return {'at': (round(ex, 2), round(ey, 2)), 'dt': round(arrive - r.eta(k, now), 1), 'kind': 'route'}
        ox, oy, _ = rem[-1]
        parked = r.eta(len(rem) - 1, now)
        for x, y, s in pts:
            if s > 0.5 and math.hypot(x - ox, y - oy) < R_PARK and now + s / self.v_res > parked - T_WIN:
                return {'at': (round(x, 2), round(y, 2)), 'dt': round(now + s / self.v_res - parked, 1), 'kind': 'route'}
        return None

    def grant(self, robot, ident, pts, now):
        ttl = (pts[-1][2] / self.v_res) * 2.0 + 30.0 if pts else 30.0
        self.res[robot] = Reservation(robot, ident, pts, now, ttl, self.v_res)

    def release(self, robot):
        return self.res.pop(robot, None)

    def expired(self, now):
        return [n for n, r in self.res.items() if now > r.expires]
