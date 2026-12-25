"""Measurement for strategy:=sector_division (phase 3): free distances from one scan, and the bounded measurement
runs (leader forward, robots 6/7 backward). Pure Python + numpy, no ROS. Tests: test/test_measure.py.
Spec: docs/features/sector-division.md, design steps 1-3.

Free distance in a direction (scan_extent): the robot's swept corridor (|lateral| <= half_width, logic.CREEP_HALF_WIDTH)
is laid along the direction; the nearest scan return inside it, measured along the direction from base_footprint,
is the wall distance. Rays without a return (inf / NaN) give no point, so "nothing seen" is inf: the caller treats
inf as "free space continues beyond the LiDAR range", never as a measured wall. Teammates must already be removed
(the node reads /<ns>/scan_filtered from team_awareness).

Runs (MeasureRun): the robot drives in steps along the formation centre line. Each step's target is
min(free - margin, max_step_m, what is left of max_run_m) ahead (direction +1 forward, -1 backward); the run ENDS
(free space ends) when that is below min_step_m. It also ends on timeout_s (sim s since start), on max_run_m, or when
cancelled. Every end reports a distance:
  leader (forward):   d_front = free ahead of the robot when the run ends   ->  u_front = u_leader + d_front
  rear (backward):    d_back  = (u_start - u_end) + free behind at the end   ->  u_rear  = u_start - d_back
On timeout / cancel / max_run the same formula with the latest scan gives a LOWER BOUND (the free space reaches at
least that far); the report says why it ended ('timeout', 'cancelled', 'max_run', 'space_ends'). With no finite
reading at all (free = inf) the distance is None: the leader keeps the end open (design step 3 fallback).
"""
import math

import numpy as np

import logic

DIRECTIONS = {'ahead': 0.0, 'left': 0.5 * math.pi, 'behind': math.pi, 'right': -0.5 * math.pi}   # formation frame
LATERAL_HALF_WIDTH_M = logic.CREEP_HALF_WIDTH   # same swept corridor as the start-up drive (owner, 2026-12-19)
# PROVISIONAL defaults (spec: named parameters with documented defaults; settled by phase 5 runs)
DEFAULT_RUN_TIMEOUT_S = 150.0    # [sim s] a measurement run ends after this long. Run r3c (2026-12-20): the leader
#                                  needed 25 s for its first 7.8 m step and timed out at 60 s, 12.4 m from a wall it
#                                  never saw; seeing a wall 22 m ahead (LiDAR 12 m) takes ~70-100 s. PROVISIONAL
DEFAULT_MAX_RUN_M = 30.0         # [m] longest measurement run (longer than any hall stretch in the two worlds)
DEFAULT_MAX_STEP_M = 8.0         # [m] longest single goal (= bands.DEFAULT_STEP_M, the allocator view distance)
DEFAULT_MIN_STEP_M = 1.0         # [m] a step shorter than this = free space ends (= bands.DEFAULT_MIN_ADVANCE_M)
DEFAULT_GOAL_MARGIN_M = 1.0      # [m] goal kept short of the measured wall: Nav2 inflation radius 0.8 m + 0.2 m


def scan_points(ranges, angle_min: float, angle_inc: float, lidar=logic.LIDAR_IN_BASE, range_min: float = 0.0):
    """Scan returns as (x, y) in base_footprint (finite, >= range_min)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(r.size) + lidar[2]
    ok = np.isfinite(r) & (r >= range_min)
    return lidar[0] + r[ok] * np.cos(a[ok]), lidar[1] + r[ok] * np.sin(a[ok])


def scan_extent(xs, ys, theta: float, half_width: float = LATERAL_HALF_WIDTH_M) -> float:
    """Wall distance [m] from base_footprint along direction theta (base frame): nearest return in the corridor
    |lateral| <= half_width in front of the robot along theta; inf if none."""
    c, s = math.cos(theta), math.sin(theta)
    along = xs * c + ys * s
    lateral = -xs * s + ys * c
    hit = (np.abs(lateral) <= half_width) & (along > 0)
    return float(along[hit].min()) if hit.any() else math.inf


def extents(ranges, angle_min: float, angle_inc: float, robot_yaw: float, formation_heading: float,
            range_min: float = 0.0, half_width: float = LATERAL_HALF_WIDTH_M, lidar=logic.LIDAR_IN_BASE) -> dict:
    """Wall distances along the formation axes (ahead = +u, left = +v, behind, right) from one scan of a robot with
    yaw robot_yaw (same frame as formation_heading). Values from base_footprint; inf = no wall within range; NaN = that
    direction is outside the sensor's field of view (nothing is known about it)."""
    xs, ys = scan_points(ranges, angle_min, angle_inc, lidar, range_min)
    rel = formation_heading - robot_yaw
    return {k: scan_extent(xs, ys, rel + d, half_width)
            if logic.direction_seen(rel + d - lidar[2], ranges, angle_min, angle_inc) else math.nan
            for k, d in DIRECTIONS.items()}


FRONT_HALF_WIDTH_M = 3.0         # [m] the wall is looked for this far to each side of the heading, inside the side walls
FRONT_THICK_M = 0.5              # [m] returns within this of the wall distance belong to it
# PROVISIONAL shares, checked with exact scans along the lines a leader drives in depot.sdf and warehouse.sdf (2026-12-22):
FRONT_HIT_SHARE = 0.25           # of all rays towards that stretch end at the wall
FRONT_PASS_SHARE = 0.35          # of the rays that are not stopped before it may pass through (a 2 m door)
FRONT_SIDE_SHARE = 0.25          # of the rays on EACH side of the heading end at it


def front_wall(ranges, angle_min: float, angle_inc: float, robot_yaw: float, formation_heading: float,
               range_min: float = 0.0, lidar=logic.LIDAR_IN_BASE, left_m: float = math.inf,
               right_m: float = math.inf) -> float:
    """Distance ahead (formation frame) to the hall's FRONT WALL: something that stops the rays on both sides of the heading,
    not an object in front of the leader and not a row of things with gaps. inf: no wall in range.
    n7_wedge_w1 2026-12-22: the leader started 3 m in front of a 0.5 m wide object, taken for the wall. n7_rel_r9: a first
    version of this test (lanes with a return at the same distance) took crates on one side and rack legs for the wall;
    both runs divided the hall into bands of 2-4 m and left most of it to two robots. The farthest distance that passes wins."""
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(r.size) + lidar[2] - (formation_heading - robot_yaw)
    ok = ~np.isnan(r) & ((r >= range_min) | np.isinf(r)) & (np.cos(a) > 0.05)
    r, c, s = r[ok], np.cos(a[ok]), np.sin(a[ok])
    rel = formation_heading - robot_yaw
    ox = lidar[0] * math.cos(rel) + lidar[1] * math.sin(rel)
    oy = -lidar[0] * math.sin(rel) + lidar[1] * math.cos(rel)
    along = ox + r * c
    lo = -min(FRONT_HALF_WIDTH_M, right_m - 0.3 if math.isfinite(right_m) else math.inf)
    hi = min(FRONT_HALF_WIDTH_M, left_m - 0.3 if math.isfinite(left_m) else math.inf)
    for wall in np.unique(np.round(along[np.isfinite(along)], 1))[::-1]:
        lateral = oy + (wall - ox) * s / c
        inside = (lateral >= lo) & (lateral <= hi)
        if inside.sum() < 5:
            continue
        beyond, side = along[inside] - wall, lateral[inside]
        hit, passed = np.abs(beyond) <= FRONT_THICK_M, beyond > FRONT_THICK_M
        if hit.mean() >= FRONT_HIT_SHARE and passed.sum() <= FRONT_PASS_SHARE * (passed.sum() + hit.sum()) \
                and all(hit[m].mean() >= FRONT_SIDE_SHARE for m in (side > 0.2, side < -0.2) if m.sum() >= 2):
            return float(np.median(along[inside][hit]))
    return math.inf


def travel_free(wall_m: float, axis_angle: float, robot_yaw: float, formation_heading: float) -> float:
    """Free travel before a bumper reaches a wall wall_m away from base_footprint along the formation axis at
    axis_angle (DIRECTIONS): the front bumper if the axis points ahead of the robot, else the rear one (a robot
    that turned around drives 'behind' with its front)."""
    if not math.isfinite(wall_m):
        return wall_m                     # inf: nothing in range; NaN: not seen
    front = math.cos(formation_heading + axis_angle - robot_yaw) > 0.0
    overhang = logic.FRONT_OVERHANG if front else logic.REAR_OVERHANG
    return max(0.0, wall_m - overhang)


class MeasureRun:
    """One bounded measurement run along the centre line. direction +1 (leader, forward) or -1 (rear, backward).
    Call start(), then step(t, u_now, free_m) whenever the robot is idle (free_m = travel_free of the latest scan
    in the direction of the run): it returns the next target u, or None when the run has ended (see result)."""

    def __init__(self, direction: int, timeout_s: float = DEFAULT_RUN_TIMEOUT_S, max_run_m: float = DEFAULT_MAX_RUN_M,
                 max_step_m: float = DEFAULT_MAX_STEP_M, min_step_m: float = DEFAULT_MIN_STEP_M,
                 margin_m: float = DEFAULT_GOAL_MARGIN_M, stop_on_sight: bool = False, drive: bool = True,
                 unseen_m: float = math.inf):
        if direction not in (1, -1):
            raise ValueError('direction must be +1 or -1')
        if min(timeout_s, max_run_m, max_step_m, min_step_m) <= 0 or margin_m < 0 or min_step_m > max_step_m:
            raise ValueError('measurement parameters out of range')
        self.direction, self.timeout_s, self.max_run_m = direction, timeout_s, max_run_m
        self.max_step_m, self.min_step_m, self.margin_m = max_step_m, min_step_m, margin_m
        # stop_on_sight: a wall already in the scan IS the measurement: end at once ('wall_seen'), no driving.
        # drive False: never send a step; with nothing in sight the run ends 'not_seen' (no distance).
        self.stop_on_sight, self.drive = stop_on_sight, drive
        # nothing in sight ahead: the map is known free only this far (merger no_return_range), a longer step is refused by
        # the planner (every 7-robot run of 2026-12-21: the first 12 m step 'no Nav2 path', 5 s lost, then 6 m)
        self.unseen_m = unseen_m
        self.t0 = self.u0 = None
        self.u_last = self.free_last = None
        self.why = None                       # why it ended; None while running
        self.steps = []
        # step cap: max_step_m, halved after every refused / failed step (r3b depot run 2026-12-20: with nothing in
        # sight ahead the 8 m step went into map cells SLAM had not marked free; Nav2 refused it twice, unchanged),
        # back to max_step_m after a step succeeds; below min_step_m the run ends 'blocked' (lower bound)
        self.cap = max_step_m

    def start(self, t: float, u: float):
        self.t0, self.u0, self.u_last = t, u, u

    @property
    def done(self) -> bool:
        return self.why is not None

    def travelled(self, u: float) -> float:
        return max(0.0, self.direction * (u - self.u0))

    def step(self, t: float, u_now: float, free_m: float):
        """Next target u, or None when the run ends now."""
        if self.done:
            return None
        if self.t0 is None:
            raise RuntimeError('start() first')
        self.u_last, self.free_last = u_now, free_m
        if t - self.t0 >= self.timeout_s:
            return self._end('timeout')
        if self.stop_on_sight and math.isfinite(free_m):
            return self._end('wall_seen')
        if not self.drive:
            return self._end('not_seen')
        left = self.max_run_m - self.travelled(u_now)
        if left < self.min_step_m:
            return self._end('max_run')
        step = min((free_m if math.isfinite(free_m) else self.unseen_m) - self.margin_m, self.cap, left)
        if step < self.min_step_m:
            return self._end('space_ends')
        target = u_now + self.direction * step
        self.steps.append({'t': round(t, 2), 'u': round(u_now, 3), 'free_m': None if not math.isfinite(free_m)
                           else round(free_m, 3), 'target_u': round(target, 3)})
        return target

    def step_result(self, result: str):
        """Outcome of the last step's goal: SUCCEEDED resets the step cap; anything else halves it (the next step
        is shorter, never the same refused goal again); a cap below min_step_m ends the run 'blocked'."""
        if self.done:
            return
        if result == 'SUCCEEDED':
            self.cap = self.max_step_m
            return
        last = self.steps[-1] if self.steps else None
        length = abs(last['target_u'] - last['u']) if last else self.cap
        self.cap = 0.5 * length
        if self.cap < self.min_step_m:
            self._end('blocked')

    def tick(self, t: float):
        """Timeout check while a step is being driven (the robot is not idle). True if the run just ended."""
        if not self.done and self.t0 is not None and t - self.t0 >= self.timeout_s:
            self._end('timeout')
            return True
        return False

    def cancel(self, why: str = 'cancelled'):
        if not self.done:
            self._end(why)

    def _end(self, why):
        self.why = why
        return None

    def distance(self):
        """d_front (forward) or d_back (backward) from the latest reading; None if nothing finite was ever read."""
        if self.u_last is None or self.free_last is None or not math.isfinite(self.free_last):
            return None
        if self.direction > 0:
            return self.free_last
        return self.travelled(self.u_last) + self.free_last

    def result(self) -> dict:
        d = self.distance()
        return {'direction': self.direction, 'why': self.why, 'distance_m': None if d is None else round(d, 3),
                'lower_bound': self.why in ('timeout', 'cancelled', 'max_run', 'not_seen', 'blocked'),
                'travelled_m': None if self.u_last is None else round(self.travelled(self.u_last), 3),
                'steps': self.steps}


DEFAULT_REVERSE_HOLD_S = 3.0     # PROVISIONAL [sim s]: a reverse creep that has moved and then found no room for
#                                  this long has reached the end of the free space (one SLAM update interval is 2 s)
NO_ROOM_S = {-1: 10.0, 1: 25.0}  # PROVISIONAL [sim s]: a creep that never got room and sees no change for this long ends
#                                  'no_room' (fastsim 2026-12-22: column 0.8 m from the rear wall, robots 6/7 waited the
#                                  whole 150 s timeout and the division waited for them). Forward: the robots in front
#                                  leave one after the other, so it takes longer until the last one gets room
REVERSE_MOVED_M = 0.05           # [m] below this the creep has not started moving (odometry noise)


class TrainCreep:
    """Start-up creep out of the column (strategy sector_division, owner 2026-12-20: "all move together"):
    direction -1 for the rear group (robots 6/7 back out at t = 0), +1 for robots 2-5 (they follow the leader at
    t = 0). Closed loop on the LIVE raw scan (teammates included, so each robot waits for the one in front of it
    and follows it as it clears): drive at logic.CREEP_SPEED while the free travel in the direction exceeds the
    ultrasonic stopping margin (logic.creep_margin); stop when it does not. Ends: 'space_ends' (has moved, then no
    room for hold_s), 'no_room' (never moved, nothing changes for NO_ROOM_S), 'region_reached' (its creep stop), 'max_run' (moved max_m),
    'timeout' (timeout_s; also when
    it never got room). The command goes through the
    normal safety chain (cmd_vel -> twist_stamper -> separation guard -> ultrasonic supervisor)."""

    def __init__(self, max_m: float = DEFAULT_MAX_RUN_M, timeout_s: float = DEFAULT_RUN_TIMEOUT_S,
                 hold_s: float = DEFAULT_REVERSE_HOLD_S, margin_m: float = None, speed: float = logic.CREEP_SPEED,
                 direction: int = -1, keep_clear_m: float = None, turn_room_m: float = 0.0):
        if min(max_m, timeout_s, hold_s, speed) <= 0 or direction not in (1, -1):
            raise ValueError('creep parameters out of range')
        if keep_clear_m is not None and keep_clear_m < 0:
            raise ValueError('keep_clear_m must be >= 0')
        if turn_room_m < 0:
            raise ValueError('turn_room_m must be >= 0')
        self.turn_room_m = turn_room_m
        self.direction = direction
        self.max_m, self.timeout_s, self.hold_s, self.speed = max_m, timeout_s, hold_s, speed
        self.margin_m = logic.creep_margin(speed) if margin_m is None else margin_m
        # reverse creep only: stop with at least keep_clear_m free behind (wall or teammate). Night run 2026-12-21
        # (rtf 0.1): robot7 reversed to 0.43 m from the rear wall with robot6 0.5 m in front of it; its nudge needs
        # 0.7 m, so it was boxed in for the rest of the run (17 goals 'no Nav2 path').
        if keep_clear_m is not None and direction < 0:
            self.margin_m = max(self.margin_m, keep_clear_m)
        self.t0 = self.blocked_since = self.why = self.wall_since = None
        self.no_room = None                    # (t, free) since when the free distance has not changed

    def step(self, t: float, moved_m: float, free_behind_m: float, stop_left_m: float = None, fixed_m: float = math.inf):
        """Linear velocity to command now (sign = direction, 0.0 = hold), or None when the creep has ended.
        free_behind_m: free travel in the creep's direction (the name is from the reverse case). stop_left_m:
        distance still to go to the robot's creep stop (its region, sector_division.DivisionPlan.creep_stops);
        <= 0 ends the creep 'region_reached'; None = no stop.
        fixed_m: free travel up to the next thing that is no teammate. It will not drive away, so turn_room_m is kept in front of it. n7_fast3
        2026-12-25: robot3 stopped 0.43 m before a rack, tried for 35 s to turn there and passed its corner with 0.05 m; 12 of 17 starts in the
        factory ended like that."""
        if self.why is not None:
            return None
        if stop_left_m is not None and stop_left_m <= 0.0:
            self.why = 'region_reached'
            return None
        if self.t0 is None:
            self.t0 = t
        if t - self.t0 >= self.timeout_s:
            self.why = 'timeout'
            return None
        if moved_m >= self.max_m:
            self.why = 'max_run'
            return None
        self.wall_since = None if fixed_m > self.turn_room_m else t if self.wall_since is None else self.wall_since
        if free_behind_m - self.margin_m > REVERSE_MOVED_M and self.wall_since is None:
            self.blocked_since = None
            return self.direction * self.speed
        if self.blocked_since is None:
            self.blocked_since = t
        if moved_m >= REVERSE_MOVED_M and t - self.blocked_since >= self.hold_s:
            self.why = 'space_ends'
            return None
        if self.wall_since is not None and t - self.wall_since >= self.hold_s:       # it started there: no teammate will drive out of the way
            self.why = 'space_ends' if moved_m >= REVERSE_MOVED_M else 'no_room'
            return None
        if moved_m < REVERSE_MOVED_M:
            if self.no_room is None or abs(free_behind_m - self.no_room[1]) > 0.1:
                self.no_room = (t, free_behind_m)
            elif t - self.no_room[0] >= NO_ROOM_S[self.direction]:
                self.why = 'no_room'
                return None
        return 0.0


ReverseCreep = TrainCreep        # the rear robots' creep (direction -1, the default)
