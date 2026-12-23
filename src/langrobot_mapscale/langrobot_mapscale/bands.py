"""Band division for strategy:=bands (pure, no ROS). UNVERIFIED IN GAZEBO.

The formation leader divides the plane among the robots of an assembled column, rear to front, while the column
drives forward on its centre line (owner's design, docs/features/sector-division.md, 2026-12-20).

Formation frame: origin = the leader's START position, u = distance along the leader's start heading, v = side (left
> 0, right < 0); the centre line is v = 0. Only the start poses (the one documented prior), the robots' poses and a
free-space test on the merged map are used: no world file, no ground truth, no per-world value.

Groups, rear to front: the back group (the two rear robots, or the one follower when there is only one), then pairs
from the rear (a single leftover follower, the front-most, is a group of its own), then the leader.

  start   cut b0 = u of the front-most robot of the back group at its start; the back group gets {u < b0} (a pair
          splits it into left v >= 0 and right v < 0) and is released at once.
  advance the convoy (leader + groups not yet released) drives forward on the centre line as a train: the leader by
          step_m, clipped to the farthest centre-line point the merged map shows as free (contiguous from the
          leader); the k-th robot behind the leader gets the leader's target - max(its start offset, k * train_gap_m)
          (a follower that this would send backwards or less than min_advance_m waits). The allocator sends a
          follower only when the robot ahead drives and is train_gap_m ahead of it, so the column leaves together
          one after the other and opens to train_gap_m.
          It ends when the leader's convoy goal has a result, or the leader made no progress for timeout_s.
  peel    u_L = the leader's u now, m = groups still in the convoy, leader included: b_new = b_prev + (u_L - b_prev)/m.
          The rear-most group in the convoy gets {b_prev <= u < b_new} and is released.
  blocked the leader advanced less than min_advance_m (or its clipped target is less than that ahead): every group
          left is peeled at once with the same rule over the stretch it has (equal bands).
  front   when no group is left the leader takes {u >= last cut}, both sides.

After the last peel every point of the plane is in exactly one region (regions are open sideways; BACK is open to the
rear and FRONT ahead). A frontier belongs to the region that contains its centroid. Region ids are the owner's index
in the name list, so they fit sectors.SectorState's bookkeeping; help mode (a region with no reachable frontier for
done_ticks ticks) is sectors.SectorState.update, reused through BandState.
"""
import math

import sectors

DEFAULT_STEP_M = 8.0              # owner's prompt: = the allocator's view_distance (alloc.explore_params); not tuned
DEFAULT_MIN_ADVANCE_M = 1.0       # owner's prompt
DEFAULT_ADVANCE_TIMEOUT_S = 60.0  # [sim s] owner's prompt
DEFAULT_TRAIN_GAP_M = 3.0         # [m] interrobot.py route reservation: two passes of a point within R_RES 0.9 m
#                                   must be T_WIN 8 s apart at V_RES 0.25 m/s, i.e. a gap of 8 * 0.25 + 0.9 = 2.9 m
PAIR_RIGHT = ('higher', 'lower')  # which robot of a pair takes the right half (v < 0)
PROGRESS_EPS_M = 0.1              # [m] leader u increase that counts as progress (well above pose jitter, ~0.01 m)
CLIP_STEP_M = 0.1                 # [m] sample spacing on the centre line (2 cells of the 0.05 m merged map)


class Frame:
    """Formation frame of the leader's start pose (x0, y0, heading)."""

    def __init__(self, x0: float, y0: float, heading: float):
        self.x0, self.y0, self.h = float(x0), float(y0), float(heading)
        self.c, self.s = math.cos(self.h), math.sin(self.h)

    def uv(self, x: float, y: float) -> tuple:
        dx, dy = x - self.x0, y - self.y0
        return dx * self.c + dy * self.s, -dx * self.s + dy * self.c

    def xy(self, u: float, v: float) -> tuple:
        return self.x0 + u * self.c - v * self.s, self.y0 + u * self.s + v * self.c

    def to_json(self) -> dict:
        return {'x0': round(self.x0, 6), 'y0': round(self.y0, 6), 'heading_rad': round(self.h, 6)}


def in_region(u: float, v: float, r: dict) -> bool:
    """Region r = {u_min (None = -inf), u_max (None = +inf, exclusive), side: left | right | both}."""
    if r['u_min'] is not None and u < r['u_min']:
        return False
    if r['u_max'] is not None and u >= r['u_max']:
        return False
    return r['side'] == 'both' or (r['side'] == 'left') == (v >= 0.0)


def distance_to_region(u: float, v: float, r: dict) -> float:
    """Euclidean distance (formation frame) from (u, v) to region r; 0 inside."""
    du = 0.0
    if r['u_min'] is not None and u < r['u_min']:
        du = r['u_min'] - u
    elif r['u_max'] is not None and u >= r['u_max']:
        du = u - r['u_max']
    dv = 0.0 if r['side'] == 'both' or (r['side'] == 'left') == (v >= 0.0) else abs(v)
    return math.hypot(du, dv)


def make_groups(followers_rear_first: list) -> list:
    """Groups rear to front from the followers sorted rear first: back group (2 robots, or 1), then pairs from the
    rear; an odd follower left at the front is a group of its own."""
    f = list(followers_rear_first)
    if not f:
        return []
    k = 2 if len(f) >= 2 else 1
    groups = [f[:k]]
    rest = f[k:]
    groups += [rest[i:i + 2] for i in range(0, len(rest), 2)]
    return groups


def sides(group: list, index: dict, pair_right: str = 'higher') -> dict:
    """Robot -> side of a group: a single robot takes both sides; in a pair the higher-numbered robot (index[name])
    takes the right half (v < 0) when pair_right is 'higher', else the lower-numbered one."""
    if pair_right not in PAIR_RIGHT:
        raise ValueError(f'band_pair_right must be one of {PAIR_RIGHT}, not {pair_right!r}')
    if len(group) == 1:
        return {group[0]: 'both'}
    lo, hi = sorted(group, key=lambda r: index[r])
    right, left = (hi, lo) if pair_right == 'higher' else (lo, hi)
    return {left: 'left', right: 'right'}


def region_name(base: str, side: str) -> str:
    return base if side == 'both' else f'{base}-{side.upper()}'


def clip_target(u_now: float, step_m: float, is_free) -> float:
    """Farthest u in [u_now, u_now + step_m] such that every centre-line sample from u_now (exclusive) up to it is free
    (is_free(u) on the centre line, v = 0). The robot's own position counts as free. Returns u_now if the first sample
    ahead is not free."""
    best, k = u_now, 1
    while True:
        u = u_now + min(k * CLIP_STEP_M, step_m)
        if not is_free(u):
            return best
        best = u
        if u >= u_now + step_m - 1e-9:
            return best
        k += 1


class BandMap:
    """The frame and the regions (robot -> region) published on /team/bands; enough to place a point."""

    def __init__(self, frame: Frame, regions: dict):
        self.frame, self.regions = frame, regions

    def region_of(self, x: float, y: float):
        """Name of the robot whose region contains (x, y) (map frame), or None (still the convoy's, not divided)."""
        u, v = self.frame.uv(x, y)
        for robot, r in self.regions.items():
            if in_region(u, v, r):
                return robot
        return None

    @staticmethod
    def from_json(d: dict) -> 'BandMap':
        f = d['frame']
        return BandMap(Frame(f['x0'], f['y0'], f['heading_rad']), {k: dict(v) for k, v in d['regions'].items()})


class BandPlan:
    """The leader's state machine. Feed it update() once per tick (sim time, every robot's pose, a centre-line free
    test) and on_leader_result() when the leader's convoy goal of an advance ends. to_json() is /team/bands."""

    def __init__(self, start_poses: list, leader: int, names: list, step_m: float = DEFAULT_STEP_M,
                 min_advance_m: float = DEFAULT_MIN_ADVANCE_M, timeout_s: float = DEFAULT_ADVANCE_TIMEOUT_S,
                 pair_right: str = 'higher', train_gap_m: float = DEFAULT_TRAIN_GAP_M):
        if step_m <= 0 or min_advance_m < 0 or timeout_s <= 0 or train_gap_m < 0:
            raise ValueError(f'band parameters out of range: step {step_m}, min advance {min_advance_m}, '
                             f'timeout {timeout_s}, train gap {train_gap_m}')
        self.train_gap_m = float(train_gap_m)
        if pair_right not in PAIR_RIGHT:
            raise ValueError(f'band_pair_right must be one of {PAIR_RIGHT}, not {pair_right!r}')
        if len(start_poses) != len(names):
            raise ValueError('one start pose per robot name')
        self.names, self.index = list(names), {n: i for i, n in enumerate(names)}
        self.leader = names[leader]
        lp = start_poses[leader]
        self.frame = Frame(lp[0], lp[1], lp[2])
        self.u_start = {n: self.frame.uv(p[0], p[1])[0] for n, p in zip(names, start_poses, strict=True)}
        followers = sorted((n for n in names if n != self.leader), key=lambda n: (self.u_start[n], self.index[n]))
        self.groups = make_groups(followers)
        self.offset = {n: self.u_start[self.leader] - self.u_start[n] for n in names}
        self.step_m, self.min_advance_m, self.timeout_s = float(step_m), float(min_advance_m), float(timeout_s)
        self.pair_right = pair_right
        self.phase, self.advance = 'WAIT_START', 0
        self.pending = []                   # groups still in the convoy, rear-most first
        self.cuts, self.regions, self.targets, self.events = [], {}, {}, []
        self.target_u = self.u_adv_start = self.best_u = self.t_progress = None
        self.leader_result = None

    # ------------------------------------------------------------ queries
    def convoy(self) -> list:
        """Robots still in the convoy, front to back (leader first)."""
        if self.phase == 'DONE':
            return []
        members = [r for g in (self.groups if self.phase == 'WAIT_START' else self.pending) for r in g]
        return [self.leader] + sorted(members, key=lambda n: self.offset[n])

    def band_map(self) -> BandMap:
        return BandMap(self.frame, self.regions)

    def to_json(self, t: float = None) -> dict:
        return {'t': None if t is None else round(t, 2), 'phase': self.phase, 'advance': self.advance,
                'leader': self.leader, 'frame': self.frame.to_json(), 'cuts': [round(b, 3) for b in self.cuts],
                'regions': self.regions, 'convoy': self.convoy(),
                'targets': {r: [round(v, 3) for v in xyz] for r, xyz in self.targets.items()},
                'params': {'band_step_m': self.step_m, 'band_min_advance_m': self.min_advance_m,
                           'band_advance_timeout_s': self.timeout_s, 'band_pair_right': self.pair_right,
                           'band_train_gap_m': self.train_gap_m},
                'events': self.events}

    # ------------------------------------------------------------ events
    def _event(self, t, kind, **kw):
        self.events.append(dict(kw, t=round(t, 2), event=kind))

    def _release(self, t, group, u_min, u_max, base):
        for robot, side in sides(group, self.index, self.pair_right).items():
            self.regions[robot] = {'id': self.index[robot], 'robot': robot, 'name': region_name(base, side),
                                   'u_min': None if u_min is None else round(u_min, 3),
                                   'u_max': None if u_max is None else round(u_max, 3), 'side': side}
            self.targets.pop(robot, None)
            r = self.regions[robot]
            self._event(t, 'release', robot=robot, region=r['name'], u_min=r['u_min'], u_max=r['u_max'], side=side)

    def _front(self, t):
        u_min = self.cuts[-1] if self.cuts else None
        self._release(t, [self.leader], u_min, None, 'FRONT')
        self.targets, self.phase, self.target_u = {}, 'DONE', None

    def _peel_one(self, t, u_leader):
        b_prev, m = self.cuts[-1], len(self.pending) + 1
        b_new = b_prev + (max(u_leader, b_prev) - b_prev) / m
        self.cuts.append(b_new)
        self._event(t, 'cut', index=len(self.cuts) - 1, u=round(b_new, 3), u_leader=round(u_leader, 3), groups=m)
        group = self.pending.pop(0)
        self._release(t, group, b_prev, b_new, f'BAND{len(self.cuts) - 1}')

    def on_leader_result(self, advance: int, result: str):
        """The leader's convoy goal of `advance` ended with `result` (SUCCEEDED, ABORTED, REJECTED, ...)."""
        if advance == self.advance and self.phase == 'ADVANCE':
            self.leader_result = result

    # ------------------------------------------------------------ the state machine
    def start(self, t: float):
        """Team start: the first cut and the back group, then the first advance (or the front at once)."""
        if self.phase != 'WAIT_START':
            return
        self._event(t, 'start', groups=[list(g) for g in self.groups], leader=self.leader)
        if not self.groups:                     # n = 1: the leader takes the whole plane
            self._front(t)
            return
        back = self.groups[0]
        b0 = max(self.u_start[r] for r in back)
        self.cuts = [b0]
        self._event(t, 'cut', index=0, u=round(b0, 3), u_leader=round(self.u_start[self.leader], 3), groups=None)
        self._release(t, back, None, b0, 'BACK')
        self.pending = [list(g) for g in self.groups[1:]]
        if not self.pending:
            self._front(t)
            return
        self.phase = 'ADVANCE'
        self.advance = 1

    def update(self, t: float, poses: dict, is_free) -> bool:
        """One tick. poses: robot -> (x, y, yaw) map frame; is_free(u): centre-line point at u is free on the merged
        map (called only when a new advance needs its target). Returns True if the published state changed."""
        if self.phase != 'ADVANCE' or self.leader not in poses:
            return False
        n_events, old_targets = len(self.events), dict(self.targets)
        u_lead = self.frame.uv(*poses[self.leader][:2])[0]
        if self.target_u is None:
            self._begin_advance(t, u_lead, poses, is_free)
        else:
            why = None
            if self.leader_result is not None:
                why = f'leader goal {self.leader_result}'
            elif u_lead > self.best_u + PROGRESS_EPS_M:
                self.best_u, self.t_progress = u_lead, t
            elif t - self.t_progress > self.timeout_s:
                why = f'no progress for {self.timeout_s:.0f} s'
            if why is not None:
                self._end_advance(t, u_lead, why)
        return len(self.events) != n_events or self.targets != old_targets

    def _begin_advance(self, t, u_lead, poses, is_free):
        u_t = clip_target(u_lead, self.step_m, is_free)
        self.u_adv_start, self.best_u, self.t_progress, self.leader_result = u_lead, u_lead, t, None
        if u_t - u_lead < self.min_advance_m:
            self._event(t, 'blocked', advance=self.advance, u_leader=round(u_lead, 3), u_target=round(u_t, 3),
                        why='clipped target closer than band_min_advance_m')
            self._peel_all(t, u_lead)
            return
        self.target_u = u_t
        self.targets = {}
        for k, r in enumerate(self.convoy()):
            u_r = u_t - max(self.offset[r], k * self.train_gap_m)
            here = self.frame.uv(*poses[r][:2])[0] if r in poses else None
            if r != self.leader and (here is None or u_r - here < self.min_advance_m):
                continue                        # would send the follower backwards or nowhere: it waits
            x, y = self.frame.xy(u_r, 0.0)
            self.targets[r] = (x, y, self.frame.h)
        self._event(t, 'advance_start', advance=self.advance, u_leader=round(u_lead, 3), u_target=round(u_t, 3),
                    convoy=self.convoy(), targets=sorted(self.targets))

    def _end_advance(self, t, u_lead, why):
        self._event(t, 'advance_end', advance=self.advance, u_leader=round(u_lead, 3), why=why,
                    advanced_m=round(u_lead - self.u_adv_start, 3))
        self.targets, self.target_u = {}, None
        if u_lead - self.u_adv_start < self.min_advance_m:
            self._event(t, 'blocked', advance=self.advance, u_leader=round(u_lead, 3),
                        why='leader advanced less than band_min_advance_m')
            self._peel_all(t, u_lead)
            return
        self._peel_one(t, u_lead)
        if not self.pending:
            self._front(t)
            return
        self.advance += 1

    def _peel_all(self, t, u_lead):
        while self.pending:
            self._peel_one(t, u_lead)
        self._front(t)


class BandState(sectors.SectorState):
    """sectors.SectorState for bands: the same done / help bookkeeping (update()), with regions that appear as the
    leader releases them. Region id = the owner's index in the name list."""

    def __init__(self, names: list, done_ticks: int, mode: str = 'help'):
        if mode not in ('help', 'stop'):
            raise ValueError(f"sector_done must be 'help' or 'stop', not {mode!r}")
        self.names, self.done_ticks, self.mode = list(names), int(done_ticks), mode
        self.n = len(names)
        self.working, self.empty, self.done = {}, {k: 0 for k in range(self.n)}, set()
        self.map = None

    def set_map(self, band_map: BandMap) -> list:
        """New /team/bands: robots released since the last one start working in their own region. Returns them."""
        self.map = band_map
        new = [r for r in band_map.regions if r not in self.working]
        for r in new:
            self.working[r] = band_map.regions[r]['id']
        return new

    def sector_of(self, x: float, y: float):
        if self.map is None:
            return None
        robot = self.map.region_of(x, y)
        return None if robot is None else self.map.regions[robot]['id']

    def open_regions(self) -> list:
        if self.map is None:
            return []
        return sorted(r['id'] for r in self.map.regions.values() if r['id'] not in self.done)

    def nearest_open(self, pose, open_: list) -> int:
        """The open region closest to the robot (formation-frame distance); ties go to the lower id."""
        by_id = {r['id']: r for r in self.map.regions.values()}
        if pose is None:
            return min(open_)
        u, v = self.map.frame.uv(pose[0], pose[1])
        return min(open_, key=lambda k: (distance_to_region(u, v, by_id[k]), k))
