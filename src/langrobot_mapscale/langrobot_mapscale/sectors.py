"""Leader-assigned angular sectors for strategy:=sector (pure, no ROS).

The leader divides the plane around the formation into n unbounded angular sectors of equal width, centred on the
formation centre and measured from the leader's heading: sector 0 is centred straight ahead, the others at multiples of
360/n degrees (positive = left, counter-clockwise). Robots are mapped to sectors by the direction of their slot as seen
from the formation centre (Hungarian assignment on the angle difference), so the mapping works for any formation and
any team size. Nothing here uses world bounds, a map or ground truth: only the start poses (the one documented prior).
"""
import math

import numpy as np
from scipy.optimize import linear_sum_assignment


def wrap(a: float) -> float:
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def sector_name(centre_rad: float) -> str:
    """FRONT, BACK, LEFT, RIGHT, FRONT-LEFT, ... from a sector's centre direction (formation frame, left positive):
    within 22.5 deg of ahead / behind, then 45 deg bands either side of the left / right axis."""
    deg = math.degrees(wrap(centre_rad))
    mag, side = abs(deg), 'LEFT' if deg > 0 else 'RIGHT'
    if mag < 22.5:
        return 'FRONT'
    if mag > 157.5:
        return 'BACK'
    if mag < 67.5:
        return f'FRONT-{side}'
    if mag < 112.5:
        return side
    return f'BACK-{side}'


def formation_frame(poses: list, leader: int) -> tuple:
    """(cx, cy, heading): centre = mean of the occupied slots' positions, heading = the leader's yaw."""
    xy = np.asarray([p[:2] for p in poses], float)
    cx, cy = xy.mean(axis=0)
    return float(cx), float(cy), float(poses[leader][2])


def sector_centres(n: int) -> list:
    """Centre directions [rad] of n equal sectors, formation frame, sector 0 straight ahead."""
    return [wrap(2 * math.pi * k / n) for k in range(n)]


def sector_index(x: float, y: float, frame: tuple, n: int) -> int:
    """Index of the sector that contains point (x, y) (map frame). The formation centre itself is in sector 0."""
    cx, cy, heading = frame
    if math.hypot(x - cx, y - cy) < 1e-9:
        return 0
    rel = wrap(math.atan2(y - cy, x - cx) - heading)
    width = 2 * math.pi / n
    return int(math.floor((rel + width / 2) / width)) % n


def sector_indices(x, y, frame: tuple, n: int):
    """sector_index for arrays of points (numpy), e.g. every cell of a map (eval/sector_report.py)."""
    cx, cy, heading = frame
    rel = np.arctan2(np.asarray(y) - cy, np.asarray(x) - cx) - heading
    rel = np.arctan2(np.sin(rel), np.cos(rel))
    width = 2 * math.pi / n
    out = np.floor((rel + width / 2) / width).astype(int) % n
    return np.where((np.asarray(x) == cx) & (np.asarray(y) == cy), 0, out)


def assign(poses: list, leader: int) -> dict:
    """Robot index -> sector index, by slot direction (Hungarian on the absolute angle difference to the sector
    centres). The leader's own direction is taken as straight ahead (0), so the leader always gets the front sector
    when it can: its slot direction from the centre is not defined for every formation (e.g. a centred leader)."""
    n = len(poses)
    frame = formation_frame(poses, leader)
    cx, cy, heading = frame
    dirs = []
    for i, p in enumerate(poses):
        if i == leader or math.hypot(p[0] - cx, p[1] - cy) < 1e-6:
            dirs.append(0.0)
        else:
            dirs.append(wrap(math.atan2(p[1] - cy, p[0] - cx) - heading))
    centres = sector_centres(n)
    cost = np.array([[abs(wrap(d - c)) for c in centres] for d in dirs])
    cost[leader, 0] -= 1e-6                     # tie-break: the leader takes the front
    rows, cols = linear_sum_assignment(cost)
    return {int(r): int(c) for r, c in zip(rows, cols, strict=False)}


def plan(poses: list, leader: int, names: list) -> dict:
    """The leader's sector assignment, as published on /team/sectors and recorded in the manifest."""
    n = len(poses)
    frame = formation_frame(poses, leader)
    width = 2 * math.pi / n
    by_robot = assign(poses, leader)
    sectors = []
    for k, c in enumerate(sector_centres(n)):
        robot = next(names[i] for i, s in by_robot.items() if s == k)
        sectors.append({'index': k, 'robot': robot, 'name': sector_name(c),
                        'centre_deg': round(math.degrees(c), 3),
                        'from_deg': round(math.degrees(wrap(c - width / 2)), 3),
                        'to_deg': round(math.degrees(wrap(c + width / 2)), 3)})
    return {'centre': [round(frame[0], 4), round(frame[1], 4)], 'heading_rad': round(frame[2], 6),
            'leader': names[leader], 'n': n, 'sectors': sectors,
            'robot_sector': {names[i]: s for i, s in by_robot.items()}}


class SectorState:
    """Which sector each robot works in, and help-mode switching.

    A sector is done when the robots working in it had no reachable frontier in it for done_ticks consecutive
    allocator ticks. sector_done 'help': a robot whose sector is done moves to the nearest unfinished sector
    (smallest angle between the robot's bearing from the formation centre and the sector's centre); 'stop': it stays
    idle. Every switch is returned by update() for the log."""

    def __init__(self, plan_: dict, done_ticks: int, mode: str = 'help'):
        if mode not in ('help', 'stop'):
            raise ValueError(f"sector_done must be 'help' or 'stop', not {mode!r}")
        self.plan, self.done_ticks, self.mode = plan_, int(done_ticks), mode
        self.n = plan_['n']
        self.frame = (plan_['centre'][0], plan_['centre'][1], plan_['heading_rad'])
        self.working = dict(plan_['robot_sector'])          # robot -> sector it takes frontiers from now
        self.empty = {k: 0 for k in range(self.n)}           # consecutive ticks without a reachable frontier
        self.done = set()

    def sector_of(self, x: float, y: float) -> int:
        return sector_index(x, y, self.frame, self.n)

    def allowed(self, robot: str, centroids: list) -> list:
        """Indices of the frontiers (centroids [(x, y), ...]) this robot may take: those in its working sector."""
        s = self.working.get(robot)
        if s is None:
            return []
        return [i for i, c in enumerate(centroids) if self.sector_of(c[0], c[1]) == s]

    def filter(self, robot: str, centroids: list, gains: list, ranked: dict, ok: list, min_gain: float, reach: dict):
        """One idle robot in one allocator tick: returns the offered frontier indices `ok` kept to the robot's working
        sector, and marks reach[sector] True if the robot has a ranked (reachable) frontier with gain >= min_gain in
        its sector. Reachability is judged before other robots' claims: a claimed frontier is still work left."""
        mine = set(self.allowed(robot, centroids))
        s = self.working.get(robot)
        if s is not None:
            reach[s] = reach.get(s, False) or any(i in ranked for i in mine if gains[i] >= min_gain)
        return [i for i in ok if i in mine]

    def update(self, reachable_by_sector: dict, poses: dict) -> list:
        """reachable_by_sector: sector -> True if any robot working in it had a reachable frontier in it this tick
        (only sectors with a working robot are judged). Returns the switches [{robot, from, to, why}]."""
        for s, ok in reachable_by_sector.items():
            self.empty[s] = 0 if ok else self.empty[s] + 1
            if self.empty[s] >= self.done_ticks:
                self.done.add(s)
        switches = []
        if self.mode != 'help':
            return switches
        open_ = self.open_regions()
        for robot, s in sorted(self.working.items()):
            if s is None or s not in self.done:
                continue
            if not open_:
                self.working[robot] = None
                switches.append({'robot': robot, 'from': s, 'to': None, 'why': 'all sectors done'})
                continue
            to = self.nearest_open(poses.get(robot), open_)
            self.working[robot] = to
            switches.append({'robot': robot, 'from': s, 'to': to, 'why': f'sector {s} done'})
        return switches

    def open_regions(self) -> list:
        """Sectors that are not done (help-mode targets)."""
        return [k for k in range(self.n) if k not in self.done]

    def nearest_open(self, pose, open_: list) -> int:
        """The open sector whose centre direction is closest to the robot's bearing from the formation centre
        (pose None: bearing 0); ties go to the lower index."""
        bearing = math.atan2(pose[1] - self.frame[1], pose[0] - self.frame[0]) - self.frame[2] if pose else 0.0
        centres = sector_centres(self.n)
        return min(open_, key=lambda k: (abs(wrap(bearing - centres[k])), k))
