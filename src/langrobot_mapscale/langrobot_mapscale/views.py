"""Has every object been photographed from enough sides for a 3D model, and where should a robot go to complete it? ROS-free
(node: scripts/view_planner.py; the same numbers are checked after the run with the real pictures: eval/pictures_dataset.py).

The outline of everything on the merged map is cut into facets of FACET_M. A facet is READY when at least MIN_PICTURES pictures show it and
the directions they were taken from differ by at least MIN_SPREAD: from one direction only, a distance cannot be measured. A facet that no
sequence of reachable places can make ready (a gap behind a rack) is not POSSIBLE and is not asked for."""
import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

FACET_M = 0.25                          # [m] length of outline per facet
MIN_PICTURES = 3
MIN_SPREAD = math.radians(25.0)         # PROVISIONAL: 0.9 m between two cameras that are 2 m away
MAX_SLANT = math.radians(65.0)          # a surface seen flatter than this does not count
NEAR_M, FAR_M = 0.6, 4.0                # [m] at 4 m one pixel is 12 mm
STOP_SHORT_M = 0.15                     # [m] the line of sight ends this far before the facet: it lies in an occupied cell itself
PLACE_M = 0.5                           # [m] grid of the places that are looked at
PLACE_CLEAR_M, WAY_CLEAR_M = 0.50, 0.32  # [m] room at such a place, and on the way there
HEADINGS = 24
TURN_R_M, TURN_ROOM_M = 0.8, 0.35        # circle a robot needs to turn round, and the room along it (as alloc's goals)
AHEAD_M = 12.0                          # [m] or it leaves straight on, along an aisle, to a place where it can turn
EDGE = math.radians(4.0)                # this much of the picture's edge is not counted on
AWAY_M = 2.0                            # [m] between two places offered at the same time
MIN_GAIN = 4                            # facets (1 m of outline) a place must add
NEW_SIDE = math.radians(8.0)            # a place helps a facet that is photographed often enough only from a direction this far beside the others
SAVE_SIDE = math.radians(5.0)           # the same for a picture that is taken anyway: smaller, so that what a robot was sent for is always saved
BORDER = 12                             # [cells] of unknown kept round the known part of the map


@dataclass(frozen=True)
class Camera:
    """A picture camera on the robot: direction against the robot's heading and horizontal field of view [rad]."""
    yaw: float
    fov: float


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def _known_part(g, step):
    """(part of the grid, its first row, its first column), with a border that no filter here reaches across. The first row and column are multiples
    of step: the grid of the places stays where it is."""
    rows, cols = np.flatnonzero((g >= 0).any(1)), np.flatnonzero((g >= 0).any(0))
    if rows.size == 0:
        return g, 0, 0
    r0, c0 = (max(0, int(v[0]) - BORDER) // step * step for v in (rows, cols))
    return g[r0:int(rows[-1]) + BORDER + 1, c0:int(cols[-1]) + BORDER + 1], r0, c0


class ViewMap:

    def __init__(self, data, res: float, origin):
        """data: occupancy grid (rows x cols; -1 unknown, 0 to 100). Only the part with something known in it is kept: the planner's map is five
        times larger than the hall."""
        self.res = float(res)
        g, r, c = _known_part(np.asarray(data, np.int16), int(round(PLACE_M / self.res)))
        self.origin = (float(origin[0]) + c * self.res, float(origin[1]) + r * self.res)
        self.occ, self.free = g >= 50, (g >= 0) & (g < 50)
        self.blocked = ~self.free                                   # what is unknown is not looked through
        self.clear = ndimage.distance_transform_edt(self.free) * res
        self.xy, self.normal = self._facets()

    def _facets(self):
        """Centres (n x 2) and outward directions [rad] of the facets."""
        edge = self.occ & ndimage.binary_dilation(self.free, np.ones((3, 3), bool))
        r, c = np.nonzero(edge)
        if r.size == 0:
            return np.empty((0, 2)), np.empty(0)
        soft = ndimage.gaussian_filter(self.free.astype(np.float32), 2.0)
        gy, gx = np.gradient(soft)
        x, y = self.origin[0] + (c + 0.5) * self.res, self.origin[1] + (r + 0.5) * self.res
        nx, ny = gx[r, c], gy[r, c]
        side = np.round(np.arctan2(ny, nx) / (math.pi / 4)).astype(int) % 8
        key = np.stack([np.floor(x / FACET_M), np.floor(y / FACET_M), side], 1).astype(int)
        _, inv, n = np.unique(key, axis=0, return_inverse=True, return_counts=True)
        inv = inv.ravel()

        def mean(v):
            return np.bincount(inv, v) / n
        keep = n >= 2                                               # a single cell is noise
        return np.stack([mean(x), mean(y)], 1)[keep], np.arctan2(mean(ny), mean(nx))[keep]

    def visible(self, places):
        """Which facets are seen from which places (k x 2), whatever the camera's direction: (place, facet, slant, bearing), the slant signed
        [rad] (from which side), the bearing the direction from the place to the facet."""
        p = np.asarray(places, float).reshape(-1, 2)
        if len(p) == 0 or len(self.xy) == 0:
            return np.empty(0, int), np.empty(0, int), np.empty(0), np.empty(0)
        out = []
        for a in range(0, len(p), 512):
            q = p[a:a + 512]
            dx, dy = self.xy[None, :, 0] - q[:, None, 0], self.xy[None, :, 1] - q[:, None, 1]
            d2 = dx * dx + dy * dy
            i, f = np.nonzero((d2 >= NEAR_M ** 2) & (d2 <= FAR_M ** 2))
            dx, dy = dx[i, f], dy[i, f]
            slant = wrap(np.arctan2(-dy, -dx) - self.normal[f])
            ok = np.abs(slant) <= MAX_SLANT
            i, f, dx, dy, slant = i[ok], f[ok], dx[ok], dy[ok], slant[ok]
            ok = self._line_of_sight(q[i], dx, dy)
            out.append((i[ok] + a, f[ok], slant[ok], np.arctan2(dy[ok], dx[ok])))
        return tuple(np.concatenate(v) for v in zip(*out, strict=True))

    def _line_of_sight(self, start, dx, dy):
        d = np.hypot(dx, dy)
        n = int(math.ceil(FAR_M / self.res))
        h, w = self.blocked.shape
        ok = np.ones(len(d), bool)
        for b in range(0, len(d), 40000):
            s = slice(b, b + 40000)
            t = np.arange(n)[None, :] * self.res / d[s, None]
            c = np.floor((start[s, 0, None] + dx[s, None] * t - self.origin[0]) / self.res).astype(int)
            r = np.floor((start[s, 1, None] + dy[s, None] * t - self.origin[1]) / self.res).astype(int)
            wall = self.blocked[np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)] & (t <= 1 - STOP_SHORT_M / d[s, None])
            ok[s] = ~wall.any(1)
        return ok

    def seen(self, shots):
        """shots (k x 4): x, y, direction and field of view of every picture -> per facet: number of pictures, smallest and largest slant."""
        n = len(self.xy)
        count, lo, hi = np.zeros(n, int), np.full(n, np.inf), np.full(n, -np.inf)
        s = np.asarray(shots, float).reshape(-1, 4)
        if len(s) and n:
            i, f, slant, bearing = self.visible(s[:, :2])
            ok = np.abs(wrap(bearing - s[i, 2])) <= s[i, 3] / 2
            np.add.at(count, f[ok], 1)
            np.minimum.at(lo, f[ok], slant[ok])
            np.maximum.at(hi, f[ok], slant[ok])
        return count, lo, hi

    def places(self, robots):
        """Places (k x 2) on a PLACE_M grid with room to stand, that a robot at one of robots [(x, y), ...] can drive to."""
        lab, _ = ndimage.label(self.clear >= WAY_CLEAR_M)
        h, w = lab.shape
        reach = np.zeros(lab.max() + 1, bool)
        for x, y in robots:
            c, r = int((x - self.origin[0]) / self.res), int((y - self.origin[1]) / self.res)
            box = lab[max(0, r - 6):r + 7, max(0, c - 6):c + 7]     # a parked robot may stand closer to something
            reach[np.unique(box)] = True
        reach[0] = False
        step = int(round(PLACE_M / self.res))
        r, c = np.mgrid[step // 2:h:step, step // 2:w:step]
        ok = reach[lab[r, c]] & (self.clear[r, c] >= PLACE_CLEAR_M)
        return np.stack([self.origin[0] + (c[ok] + 0.5) * self.res, self.origin[1] + (r[ok] + 0.5) * self.res], 1)


    def can_leave(self, places):
        """(k x HEADINGS) True where a car that stands there with that heading gets away without reversing: with a full turn to one side, now or
        after driving straight on along the aisle."""
        a = np.linspace(0, 2 * math.pi, 48, endpoint=False)
        ring = np.unique(np.round(np.stack([np.sin(a), np.cos(a)], 1) * TURN_R_M / self.res).astype(int), axis=0)
        narrow = self.clear < TURN_ROOM_M
        h, w = narrow.shape
        pad = int(TURN_R_M / self.res) + 2
        big = np.pad(narrow, pad, constant_values=True)
        round_ok = np.ones((h, w), bool)                             # a turning circle fits round this cell
        for dr, dc in ring:
            round_ok &= ~big[pad + dr:pad + dr + h, pad + dc:pad + dc + w]

        def look(grid, x, y, outside):
            c, r = np.floor((x - self.origin[0]) / self.res).astype(int), np.floor((y - self.origin[1]) / self.res).astype(int)
            ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
            return np.where(ok, grid[np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)], outside)
        p, out = np.asarray(places, float).reshape(-1, 2), np.zeros((len(places), HEADINGS), bool)
        t = np.arange(0.0, AHEAD_M, 0.2)
        for k in range(HEADINGS):
            c, s = math.cos(2 * math.pi * k / HEADINGS), math.sin(2 * math.pi * k / HEADINGS)
            x, y = p[:, 0, None] + c * t, p[:, 1, None] + s * t
            turn = look(round_ok, x - s * TURN_R_M, y + c * TURN_R_M, False) | look(round_ok, x + s * TURN_R_M, y - c * TURN_R_M, False)
            shut = np.logical_or.accumulate(look(narrow, x, y, True), axis=1)
            out[:, k] = (turn & ~shut).any(1)
        return out


def ready(count, lo, hi):
    return (count >= MIN_PICTURES) & (np.where(count > 0, hi - lo, 0.0) >= MIN_SPREAD)


class Wanted:
    """Is a picture worth keeping? Yes when it shows a facet that still lacks pictures, or lacks a second direction and is now seen from a new side.
    Before there is a map, everything is kept."""

    def __init__(self):
        self.vm, self.shots = None, []

    def use_map(self, vm: ViewMap):
        self.vm, self.state = vm, vm.seen(self.shots)

    def wants(self, shot) -> bool:
        """shot: x, y, direction and field of view."""
        if self.vm is None:
            return True
        f, slant = self._shows(shot)
        count, lo, hi = (v[f] for v in self.state)
        beside = (slant < lo - SAVE_SIDE) | (slant > hi + SAVE_SIDE)
        wide = np.where(count > 0, hi - lo, 0.0) >= MIN_SPREAD
        return bool(((count < MIN_PICTURES) | (~wide & beside)).any())

    def saved(self, shot):
        """This picture was kept, by whatever robot."""
        self.shots.append(tuple(float(v) for v in shot))
        if self.vm is not None:
            f, slant = self._shows(shot)
            count, lo, hi = self.state
            count[f] += 1
            lo[f], hi[f] = np.minimum(lo[f], slant), np.maximum(hi[f], slant)

    def _shows(self, shot):
        x, y, yaw, fov = shot
        _, f, slant, bearing = self.vm.visible([(x, y)])
        ok = np.abs(wrap(bearing - yaw)) <= fov / 2
        return f[ok], slant[ok]


def plan(vm: ViewMap, shots, cameras, robots, most: int = 12):
    """What is missing and the best places to go. Returns (offers, state): offers [{x, y, yaw, gain, at}], the best first, at least AWAY_M
    apart, each counted without what the ones before it will add; state {facets, possible, ready, left}."""
    count, lo, hi = vm.seen(shots)
    have = ready(count, lo, hi)
    spots = vm.places(robots)
    i, f, slant, bearing = vm.visible(spots)
    n, step, leave = len(vm.xy), 2 * math.pi / HEADINGS, vm.can_leave(spots)

    def headings(bearing):
        """Per camera and heading step: the robot's heading (bin) with which this bearing is in the picture."""
        for cam in cameras:
            k, mid = int((cam.fov / 2 - EDGE) / step), np.round((bearing - cam.yaw) / step).astype(int)
            yield from ((mid + j) % HEADINGS for j in range(-k, k + 1))
    able = np.zeros(len(i), bool)
    for h in headings(bearing):
        able |= leave[i, h]
    i, f, slant, bearing = i[able], f[able], slant[able], bearing[able]
    c2, lo2, hi2 = np.zeros(n, int), np.full(n, np.inf), np.full(n, -np.inf)
    np.add.at(c2, f, 1)
    np.minimum.at(lo2, f, slant)
    np.maximum.at(hi2, f, slant)
    can = have | ready(count + c2, np.minimum(lo, lo2), np.maximum(hi, hi2))
    state = {'facets': n, 'possible': int(can.sum()), 'ready': int((have & can).sum()), 'left': int((can & ~have).sum())}
    # a look helps a facet that lacks pictures, or that would then be seen from a new side
    new_side = (count[f] == 0) | (slant < lo[f] - NEW_SIDE) | (slant > hi[f] + NEW_SIDE)
    use = can[f] & ~have[f] & (new_side | (count[f] < MIN_PICTURES))
    i, f, bearing, worth = i[use], f[use], bearing[use], np.where(new_side[use], 1.0, 0.4)
    alive, offers, hits = np.ones(len(spots), bool), [], list(headings(bearing))
    size = len(spots) * HEADINGS
    while len(offers) < most and len(spots) and hits:
        gain = sum(np.bincount(i * HEADINGS + h, worth, size) for h in hits).reshape(len(spots), HEADINGS)
        gain[~alive] = 0.0
        gain[~leave] = 0.0
        p, h = np.unravel_index(int(gain.argmax()), gain.shape)
        if gain[p, h] < MIN_GAIN:
            break
        mine = i == p
        got = np.unique(np.concatenate([f[mine & (b == h)] for b in hits]))
        offers.append({'x': round(float(spots[p, 0]), 3), 'y': round(float(spots[p, 1]), 3),
                       'yaw': round(float(wrap(h * step)), 4), 'gain': round(float(gain[p, h]), 1),
                       'at': [round(float(v), 2) for v in vm.xy[got].mean(0)]})
        alive &= np.hypot(*(spots - spots[p]).T) >= AWAY_M
        worth = np.where(np.isin(f, got), 0.0, worth)
    return offers, state
