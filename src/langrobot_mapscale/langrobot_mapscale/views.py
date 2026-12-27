"""Has every object been photographed enough for a 3D model, and where should a robot go to complete it? ROS-free
(node: scripts/view_planner.py; the same numbers are checked after the run with the real pictures: eval/pictures_dataset.py).

The outline of everything on the merged map is cut into facets of FACET_M, the open floor into squares of FLOOR_M. What a facet needs to be READY is a Rule:
  one_side     2 pictures from anywhere, a square of floor 1. Enough where every pixel has a distance of its own: a depth camera, or the network that looks at
               one picture (langrobot_depth3d). Standard since ADR 0010;
  three_sides  3 pictures and 25 degrees between them, no floor. For methods that measure by comparing pictures: from one direction they see no distance.
A facet that no sequence of reachable places can make ready is not POSSIBLE and is not asked for.

An outer wall reaches higher than a camera close to it sees: 0.35 m above the floor and looking 15 degrees up, it has a wall of 5 m in the picture up to the
top only from 4.5 m on, but a facet is ready from 0.6 to 4 m away. So every facet of the outer walls has a TOP as well (class Tops), one picture from far
enough. In two offline missions (2026-12-26) 7 and 12 % of the outer walls above 3.5 m of the factory were on no picture, most of it in the corners.

A narrow aisle (1 m between a rack and the wall) is no place to stop or turn in: in n7_pictures_front5 a robot that had entered one at an angle stood there for
minutes. It is an AISLE of its own kind: in at one end, straight along, out at the other, photographing on the way. In n7_fast1 nobody went in, and 4 m of the
wall were missing in the 3D model. Its middle may still be unknown: from outside a camera sees 4 to 6 m into it, and in n7_fast2 0.6 m stayed unknown for 400 s.
The robot then drives to the end of what is known, straight ahead, and looks again from there."""
import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

FACET_M = 0.25                          # [m] length of outline per facet
FLOOR_M = 1.0                           # [m] square of open floor
FLOOR_NEAR_M, FLOOR_FAR_M = 1.6, 3.5    # [m] nearer it is below the picture (camera 0.35 m high, 13 deg below the horizon); farther it is seen too flat
FLOOR_FREE = 0.7                        # share of a square that must be free
MAX_SLANT = math.radians(65.0)          # a surface seen flatter than this does not count
NEAR_M, FAR_M = 0.6, 4.0                # [m] at 4 m one pixel is 12 mm
STOP_SHORT_M = 0.15                     # [m] the line of sight ends this far before the facet: it lies in an occupied cell itself
PLACE_M = 0.5                           # [m] grid of the places that are looked at
PLACE_CLEAR_M, WAY_CLEAR_M = 0.50, 0.32  # [m] room at such a place, and on the way there
HEADINGS = 24
TURN_R_M, TURN_ROOM_M = 0.8, 0.35        # circle a robot needs to turn round, and the room along it (as alloc's goals)
NARROW_M = 0.38, 0.60                   # [m] half the width of an aisle that is passed, not stopped in: a path needs 0.28, a place to stand 0.5
AISLE_ROOM_M = 0.35                     # [m] ... and what the straight line through it must have everywhere
AISLE_BESIDE_M = 0.35                   # [m] it ends where open floor lies this close beside the line
AISLE_MIN_M = 2.0                       # [m] known length; a shorter narrow place is a door: everything there is seen from both sides
AISLE_PEEK_M = 1.0                      # [m] ... or so much of it is known and nobody knows what comes then, but both together are AISLE_MIN_M long. Offline
#                                         2026-12-25: 0.9 and 1.9 m were seen from the two ends of a 9 m aisle, and nobody was sent in. 211 late maps of
#                                         recorded runs: 127 more aisles, 103 of them really passable, in the two factories all 27
AISLE_STEP_M = 0.3                      # [m] way between two pictures (picture_step_m of the recorder)
AISLE_BRIDGE_M = 6.0                    # [m] longest unknown piece between two known ends that is taken for one aisle; the camera sees 6 m
AISLE_GUESS = 8.0, 2.0                  # facets per metre of unknown aisle (two walls), and the metres that are counted when nobody knows where it ends
AHEAD_M = 12.0                          # [m] or it leaves straight on, along an aisle, to a place where it can turn
EDGE = math.radians(4.0)                # this much of the picture's edge is not counted on
AWAY_M = 2.0                            # [m] between two places offered at the same time
MIN_GAIN = {'needed': 4,                # facets (1 m of outline) a place must add
            'all': 8}                   # ... when every photo taken in passing is kept: only small rests are left. Offline, 4 missions: 4 trips, with 4
#                                         facets 13.5
FLOOR_WORTH = 2                         # facets a square of floor counts like when a place is chosen: two squares are worth a short trip, and four when every
#                                         photo is kept. With 1, five squares behind the start formation of n7_fast2 stayed without a photo, and the 3D model
#                                         had a hole of 2 m there; with 4 the robots drove up to 8 m for one square at the end (offline 2026-12-24)
TOP_FAR_M = 7.0                         # [m] depth up to which high surfaces are used (far_m of langrobot_depth3d)
TOP_MARGIN_M = 0.3                      # [m] a robot is sent so much farther back: it stops up to 0.2 m beside its goal, and the lens is 0.1 m ahead of it
TOP_EARLY = 0.5                         # a facet's top counts so much while the team still explores: teammates pass there anyway. Offline 2026-12-26, three
#                                         missions: half of what the early trips photographed was later seen in passing
TOP_BEHIND_M = 0.5                      # [m] an outer wall: behind the facet, at most so far, begins what nobody can see
LATE = 0.85                             # share of ready facets from which one square of floor alone is worth saving a photo; before, a teammate passes there
#                                         anyway. Offline, factory, 2 missions: from the start on 564 and 609 instead of 487 and 527 photos
AISLE_MIN_GAIN = 8                      # ... and an aisle: it is the longer way
NEW_SIDE = math.radians(8.0)            # a place helps a facet that is photographed often enough only from a direction this far beside the others
SAVE_SIDE = math.radians(5.0)           # the same for a picture that is taken anyway: smaller, so that what a robot was sent for is always saved
HOLD_S = 2.0                            # [s] a picture waits at most so long for a better one (BestView); 0.9 m at 0.45 m/s
STILL_SEEN = 0.8                        # ... and as long as so much of what it adds is still in sight. With 0.9: 387 pictures of n7_fast3 instead of 371
STANDS_M, STANDS_RAD, REST_S = 0.02, math.radians(1.0), 0.6      # a robot that stands sees nothing better
BORDER = 12                             # [cells] of unknown kept round the known part of the map


@dataclass(frozen=True)
class Rule:
    """What a facet needs. save: a picture must add to so many facets to be worth keeping."""
    pictures: int
    spread: float             # [rad] between the outermost directions
    floor: bool
    save: int = 1
    again: float = 1.0         # so much a facet counts that has a picture already, when it is decided whether a picture is worth keeping
    trip: 'int | None' = None  # pictures that a robot is sent for; those above are taken only when one passes anyway. None: all


RULES = {'one_side': Rule(2, 0.0, True, 3, again=0.34, trip=1),
         'three_sides': Rule(3, math.radians(25.0), False)}        # PROVISIONAL: 0.9 m between two cameras that are 2 m away
STANDARD = 'one_side'


@dataclass(frozen=True)
class Camera:
    """A picture camera on the robot: direction against the robot's heading and horizontal field of view [rad]."""
    yaw: float
    fov: float


@dataclass(frozen=True)
class Tops:
    """How far ahead of the camera, along the direction of the picture, an outer wall must be so that the picture shows its top."""
    near: float               # [m] nearer the top is above the picture
    far: float                # [m] farther the depth of the top is not used


def tops(wall_m: float, lens_m: float, up: float, fov: float, shape) -> 'Tops | None':
    """wall_m: height of the outer walls that is wanted, lens_m: height of the camera, up: [rad] how far it looks up, fov: horizontal, shape: width and
    height of the picture. None when no place shows the top: nothing is asked for (0: no height given)."""
    high = wall_m - lens_m
    if high <= 0.0:
        return None
    steep = up + math.atan(math.tan(fov / 2) * shape[1] / shape[0])         # the upper edge of the picture above the horizon
    near = high / math.tan(steep) if steep < math.pi / 2 else 0.0
    far = (TOP_FAR_M - math.sin(up) * high) / math.cos(up)
    return Tops(max(near, NEAR_M), far) if far > max(near, NEAR_M) + 2 * TOP_MARGIN_M else None


@dataclass(frozen=True)
class Aisle:
    """A narrow aisle in one direction. entry, leave: places on open floor at its two ends, leave None when the far end is not known yet.
    via: the first goal inside, its middle, or the end of what is known."""
    way: np.ndarray           # points every AISLE_STEP_M on its line, n x 2, from the entry on; only as far as something is known of it
    yaw: float
    entry: tuple
    via: tuple
    leave: 'tuple | None'
    unknown_m: float          # [m] of its line


def same_line(a, b, p, off_m=0.6):
    """p lies beside the line from a to b, at most off_m from it (its length does not count)."""
    d = math.dist(a, b)
    return d < 1e-6 or abs((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])) / d <= off_m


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

    def __init__(self, data, res: float, origin, rule: Rule = RULES[STANDARD], tops: 'Tops | None' = None):
        """data: occupancy grid (rows x cols; -1 unknown, 0 to 100). Only the part with something known in it is kept: the planner's map is five
        times larger than the hall. tops: the tops of the outer walls are wanted too."""
        self.rule, self.tops = rule, tops
        self.res = float(res)
        g, r, c = _known_part(np.asarray(data, np.int16), int(round(PLACE_M / self.res)))
        self.origin = (float(origin[0]) + c * self.res, float(origin[1]) + r * self.res)
        self.occ, self.free = g >= 50, (g >= 0) & (g < 50)
        self.blocked = ~self.free                                   # what is unknown is not looked through
        self.clear = ndimage.distance_transform_edt(self.free) * res
        self.wall = ndimage.distance_transform_edt(~self.occ) * res     # to the next thing that is known to stand there
        self.xy, self.normal = self._facets()
        open_floor = self._floor() if rule.floor else np.empty((0, 2))
        outer = np.flatnonzero(self._outer(g < 0)) if tops else np.empty(0, int)
        kind = np.repeat([0, 1, 2], [len(self.xy), len(open_floor), len(outer)])
        self.floor, self.top = kind == 1, kind == 2
        self.xy = np.concatenate([self.xy, open_floor, self.xy[outer]])
        self.normal = np.concatenate([self.normal, np.zeros(len(open_floor)), self.normal[outer]])
        self.need = np.where(kind > 0, 1, rule.pictures)                    # pictures per facet
        self.near = np.array([NEAR_M, FLOOR_NEAR_M, tops.near if tops else 0.0])[kind]
        self.far = np.array([FAR_M, FLOOR_FAR_M, tops.far if tops else 0.0])[kind]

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

    def _outer(self, unknown):
        """Which facets belong to the outer walls: behind them begins the unknown that surrounds the whole map. The inside of a rack is unknown too, but
        its sides enclose it."""
        lab, _ = ndimage.label(np.pad(unknown, 1, constant_values=True))
        around = (lab == lab[0, 0])[1:-1, 1:-1]
        h, w = around.shape
        t = np.arange(self.res, TOP_BEHIND_M + self.res / 2, self.res / 2)
        c = np.floor((self.xy[:, 0, None] - np.cos(self.normal)[:, None] * t - self.origin[0]) / self.res).astype(int)
        r = np.floor((self.xy[:, 1, None] - np.sin(self.normal)[:, None] * t - self.origin[1]) / self.res).astype(int)
        r, c = np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)
        first = np.where(self.occ[r, c], len(t), np.arange(len(t))).min(1, initial=len(t))         # the first cell behind it that is not wall
        ok = first < len(t)
        ok[ok] = around[r[ok, first[ok]], c[ok, first[ok]]]
        return ok

    def _floor(self):
        """Centres of the squares of open floor."""
        n = int(round(FLOOR_M / self.res))
        h, w = (v // n for v in self.free.shape)
        share = self.free[:h * n, :w * n].reshape(h, n, w, n).mean(axis=(1, 3))
        r, c = np.nonzero((share >= FLOOR_FREE) & self.free[n // 2:h * n:n, n // 2:w * n:n])
        return np.stack([self.origin[0] + (c * n + n // 2 + 0.5) * self.res, self.origin[1] + (r * n + n // 2 + 0.5) * self.res], 1)

    def ready(self, count, lo, hi, trips=False):
        """Which facets need nothing more; trips: which are not worth sending a robot any more (Rule.trip)."""
        need = np.minimum(self.need, self.rule.trip) if trips and self.rule.trip else self.need
        return (count >= need) & (self.floor | self.top | (np.where(count > 0, hi - lo, 0.0) >= self.rule.spread))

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
            i, f = np.nonzero((d2 >= self.near ** 2) & (d2 <= self.far ** 2))
            dx, dy = dx[i, f], dy[i, f]
            slant = np.where(self.floor[f], 0.0, wrap(np.arctan2(-dy, -dx) - self.normal[f]))
            ok = np.abs(slant) <= MAX_SLANT
            i, f, dx, dy, slant = i[ok], f[ok], dx[ok], dy[ok], slant[ok]
            ok = self._line_of_sight(q[i], dx, dy)
            out.append((i[ok] + a, f[ok], slant[ok], np.arctan2(dy[ok], dx[ok])))
        return tuple(np.concatenate(v) for v in zip(*out, strict=True))

    def _line_of_sight(self, start, dx, dy):
        d = np.hypot(dx, dy)
        n = int(math.ceil(max(FAR_M, self.far.max(initial=0.0)) / self.res))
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

    def framed(self, places, f, off, half: float, margin: float = 0.0):
        """Is facet f[k], seen from places[k], in a picture whose middle is off[k] beside it? Half the field of view on either side; the top of a wall only when
        the wall is far enough ahead."""
        ok = np.abs(off) <= half
        if self.tops:
            t = np.flatnonzero(ok & self.top[f])
            ok[t] = np.hypot(*(self.xy[f[t]] - places[t]).T) * np.cos(off[t]) >= self.tops.near + margin
        return ok

    def seen(self, shots):
        """shots (k x 4): x, y, direction and field of view of every picture -> per facet: number of pictures, smallest and largest slant."""
        n = len(self.xy)
        count, lo, hi = np.zeros(n, int), np.full(n, np.inf), np.full(n, -np.inf)
        s = np.asarray(shots, float).reshape(-1, 4)
        if len(s) and n:
            i, f, slant, bearing = self.visible(s[:, :2])
            ok = np.zeros(len(f), bool)
            for fov in np.unique(s[:, 3]):
                k = np.flatnonzero(s[i, 3] == fov)
                ok[k] = self.framed(s[i[k], :2], f[k], wrap(bearing[k] - s[i[k], 2]), fov / 2)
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

    def aisles(self):
        """Narrow aisles that a robot can drive into from open floor, each direction for itself: [Aisle]."""
        middle = (self.clear >= NARROW_M[0]) & (self.clear < NARROW_M[1]) & (self.clear >= ndimage.maximum_filter(self.clear, 5) - 1e-6)
        r, c = np.nonzero(middle)
        roomy = self.clear >= NARROW_M[1]
        if r.size == 0 or not roomy.any():
            return []
        beside, near = ndimage.distance_transform_edt(~roomy, return_indices=True)
        n = int(round(PLACE_M / self.res))
        first = np.unique(np.stack([r // n, c // n], 1), axis=0, return_index=True)[1]
        x, y = self.origin[0] + (c[first] + 0.5) * self.res, self.origin[1] + (r[first] + 0.5) * self.res
        a, t = np.radians(np.arange(0.0, 360.0, 1.5)), np.arange(0.0, AHEAD_M, 0.1)
        h, w = self.clear.shape
        cc = np.floor((x[:, None, None] + np.cos(a)[None, :, None] * t - self.origin[0]) / self.res).astype(int)
        rr = np.floor((y[:, None, None] + np.sin(a)[None, :, None] * t - self.origin[1]) / self.res).astype(int)
        inside, rr, cc = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w), np.clip(rr, 0, h - 1), np.clip(cc, 0, w - 1)

        def first_of(what):
            return np.where(what.any(2), what.argmax(2), len(t))
        room = np.where(inside, self.clear[rr, cc], 0.0)
        shut = first_of(~inside | (self.wall[rr, cc] < AISLE_ROOM_M))              # something stands there
        gap = first_of(inside & (room < AISLE_ROOM_M))                             # ... or it is not known whether something does
        out = first_of(inside & (beside[rr, cc] * self.res <= AISLE_BESIDE_M))     # open floor
        half = len(a) // 2
        back = np.roll(out, half, 1)                                               # the way back out of it, behind the robot, is known
        known = np.where((back < len(t)) & (back <= np.roll(np.minimum(shut, gap), half, 1)), np.minimum(np.minimum(out, gap), shut) + back, 0) * 0.1
        dark = np.clip(np.minimum(out, shut) - gap, 0, None) * 0.1                 # floor after the known part that nobody has seen, up to the next thing
        length = np.where(known >= AISLE_PEEK_M, known + dark, known)
        unknown = np.cumsum(room < AISLE_ROOM_M, 2)
        found = []
        whole = (out < len(t)) & (out <= gap) & (out <= shut)
        known = np.where(length >= AISLE_MIN_M, known, 0.0)
        order = np.argsort(-(known.max(1) + 100.0 * (whole & (known > 0)).any(1)))         # those that are known from end to end first
        for i in order:
            best = known[i] * np.where((whole[i] & (known[i] > 0)).any(), whole[i], True)
            if best.max() <= 0.0:
                continue
            for k in self._along(best, room[i], back[i], np.minimum(np.minimum(out[i], gap[i]), shut[i]), half):
                ends = int(back[i, k]), int(out[i, k]), int(gap[i, k]), int(shut[i, k])
                found += self._aisle((x[i], y[i]), a[k], t, *ends, unknown[i, k], rr[i], cc[i], near, k, half, found)
        return found

    @staticmethod
    def _along(known, room, back, ahead, half):
        """The directions (one, or two opposite ones) along the aisle: of the longest lines the one with the most room."""
        for side in (slice(0, half), slice(half, 2 * half)):
            v = known[side]
            if v.max() >= max(AISLE_PEEK_M, known.max() - 0.5):
                k = np.flatnonzero(v >= v.max() - 0.5) + side.start
                yield int(k[np.argmax([min(room[j, :ahead[j] + 1].min(initial=9.0, where=room[j, :ahead[j] + 1] >= AISLE_ROOM_M),
                                           room[(j + half) % (2 * half), :back[j] + 1].min()) for j in k])])

    def _aisle(self, at, yaw, t, back, out, gap, shut, unknown, rr, cc, near, k, half, found):
        """[Aisle] along this line, or [] when it is known already or leads into a wall."""
        ux, uy = math.cos(yaw), math.sin(yaw)
        through = out < len(t) and out <= shut and unknown[min(out, len(t) - 1)] * 0.1 <= AISLE_BRIDGE_M
        if not through and gap >= min(shut, len(t)):
            return []                                                   # a dead end, all of it known
        end = out if through else gap - 1

        def open_floor(k, m):
            """Open floor nearest to the line's end; a little farther out, when that is free, so that the robot has left the aisle."""
            for q in range(m + 1, min(m + 8, len(t))):
                r, c = rr[k, q], cc[k, q]
                if self.wall[r, c] < AISLE_ROOM_M or math.hypot(near[0][r, c] - r, near[1][r, c] - c) * self.res > AISLE_BESIDE_M:
                    break
                m = q
            q = near[0][rr[k, m], cc[k, m]], near[1][rr[k, m], cc[k, m]]
            return float(self.origin[0] + (q[1] + 0.5) * self.res), float(self.origin[1] + (q[0] + 0.5) * self.res)
        s = np.append(np.arange(-t[back], t[max(end, 0)], AISLE_STEP_M), t[max(end, 0)])
        way = np.asarray(at) + s[:, None] * np.array([ux, uy])
        for q in found:                                                 # the same one, seen from another of its cells
            if abs(wrap(q.yaw - yaw)) < math.radians(20.0) and same_line(q.way[0], q.way[-1], way[0]) and math.dist(q.way[0], way[0]) < AISLE_MIN_M:
                return []
        if through and gap > out:
            via = way[len(way) // 2]
        else:                                                           # as far as it is known, where the robot itself has room
            good = [m for m in range(max(gap, 1)) if self.clear[rr[k, m], cc[k, m]] >= NARROW_M[0]]
            via = np.asarray(at) + (t[good[-1]] if good else 0.0) * np.array([ux, uy])
        lost = float(unknown[min(end, len(t) - 1)]) * 0.1 if through else 0.0
        return [Aisle(way, float(wrap(yaw)), open_floor((k + half) % (2 * half), back), (float(via[0]), float(via[1])),
                      open_floor(k, out) if through else None, lost)]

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


class Wanted:
    """Is a picture worth keeping? Yes when it shows enough facets (Rule.save) that still lack pictures, or lack a second direction and are now seen from a
    new side. Before there is a map, everything is kept."""

    def __init__(self):
        self.vm, self.shots = None, []

    def use_map(self, vm: ViewMap):
        self.vm, self.state = vm, vm.seen(self.shots)
        late = len(vm.xy) > 0 and vm.ready(*self.state).mean() >= LATE
        self.worth = np.where(vm.floor & late, vm.rule.save, 1)

    def wants(self, shot) -> bool:
        """shot: x, y, direction and field of view."""
        return self.vm is None or self.value(self.adds(shot)) >= self.vm.rule.save

    def value(self, facets) -> float:
        second = (self.state[0][facets] > 0) & ~self.vm.floor[facets]
        return float((self.worth[facets] * np.where(second, self.vm.rule.again, 1.0)).sum())

    def adds(self, shot):
        """The facets (their numbers) that this picture would help."""
        f, slant = self._shows(shot)
        count, lo, hi = (v[f] for v in self.state)
        beside = (slant < lo - SAVE_SIDE) | (slant > hi + SAVE_SIDE)
        narrow = ~(self.vm.floor | self.vm.top)[f] & (np.where(count > 0, hi - lo, 0.0) < self.vm.rule.spread)
        return f[(count < self.vm.need[f]) | (narrow & beside)]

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
        ok = self.vm.framed(np.full((len(f), 2), (x, y)), f, wrap(bearing - yaw), fov / 2)
        return f[ok], slant[ok]


class BestView:
    """Not the first picture of a camera that shows something new is saved, but the last one before some of it goes out of sight: driving on, the camera
    sees the same and more. Replay of the drives of three Gazebo runs (2026-12-25): 501, 453 and 466 pictures became 371, 336 and 355, and 97.3, 92.1 and
    95.9 instead of 97.8, 92.6 and 95.3 % of the outline are on at least one."""

    def __init__(self, wanted: Wanted, selection, hold_s: float = HOLD_S):
        """selection: pictures.Selection of this camera (the smallest way and turn between two saved pictures)."""
        self.wanted, self.sel, self.hold_s = wanted, selection, hold_s
        self.waits, self.place, self.rests = None, None, 0.0
        self.left_out = 0                                           # pictures that were looked at and not saved

    def offer(self, t: float, place, shot, what=None):
        """A new picture: robot's place (x, y, heading), shot (x, y, direction, field of view), what: anything that belongs to it. Returns the (place, shot,
        what) that is to be saved now, or None. The caller then calls saved()."""
        if self.place is None or math.dist(place[:2], self.place[:2]) > STANDS_M or abs(math.remainder(place[2] - self.place[2], 2 * math.pi)) > STANDS_RAD:
            self.place, self.rests = place, t
        look, best = self.sel.kept.new(*place) and self.sel.looked.wants(*place), None
        self.left_out += look
        if self.waits is not None:
            since, old = self.waits
            had = self.wanted.adds(old[1])
            if self.wanted.value(had) < self.wanted.vm.rule.save:       # a teammate photographed it, or the map changed
                self.waits = None
            elif t - since >= self.hold_s or t - self.rests >= REST_S:
                best = old
            elif look:
                now = self.wanted.adds(shot)
                if np.isin(had, now).mean() < STILL_SEEN:
                    best = old
                elif self.wanted.value(now) >= self.wanted.value(had):
                    self.waits = (since, (place, shot, what))
        elif look and self.wanted.wants(shot):
            self.waits = (t, (place, shot, what))
        if best is not None:
            self.waits = None
        return best

    def saved(self, best):
        self.left_out -= 1
        self.sel.saved(*best[0])
        self.wanted.saved(best[1])


def _worth(vm: ViewMap, seen, have, f, slant, top_worth):
    """What a look at facet f[k] under slant[k] adds to the pictures (seen: ViewMap.seen), in facets; 0: nothing. It helps a facet that lacks pictures, or that
    would then be seen from a new side."""
    count, lo, hi = seen
    new_side = (count[f] == 0) | (slant < lo[f] - NEW_SIDE) | (slant > hi[f] + NEW_SIDE)
    use = ~have[f] & (new_side | (count[f] < vm.need[f]))
    kind = np.where(vm.floor, FLOOR_WORTH, np.where(vm.top, top_worth, 1.0))
    return np.where(use, np.where(new_side, 1.0, 0.4) * kind[f], 0.0)


def still_adds(vm: ViewMap, shots, cameras, goals, top_worth: float = 1.0) -> list:
    """Per goal (x, y, yaw) of a robot that is on its way to a photo: what that photo still adds to shots, counted like the gain of an offer of plan()."""
    goals = np.asarray(goals, float).reshape(-1, 3)
    if not len(goals) or not len(vm.xy):
        return [0.0] * len(goals)
    seen = vm.seen(shots)
    i, f, slant, bearing = vm.visible(goals[:, :2])
    shown = np.zeros(len(f), bool)
    for cam in cameras:
        shown |= vm.framed(goals[i, :2], f, wrap(bearing - goals[i, 2] - cam.yaw), cam.fov / 2 - EDGE)
    worth = _worth(vm, seen, vm.ready(*seen, trips=True), f, slant, top_worth)
    return np.bincount(i, np.where(shown, worth, 0.0), len(goals)).tolist()


def plan(vm: ViewMap, shots, cameras, robots, most: int = 12, soon=(), least: float = MIN_GAIN['needed'],
         top_worth: float = 1.0):
    """What is missing and the best places to go. Returns (offers, state): offers [{x, y, yaw, gain, at}], the best first, at least AWAY_M
    apart, each counted without what the ones before it will add; state {facets, possible, ready, left}.
    soon: photos that robots are on their way to take: they count as taken for the offers, not for the state. least: facets a place must add.
    top_worth: facets that the top of an outer wall counts like.
    state['aisles']: every narrow aisle [{x, y, yaw, gain, at, from [x, y], via [x, y], open}], in at 'from', over 'via', out at (x, y); open: a part of
    the way or its end is not known yet, (x, y) is via, as far as it is known. Those worth it are offers too. Both directions are listed."""
    count, lo, hi = vm.seen(shots)
    have = vm.ready(count, lo, hi, trips=True)
    spots = vm.places(robots)
    i, f, slant, bearing = vm.visible(spots)
    n, step, leave = len(vm.xy), 2 * math.pi / HEADINGS, vm.can_leave(spots)

    def headings(i, f, bearing):
        """Per camera and heading step: which of these pairs of place and facet are in the picture, and the robot's heading (bin) for each."""
        for cam in cameras:
            k, mid = int((cam.fov / 2 - EDGE) / step), np.round((bearing - cam.yaw) / step).astype(int)
            for h in (mid + j for j in range(-k, k + 1)):
                ok = np.flatnonzero(vm.framed(spots[i], f, wrap(bearing - cam.yaw - h * step), math.pi, TOP_MARGIN_M))
                yield ok, h[ok] % HEADINGS
    able = np.zeros(len(i), bool)
    for k, h in headings(i, f, bearing):
        able[k] |= leave[i[k], h]
    i, f, slant, bearing = i[able], f[able], slant[able], bearing[able]
    c2, lo2, hi2 = np.zeros(n, int), np.full(n, np.inf), np.full(n, -np.inf)
    np.add.at(c2, f, 1)
    np.minimum.at(lo2, f, slant)
    np.maximum.at(hi2, f, slant)
    aisles = []
    for q in vm.aisles():
        k, g, a, b = vm.visible(q.way)
        inside = np.zeros(len(g), bool)
        for cam in cameras:
            inside |= vm.framed(q.way[k], g, wrap(b - q.yaw - cam.yaw), cam.fov / 2 - EDGE)
        np.add.at(c2, g[inside], 1)
        np.minimum.at(lo2, g[inside], a[inside])
        np.maximum.at(hi2, g[inside], a[inside])
        aisles.append((q, np.unique(g[inside])))
    can = have | vm.ready(count + c2, np.minimum(lo, lo2), np.maximum(hi, hi2), trips=True)
    state = {'facets': n, 'possible': int(can.sum()), 'ready': int((have & can).sum()), 'left': int((can & ~have).sum()),
             'full': int((vm.ready(count, lo, hi) & can).sum()),
             'aisles': []}
    if len(soon):
        count, lo, hi = vm.seen([*shots, *soon])
        have = vm.ready(count, lo, hi, trips=True)
    worth = _worth(vm, (count, lo, hi), have, f, slant, top_worth)
    use = can[f] & (worth > 0)
    i, f, bearing, worth = i[use], f[use], bearing[use], worth[use]
    alive, offers, hits = np.ones(len(spots), bool), [], list(headings(i, f, bearing))
    asked = can & ~have                                             # facets that no offer takes care of yet
    for q, g in aisles:
        g = g[can[g] & ~have[g]]
        guess = AISLE_GUESS[0] * (AISLE_GUESS[1] if q.leave is None else q.unknown_m)
        opened = q.leave is None or q.unknown_m > 0                 # a goal at the far end now, and the planner takes the way round outside
        end, at = q.via if opened else q.leave, vm.xy[g].mean(0) if len(g) else q.via
        o = {'x': round(end[0], 3), 'y': round(end[1], 3), 'yaw': round(q.yaw, 4), 'gain': round(len(g) + guess, 1), 'at': [round(float(v), 2) for v in at],
             'from': [round(v, 3) for v in q.entry], 'via': [round(v, 3) for v in q.via], 'open': opened}
        state['aisles'].append(o)
        if o['gain'] >= AISLE_MIN_GAIN:
            offers.append(o)
            asked[g] = False
    worth = np.where(asked[f], worth, 0.0)
    size = len(spots) * HEADINGS
    while len(offers) < most and len(spots) and hits:
        gain = sum(np.bincount(i[k] * HEADINGS + h, worth[k], size) for k, h in hits).reshape(len(spots), HEADINGS)
        gain[~alive] = 0.0
        gain[~leave] = 0.0
        p, h = np.unravel_index(int(gain.argmax()), gain.shape)
        if gain[p, h] < least:
            break
        got = np.unique(np.concatenate([f[k[(i[k] == p) & (b == h)]] for k, b in hits]))
        offers.append({'x': round(float(spots[p, 0]), 3), 'y': round(float(spots[p, 1]), 3),
                       'yaw': round(float(wrap(h * step)), 4), 'gain': round(float(gain[p, h]), 1),
                       'at': [round(float(v), 2) for v in vm.xy[got].mean(0)]})
        alive &= np.hypot(*(spots - spots[p]).T) >= AWAY_M
        worth = np.where(np.isin(f, got), 0.0, worth)
    return offers, state
