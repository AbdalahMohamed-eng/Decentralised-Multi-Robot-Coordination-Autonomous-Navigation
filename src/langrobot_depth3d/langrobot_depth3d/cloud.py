"""Joins depth pictures into one coloured cloud of the hall and measures how far a cloud is from the truth. Needs neither ROS nor the neural network.

    1. settle(): the robots' positions drift. The pictures are moved a little, so that what several robots saw lies on top of each other (places.py).
    2. align():  a network guesses a whole picture a few percent too near or too far. Every picture gets one factor, so that it agrees with the others.
    3. Fusion:   puts the points into cubes; a cube keeps the mean place and colour of its points.
    4. check():  looks at every cube from every picture again. Kept is what enough pictures see at that distance and what few pictures look through.
hall() does all four. The pictures are read again for every step and never held in memory together.
"""
from collections.abc import Callable, Sequence
from dataclasses import dataclass, replace

import numpy as np
from langrobot_mapscale.pictures import back_project, project
from scipy.spatial import cKDTree

from langrobot_depth3d import places

TOGETHER = 1_000_000            # points, about 70 MB
FLAT = 0.25                      # so far the middle row may be off the straight line, as a share of the difference between its two neighbours
OFFSET = 1 << 20                 # cube numbers may be negative; 21 bits per axis
PLY_TYPE = [('p', '<f4', 3), ('c', 'u1', 3)]
PLY_HEAD = ('ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\n'
            'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')


@dataclass(frozen=True)
class Settings:
    """Values and where they come from: config/depth3d.yaml."""
    cube_m: float = 0.05
    near_m: float = 0.3
    far_m: float = 5.0
    low_far_m: float = 0.0       # what is lower than high_m counts only up to this distance; 0: up to far_m like everything
    high_m: float = 2.0
    step_px: int = 4
    min_points: int = 3
    agree: float = 0.10          # a picture agrees with a cube when its distance is right within this share
    min_agree: int = 0           # pictures that must agree; 0: no check
    max_through: float = 1.0     # pictures that look through the cube, per picture that agrees
    lone: bool = False           # a cube that one picture sees and none looks through is kept too, although min_agree wants more
    fill_m: float = 0.0          # longest gap between two picture rows on a flat surface that is filled (between_rows); 0: none
    align_rounds: int = 0        # 0: every picture is taken as it is
    align_within: float = 0.25   # only pixels that are already right within this share decide about the factor
    align_points: int = 200      # and only when there are so many


@dataclass(frozen=True)
class View:
    """One picture: functions that read its depth [m, h x w, 0 or NaN: nothing] and its colours (h x w x 3), the camera's place (4 x 4) and who took it."""
    depth: Callable[[], np.ndarray]
    rgb: Callable[[], np.ndarray]
    pose: np.ndarray
    robot: str = ''


def clean(depth, s: Settings) -> np.ndarray:
    """Depth [m] with 0 where it is too near, too far or not measured."""
    d = np.asarray(depth, float)
    return np.where(np.isfinite(d) & (d >= s.near_m) & (d <= s.far_m), d, 0.0)


def without_far_floor(views: Sequence[View], cam: dict, s: Settings) -> list:
    """The upper part of a high wall is seen from far away only (15 deg up: 3.5 m high from 3.1 m on), what is lower also from near and more exactly."""
    if s.low_far_m <= 0 or s.low_far_m >= s.far_m:
        return list(views)
    v, u = np.mgrid[0:cam['h'], 0:cam['w']]
    ray = np.stack([(u + 0.5 - cam['cx']) / cam['fl_x'], (v + 0.5 - cam['cy']) / cam['fl_y'], np.ones(u.shape)], -1).astype(np.float32)

    def cut(view):
        def depth():
            d = np.nan_to_num(np.asarray(view.depth(), np.float32), posinf=0.0)
            return np.where((d > s.low_far_m) & (d * (ray @ view.pose[2, :3].astype(np.float32)) + view.pose[2, 3] < s.high_m), 0.0, d)
        return replace(view, depth=depth)
    return [cut(q) for q in views]


def between_rows(depth, cam: dict, pose, s: Settings):
    """Points between two sampled picture rows that lie on the same flat surface, and the pixel (row, column) that gives each its colour. The camera looks
    along the floor: 4.5 m away two rows are 0.17 m apart there, and with step_px 2 the cloud had 0.3 m wide gaps. The row in the middle was measured too
    and decides: on a flat surface 1/z is linear in the picture, at an edge it is not."""
    d, h, step = clean(depth, s), cam['h'], s.step_px
    none = np.empty((0, 3)), np.empty(0, int), np.empty(0, int)
    if s.fill_m <= 0 or step < 2 or h <= step:
        return none
    r, c = (v.ravel() for v in np.meshgrid(np.arange(0, h - step, step), np.arange(0, cam['w'], step), indexing='ij'))
    z = np.stack([d[r, c], d[r + step // 2, c], d[r + step, c]])
    ok = (z > 0).all(0)
    r, c, z = r[ok], c[ok], z[:, ok]
    share = (step // 2) / step
    flat = np.abs(1 / z[1] - ((1 - share) / z[0] + share / z[2])) <= FLAT * np.abs(1 / z[0] - 1 / z[2])
    x = (c + 0.5 - cam['cx']) / cam['fl_x']
    a, b = (np.stack([x * q, (row + 0.5 - cam['cy']) / cam['fl_y'] * q, q], 1) for q, row in ((z[0], r), (z[2], r + step)))
    gap = np.linalg.norm(a - b, axis=1)
    ok = flat & (gap > s.cube_m) & (gap <= s.fill_m)
    a, b, r, c, parts = a[ok], b[ok], r[ok], c[ok], np.ceil(gap[ok] / (s.cube_m / 2)).astype(int)
    if not len(a):
        return none
    i = np.repeat(np.arange(len(a)), parts - 1)
    t = (np.arange(len(i)) - np.repeat(np.cumsum(parts - 1) - (parts - 1), parts - 1) + 1) / parts[i]
    p = a[i] + (b[i] - a[i]) * t[:, None]
    return p @ pose[:3, :3].T + pose[:3, 3], r[i] + np.rint(t * step).astype(int), c[i]


class Fusion:
    """Cubes with the sum of their points; pictures are added one by one, so the memory grows with the hall and not with the number of pictures."""

    def __init__(self, s: Settings):
        self.s = s
        self.keys = np.empty(0, np.int64)
        self.sums = np.empty((0, 7))         # x y z, r g b, number of points
        self.new, self.waiting = [], 0       # points that are not in cubes yet: sorting them in together is many times faster than picture by picture

    def add(self, depth, rgb, cam: dict, pose) -> None:
        """depth [m] and rgb (h x w x 3) of one picture, camera at pose (4 x 4, world from camera, z forward)."""
        own, between = back_project(clean(depth, self.s), cam, pose, self.s.step_px), between_rows(depth, cam, pose, self.s)
        p, r, c = (np.concatenate(v) for v in zip(own, between, strict=True))
        if not len(p):
            return
        self.new.append((self._key(p), np.column_stack([p, np.asarray(rgb)[r, c], np.ones(len(p))])))
        self.waiting += len(p)
        if self.waiting > TOGETHER:
            self._merge()

    def _key(self, p) -> np.ndarray:
        k = np.floor(p / self.s.cube_m).astype(np.int64) + OFFSET
        return k[:, 0] << 42 | k[:, 1] << 21 | k[:, 2]

    def _merge(self) -> None:
        self.keys, where = np.unique(np.concatenate([self.keys, *(k for k, _ in self.new)]), return_inverse=True)
        rows, where = np.concatenate([self.sums, *(q for _, q in self.new)]), where.ravel()
        self.new, self.waiting = [], 0
        self.sums = np.column_stack([np.bincount(where, rows[:, j], len(self.keys)) for j in range(7)])

    def means(self):
        """Mean place and mean of the three other numbers (the colour, or whatever was given for it) of the cubes with enough points."""
        self._merge()
        q = self.sums[self.sums[:, 6] >= self.s.min_points]
        return q[:, :3] / q[:, 6:], q[:, 3:6] / q[:, 6:]

    def cloud(self):
        """Places [m] (n x 3) and colours (n x 3, 0 to 255) of the cubes with enough points."""
        p, c = self.means()
        return p, np.clip(np.rint(c), 0, 255).astype(np.uint8)


def seen(points, depth, cam: dict, pose, s: Settings):
    """Which points lie in this picture (their numbers), their distance from the camera and the picture's distance at that pixel (0: none)."""
    near = np.flatnonzero(((points - pose[:3, 3]) ** 2).sum(1) < (1.5 * s.far_m) ** 2)
    u, v, z = project(points[near], cam, pose)
    inside = (z > s.near_m) & (z < s.far_m) & (u >= 0) & (u < cam['w']) & (v >= 0) & (v < cam['h'])
    d = np.asarray(depth, float)[v[inside].astype(int), u[inside].astype(int)]
    return near[inside], z[inside], np.where(np.isfinite(d) & (d > 0), d, 0.0)


def fuse(views: Sequence[View], factors, cam: dict, s: Settings):
    f = Fusion(s)
    for v, k in zip(views, factors, strict=True):
        f.add(v.depth() * k, v.rgb(), cam, v.pose)
    return f.cloud()


def align(views: Sequence[View], cam: dict, s: Settings) -> np.ndarray:
    """One factor per picture that brings its distances into agreement with the cloud of all pictures. Their median stays 1: an error that all pictures
    share cannot be seen from the pictures. A picture that shares too little with the others keeps its factor."""
    k = np.ones(len(views))
    for _ in range(s.align_rounds):
        points, _ = fuse(views, k, cam, s)
        for i, v in enumerate(views):
            _, z, d = seen(points, v.depth(), cam, v.pose, s)
            ratio = z[d > 0] / (d[d > 0] * k[i])
            ratio = ratio[np.abs(ratio - 1) < s.align_within]
            if len(ratio) >= s.align_points:
                k[i] *= np.median(ratio)
        k /= np.median(k)
    return k


def settle(views: Sequence[View], factors, cam: dict, s: Settings, p: places.Settings):
    """The same pictures at better places, and one factor per picture for its distances (places.Settings.camera_share). The pictures of one robot must come
    in the order in which they were taken."""
    scale = np.ones(len(views))
    if p.rounds <= 0:
        return list(views), scale
    parts = places.pieces([v.pose[:3, 3] for v in views], [v.robot for v in views], p)
    one = replace(s, min_points=1, fill_m=0.0)
    clouds = []
    for q in parts:
        f = Fusion(one)
        for i in q:
            v = views[i]
            f.add(v.depth() * factors[i], np.broadcast_to(v.pose[:3, 3], (cam['h'], cam['w'], 3)), cam, v.pose)       # from where it was seen, as "colour"
        clouds.append(f.means())
    fix, centre, _, share = places.settle(clouds, [views[q[0]].robot for q in parts], p)
    out = list(views)
    for c, m, q, k in zip(fix, centre, parts, share, strict=True):
        scale[q] = k
        for i in q:
            out[i] = replace(views[i], pose=places.move_pose(c, m, views[i].pose))
    return out, scale


def votes(points, views: Sequence[View], factors, cam: dict, s: Settings):
    """For every point: how many pictures see something at its distance, and how many look through it."""
    agree, through = np.zeros(len(points), int), np.zeros(len(points), int)
    for v, k in zip(views, factors, strict=True):
        n, z, d = seen(points, v.depth() * k, cam, v.pose, s)
        agree[n] += (d > 0) & (np.abs(d - z) <= s.agree * z)
        through[n] += d > (1 + s.agree) * z
    return agree, through


def check(points, colours, views: Sequence[View], factors, cam: dict, s: Settings):
    """The points that at least min_agree pictures confirm and that are not looked through by more than max_through pictures for each of them. With s.lone
    also those that one picture sees and none contradicts: robots are not sent for a second picture (views.Rule.trip)."""
    if s.min_agree <= 0:
        return points, colours
    agree, through = votes(points, views, factors, cam, s)
    keep = (agree >= s.min_agree) & (through <= s.max_through * agree) | s.lone & (agree == 1) & (through == 0)
    return points[keep], colours[keep]


def hall(views: Sequence[View], cam: dict, s: Settings, p: 'places.Settings | None' = None, measured: 'Sequence[View] | None' = None,
         say: Callable[[str], None] = lambda _: None):
    """Points, colours, the factor of every picture, and the places (4 x 4) that were used: with p the corrected ones.
    measured: the same pictures with the depth of a camera. It is exact enough to find the places much better than a network's guess."""
    views, k = without_far_floor(views, cam, s), np.ones(len(views))
    measured = measured and without_far_floor(measured, cam, s)
    if p is not None and p.rounds > 0:
        say('laying on top of each other what several robots saw')
        better, k = settle(views, align(views, cam, s), cam, s, p) if measured is None else settle(measured, np.ones(len(views)), cam, s, p)
        views = [replace(v, pose=q.pose) for v, q in zip(views, better, strict=True)]
    if s.align_rounds:                       # else the distances are measured ones, and only the camera's own error is taken out
        say('bringing the pictures to the same scale')
        k = align(views, cam, s)
    say('joining the pictures')
    points, colours = fuse(views, k, cam, s)
    say(f'checking {len(points)} points in every picture')
    return *check(points, colours, views, k, cam, s), k, [v.pose for v in views]


def compare(cloud, truth, within=(0.05, 0.10, 0.20)) -> dict:
    """right: share of the cloud that lies near the truth (is it correct?). found: share of the truth that lies near the cloud (is it complete?)."""
    if not len(cloud) or not len(truth):
        return {'points': len(cloud)}
    off, missed = cKDTree(truth).query(cloud)[0], cKDTree(cloud).query(truth)[0]
    out = {'points': len(cloud), 'median_distance_to_truth_m': round(float(np.median(off)), 3)}
    for w in within:
        right, found = float((off < w).mean()), float((missed < w).mean())
        cm = round(100 * w)
        out[f'right_within_{cm}_cm_pct'] = round(100 * right, 1)
        out[f'found_within_{cm}_cm_pct'] = round(100 * found, 1)
        out[f'f_score_{cm}_cm_pct'] = round(200 * right * found / (right + found), 1) if right + found else 0.0
    return out


def write_ply(path: str, points, colours) -> None:
    q = np.empty(len(points), dtype=PLY_TYPE)
    q['p'], q['c'] = points, colours
    with open(path, 'wb') as f:
        f.write(PLY_HEAD.format(len(points)).encode() + q.tobytes())


def read_ply(path: str):
    """A cloud written by write_ply: places [m], colours."""
    with open(path, 'rb') as f:
        head, body = f.read().split(b'end_header\n', 1)
    n = int(head.split(b'element vertex ')[1].split(b'\n')[0])
    q = np.frombuffer(body, dtype=PLY_TYPE, count=n)
    return q['p'].astype(float), q['c'].copy()
