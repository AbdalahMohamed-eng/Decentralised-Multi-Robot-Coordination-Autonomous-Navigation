#!/usr/bin/env python3
"""After a run with pictures:=true: turns <run>/pictures into a data set for a 2D-to-3D model and checks it. Reads the simulator's true poses;
no node of the robots uses this.

    pictures_dataset.py <run folder> [--no-cloud]

Writes into <run>/pictures:
  transforms.json            every picture with its TRUE camera pose, depth picture and mask (nerfstudio format, OpenGL axes)
  transforms_estimated.json  the same with the pose the robot believed in: what a real robot would have
  <robot>/<camera>/mask/     0 = a robot is in the picture there (it moves: leave it out), 255 = use
  floor.png, floor_true.png  the floor seen from above, put together from all pictures (estimated / true poses), 2.5 cm per pixel, north up
  reference.ply              coloured points from the exact depth pictures: what a model should find
  split.json                 training, watching and test pictures from different parts of the hall
  views.png                  the map; green: seen by enough pictures from enough sides, orange: not
  report.json, README.md"""
import argparse
import csv
import json
import math
import os
import sys

import cv2
import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale')]
import pictures as pic  # noqa: E402
import views  # noqa: E402

CELL_M = 0.025                  # floor picture
FLOOR_FAR_M = 3.0               # [m] farther away the floor is seen too flat
ROBOT_BOX = (0.24, 0.17, 0.50)  # [m] half length, half width and height that are masked round a robot (0.34 x 0.20 m, camera mast)
TRUTH_GAP_S = 0.5               # [s] no true pose is made up over a longer gap in truth.csv (the recorder of n7_pictures_front4 stopped at 165 s)
VOXEL_M = 0.03                  # reference cloud
BANDS = (0.05, 1.0, 2.1, 3.2, 4.3)      # [m] shelf heights of the factory's racks
GAP_M = 1.5                     # between training and test area
ON_FACET_M = 0.20               # a measured point belongs to a facet of the map this close


class Frame:
    __slots__ = ('robot', 'camera', 'name', 't', 'est', 'true')

    def __init__(self, robot, camera, name, t, est, true):
        self.robot, self.camera, self.name, self.t, self.est, self.true = robot, camera, name, t, est, true

    def path(self, kind, ext):
        return f'{self.robot}/{self.camera}/{kind}/{self.name}.{ext}'


def truth(run):
    """{robot: (first, last, all times, function(t) -> (x, y, yaw))} from truth.csv."""
    rows = {}
    with open(os.path.join(run, 'truth.csv')) as fh:
        for r in csv.DictReader(fh):
            try:
                v = [float(r[k]) for k in ('t', 'x', 'y', 'yaw')]
            except (TypeError, ValueError):             # last line cut off at the end of the run
                continue
            rows.setdefault(r['robot'], []).append(v)
    out = {}
    for robot, v in rows.items():
        a = np.array(v)
        a = a[np.unique(a[:, 0], return_index=True)[1]]
        a[:, 3] = np.unwrap(a[:, 3])
        out[robot] = (a[0, 0], a[-1, 0], a[:, 0], lambda t, a=a: tuple(float(np.interp(t, a[:, 0], a[:, k])) for k in (1, 2, 3)))
    return out


def load(run):
    root = os.path.join(run, 'pictures')
    with open(os.path.join(root, 'camera.json')) as fh:
        cam = json.load(fh)
    mounts = {c: (m['position'], m['quaternion_xyzw']) for c, m in cam['mounts'].items()}
    where, frames, left_out = truth(run), [], 0
    for robot in cam['robots']:
        for camera, mount in mounts.items():
            with open(os.path.join(root, robot, camera, 'frames.csv')) as fh:
                for r in csv.DictReader(fh):
                    if r['qw'] is None or not os.path.exists(os.path.join(root, robot, camera, 'color', r['file'] + '.jpg')):
                        left_out += 1
                        continue
                    t = float(r['t'])
                    t0, t1, times, at = where[robot]
                    k = int(np.searchsorted(times, t))
                    if not t0 <= t <= t1 or times[k] - t > 1e-6 and times[k] - times[k - 1] > TRUTH_GAP_S:
                        left_out += 1                   # before, after or in a gap of the recording of the true poses
                        continue
                    est = pic.camera_matrix([float(r[k]) for k in 'xyz'], [float(r[k]) for k in ('qx', 'qy', 'qz', 'qw')])
                    frames.append(Frame(robot, camera, r['file'], t, est, pic.planar_matrix(*at(t), mount)))
    return root, cam, where, frames, left_out


def read(root, frame, cam):
    img = cv2.imread(os.path.join(root, frame.path('color', 'jpg')))
    raw = cv2.imread(os.path.join(root, frame.path('depth', 'png')), cv2.IMREAD_UNCHANGED)
    return img, (np.zeros((cam['h'], cam['w'])) if raw is None else raw.astype(float) * cam['depth_unit_m'])


def robots_mask(depth, cam, frame, where):
    """255 = use, 0 = this pixel shows a robot (or the camera's own robot)."""
    mask = np.full(depth.shape, 255, np.uint8)
    pts, r, c = pic.back_project(depth, cam, frame.true, 2)
    low = pts[:, 2] < ROBOT_BOX[2]
    pts, r, c = pts[low], r[low], c[low]
    for t0, t1, _, at in where.values():
        x, y, yaw = at(min(max(frame.t, t0), t1))
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        u, v = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
        hit = (np.abs(u) < ROBOT_BOX[0]) & (np.abs(v) < ROBOT_BOX[1]) & (pts[:, 2] > 0.02)
        mask[r[hit], c[hit]] = 0
    return cv2.erode(mask, np.ones((7, 7), np.uint8)) if (mask == 0).any() else mask


class Floor:
    """The floor from above. Every cell keeps the colour of the picture that saw it from nearest."""

    def __init__(self, box):
        self.x0, self.y0 = box[0], box[1]
        self.w, self.h = int(math.ceil((box[2] - box[0]) / CELL_M)), int(math.ceil((box[3] - box[1]) / CELL_M))
        self.img, self.best = np.zeros((self.h, self.w, 3), np.uint8), np.full((self.h, self.w), np.inf)

    def add(self, img, depth, mask, cam, m):
        n = int(FLOOR_FAR_M / CELL_M)
        c0, r0 = int((m[0, 3] - self.x0) / CELL_M), int((m[1, 3] - self.y0) / CELL_M)
        ra, rb, ca, cb = max(0, r0 - n), min(self.h, r0 + n), max(0, c0 - n), min(self.w, c0 + n)
        if ra >= rb or ca >= cb:
            return
        r, c = np.mgrid[ra:rb, ca:cb]
        r, c = r.ravel(), c.ravel()
        x, y = self.x0 + (c + 0.5) * CELL_M, self.y0 + (r + 0.5) * CELL_M
        dist = np.hypot(x - m[0, 3], y - m[1, 3])
        near = (dist < FLOOR_FAR_M) & (dist < self.best[r, c]) & ((x - m[0, 3]) * m[0, 2] + (y - m[1, 3]) * m[1, 2] > 0)
        r, c, x, y, dist = r[near], c[near], x[near], y[near], dist[near]
        u, v, z = pic.project(np.column_stack([x, y, np.zeros(x.size)]), cam, m)
        ok = np.isfinite(u) & (u >= 1) & (u < cam['w'] - 1) & (v >= 1) & (v < cam['h'] - 1)
        r, c, u, v, z, dist = r[ok], c[ok], u[ok].astype(int), v[ok].astype(int), z[ok], dist[ok]
        d = depth[v, u]
        seen = (d > 0) & (np.abs(d - z) < 0.03 + 0.05 * z) & (mask[v, u] > 0)            # nothing stands in between
        self.img[r[seen], c[seen]] = img[v[seen], u[seen]]
        self.best[r[seen], c[seen]] = dist[seen]

    def picture(self):
        out = self.img.copy()
        out[~np.isfinite(self.best)] = 128
        return out[::-1]

    @property
    def share(self):
        return np.isfinite(self.best)


def cross_check(root, cam, frames, rng, matrix, tries=400):
    """Points of one picture, put into another one: median difference of the depths [m]. Shows whether the poses and axes are right."""
    at, out = np.array([matrix(f)[:3, 3] for f in frames]), []
    for i in rng.permutation(len(frames))[:tries]:
        a = frames[i]
        near = np.flatnonzero((np.hypot(*(at[:, :2] - at[i, :2]).T) < 2.0) & (np.hypot(*(at[:, :2] - at[i, :2]).T) > 0.25))
        near = [j for j in near if matrix(frames[j])[:3, 2] @ matrix(a)[:3, 2] > 0.7]
        if not near:
            continue
        b = frames[int(rng.choice(near))]
        pts, _, _ = pic.back_project(read(root, a, cam)[1], cam, matrix(a), 16)
        pts = pts[(pts[:, 2] > 0.05) & (np.hypot(*(pts[:, :2] - at[i, :2]).T) < 5.0)]
        if len(pts) < 50:
            continue
        depth = read(root, b, cam)[1]
        u, v, z = pic.project(pts, cam, matrix(b))
        ok = np.isfinite(u) & (u >= 0) & (u < cam['w']) & (v >= 0) & (v < cam['h'])
        if ok.sum() < 50:
            continue
        d = depth[v[ok].astype(int), u[ok].astype(int)]
        e = np.abs(d - z[ok])[(d > 0) & (np.abs(d - z[ok]) < 0.6)]                       # more: something else is in front
        if e.size >= 30:
            out.append(float(np.median(e)))
    return {'pairs': len(out), 'median_m': round(float(np.median(out)), 4) if out else None, 'p90_m': round(float(np.percentile(out, 90)), 4) if out else None}


def transforms(cam, frames, matrix, cloud):
    out = {k: cam[k] for k in ('w', 'h', 'fl_x', 'fl_y', 'cx', 'cy')}
    out.update(camera_model='OPENCV', k1=0.0, k2=0.0, p1=0.0, p2=0.0, depth_unit_scale_factor=cam['depth_unit_m'])
    if cloud:
        out['ply_file_path'] = 'reference.ply'
    out['frames'] = [{'file_path': f.path('color', 'jpg'), 'depth_file_path': f.path('depth', 'png'), 'mask_path': f.path('mask', 'png'),
                      'transform_matrix': np.round(pic.opengl(matrix(f)), 6).tolist(), 'robot': f.robot, 'camera': f.camera, 'time_s': round(f.t, 3)}
                     for f in frames]
    names = [f['file_path'] for f in out['frames']]
    out['test_filenames'] = names[::10]                 # for a model of THIS hall made from many pictures; for single pictures: split.json
    out['val_filenames'] = names[::10]
    out['train_filenames'] = [n for i, n in enumerate(names) if i % 10]
    return out


def write_ply(path, xyz, bgr):
    a = np.empty(len(xyz), dtype=[('p', '<f4', 3), ('c', 'u1', 3)])
    a['p'], a['c'] = xyz, bgr[:, ::-1]
    with open(path, 'wb') as fh:
        fh.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n'
                  'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n' % len(xyz)).encode())
        a.tofile(fh)


class Cloud:
    """One coloured point per voxel, the first that was seen."""

    def __init__(self):
        self.key, self.xyz, self.bgr, self.wait = np.empty(0, np.int64), [], [], []

    def add(self, pts, col):
        k = np.floor(pts / VOXEL_M).astype(np.int64) + 2 ** 15
        self.wait.append((k[:, 0] << 40 | k[:, 1] << 20 | k[:, 2], pts.astype(np.float32), col))
        if sum(len(w[0]) for w in self.wait) > 3_000_000:
            self.flush()

    def flush(self):
        if not self.wait:
            return
        k, p, c = (np.concatenate(v) for v in zip(*self.wait, strict=True))
        k, i = np.unique(k, return_index=True)
        new = ~np.isin(k, self.key, assume_unique=True)
        self.key = np.union1d(self.key, k[new])
        self.xyz.append(p[i[new]])
        self.bgr.append(c[i[new]])
        self.wait = []


def rack_boxes(run):
    """Outlines of the racks (x, y, size x, size y) from the world file named in the manifest; [] if there are none."""
    import xml.etree.ElementTree as ET
    try:
        with open(os.path.join(run, 'manifest.json')) as fh:
            name = json.load(fh)['world']['name']
        out = []
        for m in ET.parse(os.path.join(HERE, '..', 'worlds', f'{name}.sdf')).getroot().iter('model'):
            if (m.get('name') or '').startswith('rack'):
                p, s = ([float(v) for v in m.findtext(k).split()] for k in ('pose', 'link/collision/geometry/box/size'))
                out.append((p[0], p[1], s[0], s[1]))
        return out
    except (OSError, KeyError, TypeError, AttributeError, ET.ParseError):
        return []


def split_by_area(frames):
    """For a model that learns depth from single pictures: the fifth of the pictures farthest along the hall is the test area, a strip of GAP_M
    before it is left out, every tenth of the rest is for watching the training. Neighbouring pictures look nearly the same: a split by
    counting would ask the model what it has just been told."""
    at = np.array([f.true[:2, 3] for f in frames])
    axis = int(np.ptp(at[:, 1]) > np.ptp(at[:, 0]))
    border = float(np.quantile(at[:, axis], 0.8))
    names, rest = [f.path('color', 'jpg') for f in frames], []
    out = {'rule': f'test: camera at {"xy"[axis]} >= {border:.2f} m; not used: {GAP_M} m before it', 'train': [], 'val': [], 'test': [], 'not_used': []}
    for name, v in zip(names, at[:, axis], strict=True):
        if v >= border:
            out['test'].append(name)
        elif v > border - GAP_M:
            out['not_used'].append(name)
        else:
            rest.append(name)
    out['val'], out['train'] = rest[::10], [n for i, n in enumerate(rest) if i % 10]
    return out


def aligned_error(est, true):
    """Position errors [m] that are left when all estimated positions (n x 2) are turned and shifted together onto the true ones, and that turn [deg]. The team
    shares one direction of the walls; when that is off, the whole map is turned but fits together (n7_pictures_front5: 0.7 deg, 0.35 m at the far end)."""
    a, b = est - est.mean(axis=0), true - true.mean(axis=0)
    turn = math.atan2(float((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum()), float((a * b).sum()))
    c, s = math.cos(turn), math.sin(turn)
    return np.hypot(*(a @ np.array([[c, s], [-s, c]]) - b).T), math.degrees(turn)


def draw_views(path, vm, ok):
    img = np.full((*vm.occ.shape, 3), 190, np.uint8)
    img[vm.free], img[vm.occ] = 255, 60
    img = cv2.resize(img, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
    for (x, y), good in zip(vm.xy, ok, strict=True):
        cv2.circle(img, (int((x - vm.origin[0]) / vm.res * 3), int((y - vm.origin[1]) / vm.res * 3)), 6, (60, 170, 40) if good else (0, 120, 255), -1)
    cv2.imwrite(path, img[::-1])


def rule_of(run) -> views.Rule:
    """What the robots of this run were asked for (views.json). Without floor: the check below looks at things that stand on it."""
    path = os.path.join(run, 'views.json')
    said = {}
    if os.path.exists(path):
        with open(path) as fh:
            said = json.load(fh).get('rule', {})
    old = views.RULES['three_sides']
    return views.Rule(int(said.get('pictures', old.pictures)), math.radians(said.get('spread_deg', math.degrees(old.spread))), False)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run')
    ap.add_argument('--no-cloud', action='store_true')
    a = ap.parse_args(argv)
    run = os.path.abspath(os.path.expanduser(a.run))
    root, cam, where, frames, left_out = load(run)
    if not frames:
        print('no pictures with a known pose', file=sys.stderr)
        return 1
    z = np.load(os.path.join(run, 'maps.npz'), allow_pickle=True)
    res, ox, oy = (float(v) for v in z['merged_info'])
    rule = rule_of(run)
    vm = views.ViewMap(z['merged'], res, (ox, oy), rule)
    rows, cols = np.nonzero(z['merged'] >= 0)
    box = (ox + cols.min() * res - 0.3, oy + rows.min() * res - 0.3, ox + cols.max() * res + 0.3, oy + rows.max() * res + 0.3)
    floors, cloud, tree = (Floor(box), Floor(box)), Cloud(), cKDTree(vm.xy)
    n = len(vm.xy)
    count, lo, hi = np.zeros(n, int), np.full(n, np.inf), np.full(n, -np.inf)
    racks = rack_boxes(run)
    in_rack = np.zeros(n, bool)
    for x, y, sx, sy in racks:
        in_rack |= (np.abs(vm.xy[:, 0] - x) < sx / 2 + 0.3) & (np.abs(vm.xy[:, 1] - y) < sy / 2 + 0.3)
    bands = np.zeros((n, len(BANDS) - 1), int)
    floor_z, masked, corners, tiles, unread = [], 0, 0, 0, 0
    for k, f in enumerate(frames):
        img, depth = read(root, f, cam)
        if img is None:
            unread += 1
            continue
        mask = robots_mask(depth, cam, f, where)
        os.makedirs(os.path.join(root, f.robot, f.camera, 'mask'), exist_ok=True)
        cv2.imwrite(os.path.join(root, f.path('mask', 'png')), mask)
        masked += bool((mask == 0).any())
        depth[mask == 0] = 0.0
        floors[0].add(img, depth, mask, cam, f.est)
        floors[1].add(img, depth, mask, cam, f.true)
        pts, r, c = pic.back_project(depth, cam, f.true, 5)
        way = np.hypot(pts[:, 0] - f.true[0, 3], pts[:, 1] - f.true[1, 3])
        if k % 25 == 0:
            low = (pts[:, 2] < 0.10) & (way < 4.0)
            floor_z.append(np.abs(pts[low, 2]))
            grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)              # is there something to hold on to? corners per 40 x 40 pixels, objects only
            strong = cv2.cornerMinEigenVal(grey, 5) > 4e-4
            up = np.zeros(depth.shape, bool)
            up[r[(pts[:, 2] > 0.1) & (way < 5.0)], c[(pts[:, 2] > 0.1) & (way < 5.0)]] = True
            for i in range(0, cam['h'] - 39, 40):
                for j in range(0, cam['w'] - 39, 40):
                    if up[i:i + 40, j:j + 40].sum() > 40:
                        tiles += 1
                        corners += bool(strong[i:i + 40, j:j + 40].any())
        if not a.no_cloud:
            near = way < 5.0
            cloud.add(pts[near], img[r[near], c[near]])
        # which facets does this picture really show? the points on objects, by their place on the map the robots made
        obj = (pts[:, 2] > BANDS[0]) & (pts[:, 2] < 4.5) & (way < views.FAR_M) & (way > views.NEAR_M)
        q = pts[obj]
        if len(q) == 0:
            continue
        # the merged map is in the robots' estimated frame: shift the points by this robot's own position error
        q2 = q[:, :2] + (f.est[:2, 3] - f.true[:2, 3])
        d, i = tree.query(q2, distance_upper_bound=ON_FACET_M)
        hit = np.isfinite(d)
        i, height = i[hit], q[hit, 2]
        ids = np.unique(i)
        slant = views.wrap(np.arctan2(f.est[1, 3] - vm.xy[ids, 1], f.est[0, 3] - vm.xy[ids, 0]) - vm.normal[ids])
        ids, slant = ids[np.abs(slant) <= views.MAX_SLANT], slant[np.abs(slant) <= views.MAX_SLANT]
        count[ids] += 1
        lo[ids], hi[ids] = np.minimum(lo[ids], slant), np.maximum(hi[ids], slant)
        b = np.searchsorted(BANDS, height) - 1
        good = (b >= 0) & (b < len(BANDS) - 1) & np.isin(i, ids)
        cells = np.unique(np.stack([i[good], b[good]], 1), axis=0)
        bands[cells[:, 0], cells[:, 1]] += 1
        if k % 500 == 499:
            print(f'{k + 1} of {len(frames)} pictures', flush=True)
    for name, fl in zip(('floor.png', 'floor_true.png'), floors, strict=True):
        cv2.imwrite(os.path.join(root, name), fl.picture())
    if not a.no_cloud:
        cloud.flush()
        write_ply(os.path.join(root, 'reference.ply'), np.concatenate(cloud.xyz), np.concatenate(cloud.bgr))
    for name, matrix in (('transforms.json', lambda f: f.true), ('transforms_estimated.json', lambda f: f.est)):
        with open(os.path.join(root, name), 'w') as fh:
            json.dump(transforms(cam, frames, matrix, not a.no_cloud), fh)
    split = split_by_area(frames)
    with open(os.path.join(root, 'split.json'), 'w') as fh:
        json.dump(split, fh, indent=1)
    ok = vm.ready(count, lo, hi)
    draw_views(os.path.join(root, 'views.png'), vm, ok)
    err = np.array([math.dist(f.est[:2, 3], f.true[:2, 3]) for f in frames])
    left, turned = aligned_error(np.array([f.est[:2, 3] for f in frames]), np.array([f.true[:2, 3] for f in frames]))
    turn = np.degrees([math.acos(np.clip((np.trace(f.est[:3, :3].T @ f.true[:3, :3]) - 1) / 2, -1, 1)) for f in frames])
    planned = {}
    if os.path.exists(os.path.join(run, 'views.json')):
        with open(os.path.join(run, 'views.json')) as fh:
            planned = dict(zip(('t', 'pictures', 'facets', 'possible', 'ready'), json.load(fh)['series'][-1], strict=True))
    free = floors[0].share
    known = int(((z['merged'] >= 0) & (z['merged'] < 50)).sum()) * res * res
    rng, low_z = np.random.default_rng(0), np.concatenate(floor_z)
    height = {f'{BANDS[b]:.1f}-{BANDS[b + 1]:.1f} m': {f'at_least_{k}_pictures_pct': round(100 * float((bands[in_rack, b] >= k).mean()), 1)
                                                      for k in (1, 3)} for b in range(len(BANDS) - 1) if in_rack.any()}
    report = {'pictures': len(frames), 'split': {k: len(v) if isinstance(v, list) else v for k, v in split.items()},
              'left_out': left_out + unread, 'pictures_with_a_robot_in_them': masked,
              'camera_position_error_m': {'mean': round(float(err.mean()), 3), 'max': round(float(err.max()), 3)},
              'the_same_after_turning_the_whole_map_m': {'mean': round(float(left.mean()), 3), 'max': round(float(left.max()), 3),
                                                         'turn_deg': round(turned, 2)},
              'camera_direction_error_deg': {'mean': round(float(turn.mean()), 2), 'max': round(float(turn.max()), 2)},
              'check_floor_height_m': {'median': round(float(np.median(low_z)), 4), 'p95': round(float(np.percentile(low_z, 95)), 4)},
              'check_two_pictures_true_poses': cross_check(root, cam, frames, rng, lambda f: f.true),
              'check_two_pictures_estimated_poses': cross_check(root, cam, frames, rng, lambda f: f.est),
              'surface_facets': n, 'facets_enough_pictures_and_sides': int(ok.sum()), 'facets_never_seen': int((count == 0).sum()),
              'pictures_per_facet_median': int(np.median(count)), 'planner_said': planned,
              'racks_seen_by_height': height if in_rack.any() else None,
              'object_tiles_with_a_corner_pct': round(100 * corners / max(1, tiles), 1),
              'floor_picture_m2': round(float(free.sum()) * CELL_M ** 2, 1), 'known_free_floor_m2': round(known, 1),
              'rule': f'{rule.pictures} pictures, {math.degrees(rule.spread):.0f} deg apart, at most '
                      f'{math.degrees(views.MAX_SLANT):.0f} deg slant and {views.FAR_M} m'}
    with open(os.path.join(root, 'report.json'), 'w') as fh:
        json.dump(report, fh, indent=1)
    with open(os.path.join(root, 'README.md'), 'w') as fh:
        fh.write(README.format(n=len(frames), w=cam['w'], h=cam['h'], f=cam['fl_x']))
    print(json.dumps(report, indent=1))
    return 0


README = """# Pictures for a 2D-to-3D model (simulation)

{n} colour pictures, {w} x {h} pixels, focal length {f:.1f} pixels, no lens distortion. Made in Gazebo, not with real cameras.

| File | What it is |
|---|---|
| `transforms.json` | every picture with its **true** camera pose. Use it for training and to judge a model |
| `transforms_estimated.json` | the same with the pose the robot believed in. This is what a real robot would have |
| `<robot>/<camera>/color/` | the pictures |
| `<robot>/<camera>/depth/` | the right answer for every pixel: 16 bit, millimetres along the viewing direction, 0 = nothing measured |
| `<robot>/<camera>/mask/` | 0 = a robot is there (it moves, leave it out), 255 = use |
| `split.json` | which pictures are for training and which for testing, from different parts of the hall |
| `reference.ply` | the hall as coloured points, from the exact depth |
| `floor.png`, `floor_true.png` | the floor from above, from all robots, with estimated and with true poses; 2.5 cm per pixel, north up |
| `report.json` | checks of this data set |

The poses are 4 x 4 matrices, world <- camera, with x right, y up, z backward (OpenGL, as nerfstudio). For OpenCV or COLMAP axes multiply the
second and third column by -1. World: metres, x east, y north, z up, the floor is at z = 0.

**A model that estimates depth from one picture:** train and test with `split.json`. The test pictures come from a part of the hall the model has
not seen. **A model of this hall from many pictures** (Gaussian splatting): use the lists in `transforms.json`, where every tenth picture is kept back.
"""


if __name__ == '__main__':
    sys.exit(main())
