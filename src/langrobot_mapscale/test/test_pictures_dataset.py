"""eval/pictures_dataset.py on a small made-up run: a hall with a chequered floor and one box, drawn by ray casting. No ROS."""
import importlib.util
import json
import math
import os
import sys

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import pictures as pic  # noqa: E402

SPEC = importlib.util.spec_from_file_location('pictures_dataset', os.path.join(HERE, '..', 'eval', 'pictures_dataset.py'))
W, H, FOV, HALL, WALL = 200, 320, 1.0711, (6.0, 5.0), 3.0
MATE = (1.0, 4.0)                                      # robot2 stands here


def draw(m, cam):
    """Colour and depth picture of the hall from the camera at m."""
    r, c = np.mgrid[0:H, 0:W]
    d = np.stack([(c + 0.5 - cam['cx']) / cam['fl_x'], (r + 0.5 - cam['cy']) / cam['fl_y'], np.ones(r.shape)], -1) @ m[:3, :3].T
    o, best, col = m[:3, 3], np.full(r.shape, np.inf), np.zeros((H, W, 3), np.uint8)

    def plane(axis, at, colour):
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (at - o[axis]) / d[..., axis]
        p = o + d * np.where(np.isfinite(t), t, 0.0)[..., None]
        return np.isfinite(t) & (t > 0.01), t, p, colour

    def put(ok, t, colour):
        ok = ok & (t < best)
        best[ok] = t[ok]
        col[ok] = colour[ok] if isinstance(colour, np.ndarray) else colour
    ok, t, p, _ = plane(2, 0.0, None)
    chequer = np.where(((np.floor(p[..., 0] / 0.5) + np.floor(p[..., 1] / 0.5)) % 2 == 0)[..., None], 230, 40).astype(np.uint8).repeat(3, -1)
    put(ok, t, chequer)
    for axis, at in ((0, 0.0), (0, HALL[0]), (1, 0.0), (1, HALL[1])):
        ok, t, p, _ = plane(axis, at, None)
        put(ok & (p[..., 2] < WALL) & (p[..., 2] > 0), t, (200, 120, 60))
    x0, y0 = MATE[0] - 0.17, MATE[1] - 0.10
    for axis, at in ((0, x0), (0, x0 + 0.34), (1, y0), (1, y0 + 0.20)):
        ok, t, p, _ = plane(axis, at, None)
        px, py, pz, e = p[..., 0], p[..., 1], p[..., 2], 1e-6
        inside = (px > x0 - e) & (px < x0 + 0.34 + e) & (py > y0 - e) & (py < y0 + 0.2 + e) & (pz > 0) & (pz < 0.25)
        put(ok & inside, t, (0, 0, 255))
    return col, best


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    root = tmp_path_factory.mktemp('run')
    cam = pic.intrinsics(W, H, FOV)
    mounts = {'left': pic.mount(0, 0.03, 0.35, 45, 15), 'right': pic.mount(0, -0.03, 0.35, -45, 15)}
    way = [(1.0 + 0.3 * k, 1.5, 0.0) for k in range(12)] + [(4.5, 1.5 + 0.3 * k, math.pi / 2) for k in range(7)]
    way += [(4.5 - 0.3 * k, 3.4, math.pi) for k in range(9)]
    off = (0.05, -0.02)                                # what the robot believes is wrong by this much
    with open(root / 'truth.csv', 'w') as fh:
        fh.write('t,robot,x,y,yaw\n')
        for k, (x, y, yaw) in enumerate(way):
            fh.write(f'{10 + k},robot1,{x},{y},{yaw}\n{10 + k},robot2,{MATE[0]},{MATE[1]},0.0\n')
        fh.write('99.0,rob')                           # cut off, as after a hard stop
    for robot in ('robot1', 'robot2'):
        for name, mount in mounts.items():
            for kind in ('color', 'depth'):
                os.makedirs(root / 'pictures' / robot / name / kind)
            with open(root / 'pictures' / robot / name / 'frames.csv', 'w') as fh:
                fh.write('file,t,x,y,z,qx,qy,qz,qw\n')
                for k, (x, y, yaw) in enumerate(way if robot == 'robot1' else []):
                    col, depth = draw(pic.planar_matrix(x, y, yaw, mount), cam)
                    file = f'{k + 1:06d}'
                    cv2.imwrite(str(root / 'pictures' / robot / name / 'color' / f'{file}.jpg'), col)
                    cv2.imwrite(str(root / 'pictures' / robot / name / 'depth' / f'{file}.png'), pic.depth_to_png(depth))
                    p, q = pic.camera_of_robot(((x + off[0], y + off[1], 0.0), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))), mount)
                    fh.write(f'{file},{10 + k},' + ','.join(str(v) for v in (*p, *q)) + '\n')
                if robot == 'robot1' and name == 'left':
                    fh.write('000999,55.0,1,1,0,0,0,0,1\n')      # no such picture
    with open(root / 'pictures' / 'camera.json', 'w') as fh:
        json.dump(dict(cam, depth_unit_m=0.001, robots=['robot1', 'robot2'],
                       mounts={c: {'position': list(p), 'quaternion_xyzw': list(q)} for c, (p, q) in mounts.items()}), fh)
    g = np.full((112, 132), -1, np.int8)
    g[5:107, 5:127], g[6:106, 6:126] = 100, 0
    np.savez(root / 'maps.npz', merged=g, merged_info=np.array([0.05, -0.3 + off[0], -0.3 + off[1]]))
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    assert m.main([str(root)]) == 0
    return root / 'pictures'


def test_the_checks_find_right_axes_and_poses(run):
    r = json.load(open(run / 'report.json'))
    assert r['pictures'] == 56 and r['left_out'] == 1
    assert r['check_floor_height_m']['median'] < 0.002 and r['check_floor_height_m']['p95'] < 0.02          # the feet of the walls count too
    assert r['check_two_pictures_true_poses']['median_m'] < 0.02
    assert r['camera_position_error_m']['mean'] == pytest.approx(math.hypot(0.05, 0.02), abs=0.002)


def test_transforms_fit_the_pictures(run):
    t = json.load(open(run / 'transforms.json'))
    assert len(t['frames']) == 56 and all(os.path.exists(run / f[k]) for f in t['frames'] for k in ('file_path', 'depth_file_path', 'mask_path'))
    assert not set(t['test_filenames']) & set(t['train_filenames']) and len(t['test_filenames']) + len(t['train_filenames']) == 56
    f = t['frames'][0]
    m = np.array(f['transform_matrix'])
    assert m[:3, 3] == pytest.approx([1.0, 1.53, 0.35], abs=1e-6)
    ahead = -m[:3, 2]                                  # OpenGL: the camera looks along -z
    assert ahead[0] == pytest.approx(ahead[1]) and ahead[2] == pytest.approx(math.sin(math.radians(15)), abs=1e-6)
    e = np.array(json.load(open(run / 'transforms_estimated.json'))['frames'][0]['transform_matrix'])
    assert (e - m)[:3, 3] == pytest.approx([0.05, -0.02, 0.0], abs=1e-5)


def test_the_test_pictures_come_from_another_part_of_the_hall(run):
    s, at = json.load(open(run / 'split.json')), {}
    for f in json.load(open(run / 'transforms.json'))['frames']:
        at[f['file_path']] = f['transform_matrix'][0][3]
    parts = [s[k] for k in ('train', 'val', 'test', 'not_used')]
    assert sorted(n for p in parts for n in p) == sorted(at) and all(s[k] for k in ('train', 'val', 'test'))
    assert min(at[n] for n in s['test']) - max(at[n] for n in s['train'] + s['val']) >= 1.4


def test_the_floor_picture_shows_the_floor(run):
    img = cv2.imread(str(run / 'floor_true.png'))[::-1]
    x0, y0 = -0.3 + 0.05 + 5 * 0.05 - 0.3, -0.3 - 0.02 + 5 * 0.05 - 0.3
    right = wrong = 0
    for x in np.arange(1.25, 5.5, 0.5):
        for y in np.arange(0.75, 4.5, 0.5):
            v = int(img[int((y - y0) / 0.025), int((x - x0) / 0.025), 0])
            if abs(v - 128) < 25 or abs(x - MATE[0]) < 0.5 and abs(y - MATE[1]) < 0.5:
                continue
            want = (math.floor(x / 0.5) + math.floor(y / 0.5)) % 2 == 0
            right, wrong = right + ((v > 128) == want), wrong + ((v > 128) != want)
    assert right >= 40 and wrong == 0


def test_a_teammate_is_masked_and_nothing_else(run):
    t = json.load(open(run / 'transforms.json'))
    hit = clean = 0
    for f in t['frames']:
        img, mask = cv2.imread(str(run / f['file_path'])).astype(int), cv2.imread(str(run / f['mask_path']), 0)
        red = (img[..., 2] > 180) & (img[..., 0] < 90) & (img[..., 1] < 90)
        if red.sum() > 200:
            hit += 1
            assert (mask[red] == 0).mean() > 0.97
        else:
            clean += (mask == 0).mean() < 0.02
    assert hit >= 3 and clean >= 20


def test_reference_cloud_is_the_hall(run):
    raw = open(run / 'reference.ply', 'rb').read()
    n = int(raw.split(b'element vertex ')[1].split(b'\n')[0])
    a = np.frombuffer(raw.split(b'end_header\n', 1)[1], dtype=[('p', '<f4', 3), ('c', 'u1', 3)])
    p = a['p']
    assert len(a) == n > 5000
    d = np.min([np.abs(p[:, 0]), np.abs(p[:, 0] - 6), np.abs(p[:, 1]), np.abs(p[:, 1] - 5), np.abs(p[:, 2])], axis=0)
    assert np.percentile(d, 99) < 0.02                 # on a wall or on the floor; the teammate is not in it


def test_no_pose_is_made_up_in_a_gap_of_the_recording(tmp_path):
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    os.makedirs(tmp_path / 'pictures' / 'robot1' / 'front' / 'color')
    with open(tmp_path / 'truth.csv', 'w') as fh:
        fh.write('t,robot,x,y,yaw\n' + ''.join(f'{t:.1f},robot1,{t:.1f},0,0\n' for t in [*np.arange(0, 3, 0.2), *np.arange(9, 12, 0.2)]))
    with open(tmp_path / 'pictures' / 'robot1' / 'front' / 'frames.csv', 'w') as fh:
        fh.write('file,t,x,y,z,qx,qy,qz,qw\n')
        for k, t in enumerate((1.1, 2.1, 5.0, 9.5, 13.0)):
            fh.write(f'{k:06d},{t},0,0,0,0,0,0,1\n')
            open(tmp_path / 'pictures' / 'robot1' / 'front' / 'color' / f'{k:06d}.jpg', 'w').close()
    with open(tmp_path / 'pictures' / 'camera.json', 'w') as fh:
        json.dump({'robots': ['robot1'], 'mounts': {'front': {'position': [0, 0, 0], 'quaternion_xyzw': [0, 0, 0, 1]}}}, fh)
    _, _, _, frames, left_out = m.load(str(tmp_path))
    assert [f.name for f in frames] == ['000000', '000001', '000003'] and left_out == 2


def test_a_map_that_is_turned_as_a_whole_is_recognised():
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    true = np.random.default_rng(0).uniform(0, 20, (50, 2))
    a = math.radians(0.7)
    est = true @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]) + (0.1, -0.2)
    left, turn = m.aligned_error(est, true)
    assert left.max() < 1e-9 and turn == pytest.approx(-0.7)
