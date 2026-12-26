"""Reads what picture_recorder.py saved during a run: <run>/pictures. Needs neither ROS nor the neural network."""
import csv
import json
import math
import os
from collections.abc import Callable
from dataclasses import dataclass, replace

import cv2
import numpy as np
from langrobot_mapscale import camera_noise, pictures

from langrobot_depth3d.cloud import View

DEPTH_UNIT_M = 0.001
OPENGL = np.diag([1.0, -1.0, -1.0, 1.0])


@dataclass(frozen=True)
class Shot:
    name: str                    # robot1/front/000001
    folder: str
    pose: np.ndarray             # 4 x 4 world <- camera, z forward
    errors: 'Callable | None' = None     # what a real camera would do to the exact depth of the simulation

    def rgb(self) -> np.ndarray:
        f = os.path.join(self.folder, 'color', self.name.rsplit('/', 1)[1] + '.jpg')
        img = cv2.imread(f)
        if img is None:
            raise FileNotFoundError(f'{f} is missing or damaged')
        return img[:, :, ::-1]

    def covered(self) -> 'np.ndarray | None':
        """Where the real camera has a picture; None: everywhere (simulation)."""
        f = os.path.join(self.folder, 'covered.png')
        if not os.path.exists(f):                    # not asked OpenCV: newer versions print a warning for every picture
            return None
        m = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if m is None:
            raise FileNotFoundError(f'{f} is damaged')
        return m > 0

    @property
    def depth_file(self) -> str:
        return os.path.join(self.folder, 'depth', self.name.rsplit('/', 1)[1] + '.png')

    def has_depth(self) -> bool:
        return os.path.exists(self.depth_file)

    def measured(self) -> 'np.ndarray | None':
        """Depth [m] that the camera measured (simulation: the exact one); None when it was not saved."""
        d = read_depth(self.depth_file)
        return d if d is None or self.errors is None else self.errors(d).astype(np.float32)


def read_depth(path: str) -> 'np.ndarray | None':
    d = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    return None if d is None else d.astype(np.float32) * DEPTH_UNIT_M


def write_depth(path: str, depth) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    part = path + '.part.png'
    if not cv2.imwrite(part, pictures.depth_to_png(depth)):
        raise OSError(f'{path} could not be written')
    os.replace(part, path)                       # there is never half a file under the right name


def read(folder: str):
    """Camera (w h fl_x fl_y cx cy) and every picture with the place the robot itself believed in."""
    path = os.path.join(folder, 'camera.json')
    if not os.path.exists(path):
        raise FileNotFoundError(f'{path}: no pictures were saved in this run (./langrobot explore --pictures)')
    with open(path) as fh:
        info = json.load(fh)
    cam, shots = {k: info[k] for k in ('w', 'h', 'fl_x', 'fl_y', 'cx', 'cy')}, []
    for robot in info['robots']:
        for camera in info['mounts']:
            d = os.path.join(folder, robot, camera)
            with open(os.path.join(d, 'frames.csv')) as fh:
                for q in csv.DictReader(fh):
                    v = [float(q[k] or 'nan') if q[k] is not None else float('nan') for k in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
                    if np.isfinite(v).all():                               # the last line may be cut off when the robot lost its power
                        shots.append(Shot(f'{robot}/{camera}/{q["file"]}', d, pictures.camera_matrix(v[:3], v[3:])))
    return cam, shots


def kept_all(folder: str) -> bool:
    """The robots saved every photo they took in passing (picture_rule:=all); False also for runs before 2026-12-26, which do not say it."""
    with open(os.path.join(folder, 'camera.json')) as fh:
        return json.load(fh).get('save_rule') == 'all'


def with_camera_errors(shots: list, cam: dict, noise: camera_noise.Noise) -> list:
    """The same pictures, their exact depth of the simulation spoiled as a real camera would. Every robot has a camera, with its own error of calibration."""
    robots = sorted({s.name.split('/')[0] for s in shots})
    fov = 2 * math.atan(cam['w'] / 2 / cam['fl_x'])

    def spoil(s):
        robot, number = robots.index(s.name.split('/')[0]), int(s.name.rsplit('/', 1)[1])
        return replace(s, errors=lambda d: camera_noise.disturb(d, fov, noise, robot, number))
    return [spoil(s) for s in shots]


def true_poses(folder: str) -> dict:
    """Name -> true pose of the simulation, from the data set (pictures_dataset.py); empty on a real robot."""
    path = os.path.join(folder, 'transforms.json')
    if not os.path.exists(path):
        return {}
    with open(path) as fh:
        frames = json.load(fh)['frames']
    return {name_of(f['file_path']): np.array(f['transform_matrix']) @ OPENGL for f in frames}


def name_of(file_path: str) -> str:
    """robot1/front/color/000001.jpg -> robot1/front/000001"""
    robot, camera, _, file = file_path.replace('./', '').split('/')
    return f'{robot}/{camera}/{os.path.splitext(file)[0]}'


def view(shot: Shot, depth_file: 'str | None', pose=None) -> View:
    """A picture for cloud.py. depth_file: what the network said; None: what the camera measured."""
    def depth():
        d = read_depth(depth_file) if depth_file else shot.measured()
        if d is None:
            raise FileNotFoundError(f'no depth for {shot.name}')
        seen = shot.covered()
        return d if seen is None else np.where(seen, d, 0.0)
    return View(depth, shot.rgb, shot.pose if pose is None else pose, shot.name.rsplit('/', 1)[0])
