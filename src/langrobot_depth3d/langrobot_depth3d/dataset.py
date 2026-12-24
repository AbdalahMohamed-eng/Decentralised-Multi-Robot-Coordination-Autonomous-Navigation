"""Pictures with a known depth, for training and judging the network: the data set that pictures_dataset.py makes from a simulated run, or the pictures of a
robot whose depth camera was saved with them (picture_depth:=true). No PyTorch."""
import json
import os
import random
from dataclasses import dataclass

import cv2
import numpy as np

from langrobot_depth3d import recording

LISTS = ('train', 'val', 'test')


@dataclass(frozen=True)
class Example:
    """One picture; folder: <run>/pictures."""
    folder: str
    name: str
    shot: recording.Shot
    mask: 'str | None' = None                    # picture that is black where another robot stands

    def rgb(self) -> np.ndarray:
        return self.shot.rgb()

    def depth(self, far_m: float) -> np.ndarray:
        """[m]; 0: not measured, too far, another robot, or outside the real camera's picture"""
        d = self.shot.measured()
        if d is None:
            raise FileNotFoundError(f'no depth was saved for {self.name}')
        d = np.where(np.isfinite(d) & (d <= far_m), d, 0.0).astype(np.float32)
        for hidden in (None if self.mask is None else cv2.imread(self.mask, cv2.IMREAD_GRAYSCALE) == 0,
                       None if self.shot.covered() is None else ~self.shot.covered()):
            if hidden is not None:
                d[hidden] = 0
        return d


def read(folder: str) -> dict:
    """list name -> examples. With split.json as it says there; without (a real robot) every tenth picture is for the check and none for the test:
    pictures of the same hall cannot show how good the network is somewhere else."""
    _, shots = recording.read(folder)
    by = {s.name: s for s in shots}
    split, masks = os.path.join(folder, 'split.json'), {}
    if not os.path.exists(split):
        every = [Example(folder, s.name, s) for s in shots]
        return {'train': [e for i, e in enumerate(every) if i % 10], 'val': every[::10], 'test': []}
    if os.path.exists(os.path.join(folder, 'transforms.json')):
        with open(os.path.join(folder, 'transforms.json')) as fh:
            masks = {recording.name_of(f['file_path']): os.path.join(folder, f['mask_path']) for f in json.load(fh)['frames'] if 'mask_path' in f}
    with open(split) as fh:
        lists = json.load(fh)
    return {k: [Example(folder, recording.name_of(n), by[recording.name_of(n)], masks.get(recording.name_of(n))) for n in lists[k]] for k in LISTS}


def vary(rgb, rng: random.Random) -> np.ndarray:
    """Simulated pictures are too clean: other light, contrast, colour, blur and noise."""
    x = np.asarray(rgb, np.float32) / 255
    x = x ** rng.uniform(0.7, 1.4)
    x = (x - 0.5) * rng.uniform(0.75, 1.25) + 0.5 + rng.uniform(-0.12, 0.12)
    x = x * np.array([rng.uniform(0.9, 1.1) for _ in range(3)], np.float32)
    if rng.random() < 0.3:
        x = cv2.GaussianBlur(x, (0, 0), rng.uniform(0.4, 1.3))
    if rng.random() < 0.5:
        x = x + np.random.default_rng(rng.getrandbits(32)).normal(0, rng.uniform(0.005, 0.04), x.shape)
    return (np.clip(x, 0, 1) * 255).astype(np.uint8)


def errors(guess, depth) -> 'dict | None':
    """How far a guess is from the depth of a picture; None when fewer than 500 pixels are known. abs_rel: mean error as a share of the distance."""
    ok = depth > 0.05
    p, d = np.clip(guess[ok], 1e-3, None), depth[ok]
    if d.size < 500:
        return None
    r = np.maximum(p / d, d / p)
    return {'abs_rel': float(np.mean(np.abs(p - d) / d)), 'rmse_m': float(np.sqrt(np.mean((p - d) ** 2))), 'within_25_pct': float((r < 1.25).mean()),
            'scale': float(np.median(p / d))}


def mean(rows) -> dict:
    rows = [r for r in rows if r]
    if not rows:
        raise ValueError('no picture with enough known depth')
    return {k: round(float(np.mean([r[k] for r in rows])), 4) for k in rows[0]}
