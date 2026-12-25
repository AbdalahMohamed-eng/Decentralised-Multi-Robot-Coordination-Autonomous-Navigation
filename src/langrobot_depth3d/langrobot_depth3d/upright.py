"""Corrects the distances of the network with the 2D map of the hall. Needs neither ROS nor the neural network.

The network knows the floor well and the things that stand on it badly: n7_ware2 (2026-12-25), floor at most 5 % wrong in 78 % of the pixels, things between 0.1
and 2 m high in 24 %. The map (from the depth camera or the LiDAR of the team) says where these things stand, and in a hall they stand upright. So:
    1. scale_of_floor(): one factor per picture, so that the floor lies where it is.
    2. every column of the picture gets a factor, so that what is seen low above the floor lies on the first thing in that direction on the map.
    3. every pixel above the floor goes to the nearest thing on the map in its direction. Without one near it, it has no distance.
What the map does not show (it hangs, or was never seen low) is therefore missing."""
import os
from dataclasses import dataclass

import cv2
import numpy as np
import yaml
from scipy.ndimage import median_filter


@dataclass(frozen=True)
class Settings:
    """Chosen on the 251 pictures of n7_ware2 (2026-12-25); not tried in another hall yet."""
    near: float = 0.2                    # a pixel goes to a thing on the map that is at most this share of its distance away
    far_m: float = 7.0
    floor_m: float = 0.06                # [m] lower is floor
    low_m: tuple = (0.12, 0.6)           # [m] heights that the map shows
    floor_far_m: float = 4.0             # [m] floor nearer than this decides about the factor of the picture
    factor: tuple = (0.5, 1.6)           # a column whose factor is outside looks at something else than the map
    columns: int = 15                    # columns whose middle factor counts
    step_m: float = 0.025


@dataclass(frozen=True)
class Map:
    occupied: np.ndarray                 # rows from the lowest y on
    res: float
    x0: float
    y0: float


def read(path: str) -> Map:
    """A map as map_server writes it (yaml and pgm)."""
    with open(path) as fh:
        y = yaml.safe_load(fh)
    file = os.path.join(os.path.dirname(path), y['image'])
    img = cv2.imread(file, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f'{file} is missing or damaged')
    dark = img / 255.0 if y.get('negate') else 1.0 - img / 255.0
    return Map(dark[::-1] > float(y.get('occupied_thresh', 0.65)), float(y['resolution']), *(float(v) for v in y['origin'][:2]))


def rays(cam: dict, pose) -> np.ndarray:
    """Direction of every pixel in the hall, h x w x 3, for 1 m along the camera's axis."""
    v, u = np.mgrid[0:cam['h'], 0:cam['w']]
    return np.stack([(u + 0.5 - cam['cx']) / cam['fl_x'], (v + 0.5 - cam['cy']) / cam['fl_y'], np.ones(u.shape)], -1) @ np.asarray(pose)[:3, :3].T


def floor_of(ray, height: float) -> np.ndarray:
    """Depth of the floor in every pixel, 0 above the horizon."""
    down = ray[..., 2] < -0.02
    return np.where(down, -height / np.where(down, ray[..., 2], -1.0), 0.0)


def scale_of_floor(depth, floor, s: Settings) -> float:
    ok = (floor > 0.3) & (floor < s.floor_far_m) & (depth > 0)
    ok &= np.abs(depth / np.where(ok, floor, 1.0) - 1) < 0.35
    return float(np.median(floor[ok] / depth[ok])) if ok.sum() > 0.005 * depth.size else 1.0


def things(m: Map, eye, ray, s: Settings):
    """For every column of the picture: distances along the floor [m], and at which of them a thing on the map begins (columns x distances)."""
    middle = ray[len(ray) // 2, :, :2]
    way = middle / np.linalg.norm(middle, axis=1)[:, None]
    t = np.arange(0.2, s.far_m, s.step_m)
    c, r = (np.floor((eye[i] + way[:, i:i + 1] * t - o) / m.res).astype(int) for i, o in ((0, m.x0), (1, m.y0)))
    inside = (c >= 0) & (r >= 0) & (c < m.occupied.shape[1]) & (r < m.occupied.shape[0])
    hit = inside & m.occupied[np.where(inside, r, 0), np.where(inside, c, 0)]
    begins = hit.copy()
    begins[:, 1:] &= ~hit[:, :-1]
    return t + m.res / 2, begins


def correct(depth, cam: dict, pose, m: Map, s: Settings = Settings()) -> np.ndarray:  # noqa: B008 (frozen)
    """Depth of one picture [m] as the map allows it; 0: nothing that fits."""
    d, ray, eye = np.nan_to_num(np.asarray(depth, float), posinf=0.0), rays(cam, pose), np.asarray(pose)[:3, 3]
    floor, along = floor_of(ray, eye[2]), np.linalg.norm(ray[..., :2], axis=-1)
    d = d * scale_of_floor(d, floor, s)
    t, begins = things(m, eye, ray, s)
    z, factor = ray[..., 2] * d + eye[2], np.full(cam['w'], np.nan)
    low = np.where((d > 0) & (z > s.low_m[0]) & (z < s.low_m[1]), along * d, np.nan)
    for u in np.flatnonzero(begins.any(1) & (np.isfinite(low).sum(0) > 5)):
        k = t[begins[u].argmax()] / np.nanmedian(low[:, u])
        if s.factor[0] < k < s.factor[1]:
            factor[u] = k
    known = np.flatnonzero(np.isfinite(factor))
    if len(known) >= cam['w'] // 16:
        d = np.where((floor > 0) & (np.abs(d - floor) < s.floor_m * np.maximum(floor, 1.0)), floor,
                     d * median_filter(np.interp(np.arange(cam['w']), known, factor[known]), s.columns))
    is_floor = (floor > 0) & (ray[..., 2] * d + eye[2] < s.floor_m)
    out, far = np.where(is_floor, floor, 0.0), along * d
    for u in np.flatnonzero(begins.any(1)):
        at = t[begins[u]]
        rows = np.flatnonzero(~is_floor[:, u] & (d[:, u] > 0))
        to = at[np.abs(at[None] - far[rows, u][:, None]).argmin(1)]
        good = np.abs(to - far[rows, u]) < s.near * far[rows, u]
        out[rows[good], u] = to[good] / along[rows[good], u]
    return out
