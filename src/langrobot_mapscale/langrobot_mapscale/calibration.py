"""Lens data of a real camera (sensor_msgs/CameraInfo). Pure numpy, no ROS.

Everything behind the camera (depthscan.py, pictures.py, the 2D-to-3D model) works with one ideal camera: no distortion, square pixels, the optical
centre in the middle, the field of view of config/sensors.yaml. A picture of a real camera is brought into that shape first (lookup, apply). The
model therefore sees the view it was trained with, whatever camera is on the robot. Where the real camera has no picture there is none: 0.

Axes as in ROS camera_optical frames: x right, y down, z forward. Pixel i covers i to i + 1 here; CameraInfo puts the middle of pixel 0 at 0, which
from_info() corrects by half a pixel."""
import math
from dataclasses import dataclass

import numpy as np

MODELS = ('', 'plumb_bob', 'rational_polynomial')
FLOOR_TILT_DEG = 6.0         # floor(): the camera may sit this much differently from what is believed
FLOOR_BAND_M = 0.02          # floor(): so near to the plane is floor
FLOOR_PIXELS = 300           # floor(): fewer are no answer
NEAR_FACTOR = 1.5            # the lens formula is only trusted this far beyond the picture's own corner; further out it can turn back into the picture


@dataclass(frozen=True)
class Camera:
    w: int
    h: int
    fx: float
    fy: float
    cx: float
    cy: float
    d: tuple = ()            # k1 k2 p1 p2 [k3 [k4 k5 k6]], as in OpenCV and CameraInfo

    def is_ideal(self) -> bool:
        return not any(self.d)


def ideal(w: int, h: int, fov: float) -> Camera:
    """The camera the rest of the software expects: horizontal field of view [rad], square pixels, centred."""
    f = w / 2 / math.tan(fov / 2)
    return Camera(int(w), int(h), f, f, w / 2, h / 2)


def from_info(width: int, height: int, k, d, model: str = 'plumb_bob') -> Camera:
    """From the fields of a CameraInfo message. ValueError when it is not calibrated or uses a lens model that is not supported (fisheye)."""
    k, d = [float(v) for v in k], tuple(float(v) for v in d)
    if len(k) != 9 or k[0] <= 0 or k[4] <= 0 or width <= 0 or height <= 0:
        raise ValueError('CameraInfo without calibration: size or focal length is 0')
    if model not in MODELS or len(d) not in (0, 4, 5, 8):
        raise ValueError(f'lens model {model!r} with {len(d)} numbers is not supported')
    if not all(math.isfinite(v) for v in (*k, *d)):
        raise ValueError('CameraInfo holds a number that is not finite')
    return Camera(int(width), int(height), k[0], k[4], k[2] + 0.5, k[5] + 0.5, d)


def fov(cam: Camera) -> float:
    """Horizontal field of view [rad] without distortion."""
    return math.atan(cam.cx / cam.fx) + math.atan((cam.w - cam.cx) / cam.fx)


def distort(x, y, d):
    """Where a ray (x, y at depth 1) lands on the picture plane at depth 1 of a lens with the numbers d."""
    if not any(d):
        return x, y
    k1, k2, p1, p2, k3, k4, k5, k6 = (*d, *([0.0] * (8 - len(d))))
    r2 = x * x + y * y
    g = (1 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1 + r2 * (k4 + r2 * (k5 + r2 * k6)))
    return x * g + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * g + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y


def lookup(real: Camera, want: Camera):
    """For every pixel of the picture we want: column and row of the real picture's pixel that looks the same way (float32, middle of pixel 0 at 0,
    as cv2.remap expects), -1 where the real camera sees nothing."""
    c, r = np.meshgrid(np.arange(want.w) + 0.5, np.arange(want.h) + 0.5)
    x, y = (c - want.cx) / want.fx, (r - want.cy) / want.fy
    u, v = distort(x, y, real.d)
    u, v = u * real.fx + real.cx, v * real.fy + real.cy
    corner = max(math.hypot((a - real.cx) / real.fx, (b - real.cy) / real.fy) for a in (0, real.w) for b in (0, real.h))
    ok = (u >= 0) & (u < real.w) & (v >= 0) & (v < real.h) & (np.hypot(x, y) < NEAR_FACTOR * corner)
    return np.where(ok, u - 0.5, -1).astype(np.float32), np.where(ok, v - 0.5, -1).astype(np.float32)


def nearest(img, table, nothing=0):
    """The picture we want from the real one, nearest pixel: for depth, where a mean of two distances is a distance that does not exist."""
    u, v = table
    img = np.asarray(img)
    c, r = (np.clip(np.rint(q).astype(int), 0, n - 1) for q, n in ((u, img.shape[1]), (v, img.shape[0])))
    return np.where(u > -1, img[r, c], np.asarray(nothing, img.dtype))


def covered(table) -> float:
    """Share of the wanted picture that the real camera sees."""
    return float((table[0] > -1).mean())


def floor(depth, cam: Camera, height: float, up: float, seed: int = 0):
    """How the camera really sits, from one depth picture [m] of a flat floor: dict with height [m], up [rad] (tilt upwards), roll [rad] (positive: the
    camera leans to its right), share (of the pixels that could be floor, how many lie within 2 cm of the plane) and pixels. cam must be ideal;
    height and up are what the software believes. None when too little floor is in the picture."""
    d = np.asarray(depth, float)
    r, c = np.nonzero(np.isfinite(d) & (d > 0.3) & (d < 4.0))
    z = d[r, c]
    p = np.column_stack([(c + 0.5 - cam.cx) / cam.fx * z, (r + 0.5 - cam.cy) / cam.fy * z, z])
    down = np.array([0.0, math.cos(up), -math.sin(up)])                # the direction of gravity in the camera's axes, as believed
    drop = p @ down
    p = p[np.abs(drop - height) < 0.10 + math.tan(math.radians(FLOOR_TILT_DEG)) * p[:, 2]]
    if len(p) < FLOOR_PIXELS:
        return None
    rng, best = np.random.default_rng(seed), None
    for _ in range(200):
        a, b, e = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, e - a)
        if np.linalg.norm(n) < 1e-3:
            continue
        n = n / np.linalg.norm(n) * np.sign(n @ down)
        if n @ down < math.cos(math.radians(2 * FLOOR_TILT_DEG)):       # a wall or a shelf
            continue
        on = np.abs(p @ n - a @ n) < FLOOR_BAND_M
        if best is None or on.sum() > best.sum():
            best = on
    if best is None or best.sum() < FLOOR_PIXELS:
        return None
    share, on = float(best.mean()), best
    for _ in range(5):                                                  # plane through them; then only what fits it well: the foot of a wall does not
        q = p[on]
        n = np.linalg.svd(q - q.mean(0), full_matrices=False)[2][2]
        n = n * np.sign(n @ down)
        off = np.abs(p @ n - q.mean(0) @ n)
        on = off < np.clip(4 * np.median(off[on]), 0.001, FLOOR_BAND_M)
    return {'height': float(q.mean(0) @ n), 'up': math.atan2(-n[2], math.hypot(n[0], n[1])), 'roll': math.atan2(-n[0], n[1]),
            'share': share, 'pixels': len(q)}
