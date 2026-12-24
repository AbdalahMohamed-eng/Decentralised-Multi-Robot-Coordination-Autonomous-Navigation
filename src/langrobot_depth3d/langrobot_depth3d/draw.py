"""Picture of a coloured cloud from a chosen place, without a graphics card."""
import cv2
import numpy as np


def draw(points, colours, eye, to, size=(1600, 900), fov_deg=52.0, top_m=4.7, back=245, dot_m=0.05) -> np.ndarray:
    """RGB picture. eye, to: camera and what it looks at [m]. top_m: higher points are left out, so that one can look in from above."""
    points = np.asarray(points, float)
    keep = points[:, 2] < top_m
    p, c = points[keep], np.asarray(colours)[keep]
    w, h = size
    f = w / 2 / np.tan(np.radians(fov_deg) / 2)
    z = np.subtract(to, eye) / np.linalg.norm(np.subtract(to, eye))
    x = np.cross(z, (0, 0, 1))
    x = x / np.linalg.norm(x)
    q = (p - eye) @ np.stack([x, np.cross(z, x), z], 1)
    ahead = q[:, 2] > 0.3
    q, c = q[ahead], c[ahead]
    order = np.argsort(-q[:, 2])                                # far ones first, near ones over them
    q, c = q[order], c[order]
    u, v = q[:, 0] / q[:, 2] * f + w / 2, q[:, 1] / q[:, 2] * f + h / 2
    half = np.clip(dot_m * f / q[:, 2] / 2, 0.5, 6)
    img = np.full((h, w, 3), back, np.uint8)
    on = (u > -9) & (u < w + 9) & (v > -9) & (v < h + 9)
    for a, b, s, k in zip(u[on], v[on], half[on], c[on].tolist(), strict=True):
        cv2.rectangle(img, (round(a - s), round(b - s)), (round(a + s) - 1, round(b + s) - 1), k, -1)
    return img


def from_above(points, colours, **kw) -> np.ndarray:
    """The whole cloud from one corner, however large it is."""
    p = np.asarray(points, float)
    if not len(p):
        raise ValueError('the cloud is empty')
    low, high = np.percentile(p[:, :2], 1, 0), np.percentile(p[:, :2], 99, 0)
    mid, wide = (low + high) / 2, float(np.hypot(*(high - low)))
    return draw(p, colours, np.array([mid[0] - 0.55 * wide, mid[1] - 0.75 * wide, 0.55 * wide]), np.array([*mid, 0.0]), **kw)
