"""Depth image -> planar scan, pure numpy (node: scripts/depth_scan.py). REP 117/118 values: +inf = nothing within the
range (free up to range_max), NaN = no measurement (unknown), a finite range = the nearest obstacle of that column.

Unlike depthimage_to_laserscan it (1) looks at every height that can hit the robot, not one pixel row, and leaves the
floor out, and (2) keeps 'nothing there' and 'not measured' apart: the map may only be cleared by the first."""
import math

import numpy as np


def angles(width: int, fov: float):
    """Bearing of every image column in the scan frame (x forward, y left), ascending, and its increment for LaserScan.
    The scan is resampled to equal angles, a pinhole image has equal tangents."""
    n = int(width)
    inc = fov / (n - 1)
    return -fov / 2 + inc * np.arange(n), inc


def depth_to_scan(depth, fov: float, height: float, obstacle_height, rng, pitch: float = 0.0):
    """depth [m] (rows x cols, distance along the optical axis; <= 0 or NaN = no measurement, +inf = beyond the sensor's
    range); fov horizontal [rad], square pixels; height of the camera above the floor; obstacle_height (low, high) above
    the floor; rng (min, max); pitch [rad] > 0 = camera looks down. Returns the ranges per angles(cols, fov)."""
    d = np.asarray(depth, float)
    rows, cols = d.shape
    f = cols / 2 / math.tan(fov / 2)
    right = (np.arange(cols) + 0.5 - cols / 2) / f                  # tangent to the right per column
    down = (np.arange(rows) + 0.5 - rows / 2) / f
    valid = np.isfinite(d) & (d > 0)
    c, s = math.cos(pitch), math.sin(pitch)
    z = np.where(valid, d, 0.0)
    forward = z * (c - s * down[:, None])
    above = height - z * (s + c * down[:, None])                    # height of the point over the floor
    dist = np.hypot(forward, z * right[None, :])
    low, high = obstacle_height
    obstacle = valid & (above > low) & (above < high) & (dist >= rng[0]) & (dist <= rng[1])
    nearest = np.where(obstacle, dist, np.inf).min(axis=0)
    # a column is free only if it was measured where obstacles would be: the rows around the horizon
    rows_used = np.abs(down * rng[1]) < max(height - low, high - height)
    seen = (valid | np.isposinf(d))[rows_used] if rows_used.any() else (valid | np.isposinf(d))
    out = np.where(np.isfinite(nearest), nearest, np.where(seen.mean(axis=0) >= 0.5, np.inf, np.nan))
    want, _ = angles(cols, fov)
    col = cols / 2 - np.tan(want) * f - 0.5                         # column that looks along each scan angle
    return out[np.clip(np.rint(col).astype(int), 0, cols - 1)]
