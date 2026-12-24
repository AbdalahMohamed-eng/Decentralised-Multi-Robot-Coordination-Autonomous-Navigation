"""Depth image -> planar scan, pure numpy (node: scripts/depth_scan.py). REP 117/118 values: +inf = nothing within the
range (free up to range_max), NaN = no measurement (unknown), a finite range = the nearest obstacle of that column.
Something nearer than the range is NaN too. It was +inf until n7_pictures_front3 (2026-12-23): robots with the nose at a wall cleared 5 m of floor
behind it, 18 m2 outside the hall.

Unlike depthimage_to_laserscan it (1) looks at every height that can hit the robot, not one pixel row, and leaves the
floor out, and (2) keeps 'nothing there' and 'not measured' apart: the map may only be cleared by the first."""
import math
from functools import lru_cache

import numpy as np


WHOLE_BAND = 0.95               # share of the rows round the horizon that a direction must have to be called free


def angles(width: int, fov: float):
    """Bearing of every image column in the scan frame (x forward, y left), ascending, and its increment for LaserScan.
    The scan is resampled to equal angles, a pinhole image has equal tangents."""
    n = int(width)
    inc = fov / (n - 1)
    return -fov / 2 + inc * np.arange(n), inc


@lru_cache(maxsize=4)
def _tilted(rows: int, cols: int, fov: float, pitch: float, slope: float):
    """For a camera that looks up or down, per picture row and scan angle: the column of the pixel that looks there, whether there is one, its
    horizontal distance and drop per metre of depth, and whether it looks where obstacles would be (within +-slope of the horizontal)."""
    f = cols / 2 / math.tan(fov / 2)
    down = ((np.arange(rows) + 0.5 - rows / 2) / f)[:, None]
    c, s = math.cos(pitch), math.sin(pitch)
    forward, drop = c - s * down, s + c * down
    right = -np.tan(angles(cols, fov)[0])[None, :] * forward
    exact = cols / 2 + right * f - 0.5
    col, inside = np.rint(exact).astype(int), (exact >= -0.51) & (exact <= cols - 0.49) & (forward > 0)      # half a pixel beside the last one counts
    return np.clip(col, 0, cols - 1), inside, np.hypot(forward, right), drop, inside & (np.abs(drop) < slope * forward)


def _nearest(dist, body, rng, min_pixels):
    """Per column the distance of the nearest obstacle, inf without one. min_pixels > 1: the distance that many pixels reach, so that a few wrong
    pixels of a real camera are no obstacle."""
    near = np.where(body & (dist >= rng[0]) & (dist <= rng[1]), dist, np.inf)
    return near.min(axis=0) if min_pixels <= 1 else np.partition(near, min_pixels - 1, axis=0)[min_pixels - 1]


def _scan_tilted(d, fov, height, obstacle_height, rng, pitch, min_pixels, floor_slack):
    """depth_to_scan for pitch != 0: a column of a tilted picture is no longer one direction."""
    rows, cols = d.shape
    low, high = obstacle_height
    col, inside, way, drop, level = _tilted(rows, cols, float(fov), float(pitch), max(height - low, high - height) / rng[1])
    d = np.take_along_axis(d, col, axis=1)
    valid = np.isfinite(d) & (d > 0)
    z = np.where(valid, d, 0.0)
    dist, above = z * way, height - z * drop
    body = valid & inside & (above > low + floor_slack * dist) & (above < high)
    nearest = _nearest(dist, body, rng, min_pixels)
    too_near = (body & (dist < rng[0])).sum(axis=0) >= min_pixels
    looked, seen = level.sum(axis=0), ((valid | np.isposinf(d)) & level).sum(axis=0)
    # free only where the picture covers the whole band in which an obstacle would show. At its edge the tilted picture has the part above the horizon
    # alone and looks over a wall: one wrong ray in every scan, 10 m2 of floor behind the walls (n7_pictures_front5 2026-12-23)
    free = (looked >= WHOLE_BAND * looked.max()) & (seen >= 0.5 * looked)
    return np.where(too_near, np.nan, np.where(np.isfinite(nearest), nearest, np.where(free, np.inf, np.nan)))


def depth_to_scan(depth, fov: float, height: float, obstacle_height, rng, pitch: float = 0.0, min_pixels: int = 1, floor_slack: float = 0.0):
    """depth [m] (rows x cols, distance along the optical axis; <= 0 or NaN = no measurement, +inf = beyond the sensor's
    range); fov horizontal [rad], square pixels; height of the camera above the floor; obstacle_height (low, high) above
    the floor; rng (min, max); pitch [rad] > 0 = camera looks down. For a camera that makes errors: min_pixels that an obstacle must have in a column,
    floor_slack [m per m] by which the lower limit rises with the distance (tilt not known exactly). Returns the ranges per angles(cols, fov)."""
    d = np.asarray(depth, float)
    if pitch:
        return _scan_tilted(d, fov, height, obstacle_height, rng, pitch, min_pixels, floor_slack)
    rows, cols = d.shape
    f = cols / 2 / math.tan(fov / 2)
    right = (np.arange(cols) + 0.5 - cols / 2) / f                  # tangent to the right per column
    down = (np.arange(rows) + 0.5 - rows / 2) / f
    valid = np.isfinite(d) & (d > 0)
    z = np.where(valid, d, 0.0)
    above = height - z * down[:, None]                              # height of the point over the floor
    dist = np.hypot(z, z * right[None, :])
    low, high = obstacle_height
    body = valid & (above > low + floor_slack * dist) & (above < high)
    nearest = _nearest(dist, body, rng, min_pixels)
    # a column is free only if it was measured where obstacles would be: the rows around the horizon
    rows_used = np.abs(down * rng[1]) < max(height - low, high - height)
    seen = (valid | np.isposinf(d))[rows_used] if rows_used.any() else (valid | np.isposinf(d))
    out = np.where(np.isfinite(nearest), nearest, np.where(seen.mean(axis=0) >= 0.5, np.inf, np.nan))
    out[(body & (dist < rng[0])).sum(axis=0) >= min_pixels] = np.nan              # nearer than the camera measures: something is there, so never 'free'
    want, _ = angles(cols, fov)
    col = cols / 2 - np.tan(want) * f - 0.5                         # column that looks along each scan angle
    return out[np.clip(np.rint(col).astype(int), 0, cols - 1)]
