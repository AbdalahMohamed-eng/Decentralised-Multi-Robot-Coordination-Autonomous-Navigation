"""Errors of a real stereo depth camera, added to the exact depth picture of the simulation (launch argument camera_noise:=true). Pure numpy.

Gazebo's depth camera makes no error at all. A stereo camera measures a shift between two pictures; its error in the distance therefore grows with the
square of the distance. Values: config/sensors.yaml, noise. Deterministic: the same seed and picture number give the same errors."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Noise:
    baseline_m: float = 0.095    # between the two lenses
    shift_px: float = 0.1        # standard deviation of the measured shift, in pixels of the camera's own picture
    own_width: int = 848         # [px] width of that picture; ours is a smaller copy
    patch_px: int = 3            # neighbouring pixels share their error (the camera compares patches)
    bias: float = 0.01           # every distance wrong by up to this share, the same for the whole run (calibration)
    holes: float = 0.02          # share of the picture without a measurement, in patches
    edge: float = 0.10           # a step of this share between neighbours: no measurement, half of the time
    near_m: float = 0.0          # nearer than this there is no measurement; 0: no such limit
    left_band: bool = False      # no measurement at the left edge, where the right lens does not see what the left one sees: f * baseline / distance pixels


def _patches(rng, shape, size, draw):
    small = draw(tuple(-(-n // size) + 1 for n in shape))
    r0, c0 = rng.integers(0, size, 2)                                   # the patches do not lie in the same place in every picture
    return np.repeat(np.repeat(small, size, 0), size, 1)[r0:r0 + shape[0], c0:c0 + shape[1]]


def disturb(depth, fov: float, n: Noise, seed: int, number: int) -> np.ndarray:
    """depth [m], as a real camera would have measured it. 0: no measurement.
    Infinite (farther than the simulated camera shows) stays: a real one still measures there, roughly, and the scan only needs to know "far"."""
    d = np.asarray(depth, float)
    rng = np.random.default_rng([seed, number])
    bias = np.random.default_rng(seed).uniform(-n.bias, n.bias)
    ok = np.isfinite(d) & (d > 0)
    z = np.where(ok, d, 1.0)
    f = n.own_width / 2 / np.tan(fov / 2)
    error = z * z * n.shift_px / (f * n.baseline_m) * _patches(rng, d.shape, n.patch_px, rng.standard_normal)
    lost = _patches(rng, d.shape, 2 * n.patch_px, rng.random) < n.holes
    step = np.zeros(d.shape, bool)
    for axis in (0, 1):
        a, b = np.moveaxis(z, axis, 0), np.moveaxis(step, axis, 0)
        jump = np.abs(a[1:] - a[:-1]) > n.edge * np.minimum(a[1:], a[:-1])
        b[1:] |= jump
        b[:-1] |= jump
    lost |= step & (rng.random(d.shape) < 0.5)
    lost |= ok & (z < n.near_m)
    if n.left_band:
        f_here = d.shape[1] / 2 / np.tan(fov / 2)
        lost |= ok & (np.arange(d.shape[1]) + 0.5 < f_here * n.baseline_m / z)
    return np.where(lost, 0.0, np.where(ok, z * (1 + bias) + error, np.where(np.isposinf(d), np.inf, 0.0)))
