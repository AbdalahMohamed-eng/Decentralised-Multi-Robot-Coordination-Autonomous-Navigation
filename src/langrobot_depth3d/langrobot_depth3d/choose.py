"""Which photos of a run are enough? Every robot keeps each photo it takes in passing (launch argument picture_rule:=all); after the drive the smallest set is
chosen that still shows everything. Needs only the measured depth and the places the robots believed in, so it works the same on real robots.

Until 2026-12-26 the robots decided on the spot. They threw away photos that showed the upper part of a wall or a piece of floor, because the 2D map
said that the place had enough, and drove back for others later (n7_fact_dc3: 32 of 56 photo trips showed almost nothing new).

    1. surfaces(): the hall is cut into cubes; a photo shows a cube when enough of its points lie in it.
    2. smallest(): the photo that adds the most cubes first, then the next, until the best one left adds fewer than min_gain.
So no surface is left out that is larger than min_gain cubes in one photo, wherever it is."""
import heapq
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from langrobot_mapscale.pictures import back_project

from langrobot_depth3d import cloud

OFFSET, BASE = 1 << 20, 1 << 21                  # as cloud.py: cube numbers may be negative; 21 bits per axis


@dataclass(frozen=True)
class Settings:
    """Values and where they come from: config/depth3d.yaml."""
    cube_m: float = 0.25
    step_px: int = 3
    min_points: int = 6          # so many of a photo's points in a cube: it shows it
    min_photos: int = 2          # a cube that fewer photos show does not count: most of those are errors of the depth
    min_gain: int = 6            # cubes that a photo must add


def surfaces(view: cloud.View, cam: dict, s: Settings, c: cloud.Settings) -> np.ndarray:
    """The numbers of the cubes that this photo shows, no farther away than the cloud uses its depth (c: near_m, far_m, low_far_m, high_m)."""
    p, _, _ = back_project(cloud.clean(view.depth(), c), cam, view.pose, s.step_px)
    way = np.linalg.norm(p - view.pose[:3, 3], axis=1)                   # not the depth: what lies at the edge of a photo is up to 1.4 times farther away
    p = p[way <= np.where((c.low_far_m > 0) & (p[:, 2] < c.high_m), min(c.low_far_m, c.far_m), c.far_m)]
    q = np.floor(p / s.cube_m).astype(np.int64) + OFFSET
    number, n = np.unique((q[:, 0] * BASE + q[:, 1]) * BASE + q[:, 2], return_counts=True)
    return number[n >= s.min_points]


def smallest(shown: Sequence[np.ndarray], s: Settings) -> list:
    """The photos (their numbers in shown) that are enough, in the order of what they add."""
    if not len(shown):
        return []
    number, n = np.unique(np.concatenate(shown), return_counts=True)
    counts = number[n >= s.min_photos]
    if not len(counts):
        return []
    mine = []
    for q in shown:
        k = np.minimum(np.searchsorted(counts, q), len(counts) - 1)
        mine.append(k[counts[k] == q])
    have, chosen = np.zeros(len(counts), bool), []
    left = [(-len(q), i) for i, q in enumerate(mine)]                    # what a photo adds only becomes less: only the first one is counted again
    heapq.heapify(left)
    while left:
        was, i = heapq.heappop(left)
        gain = int((~have[mine[i]]).sum())
        if gain < s.min_gain:
            continue
        if gain < -was:
            heapq.heappush(left, (-gain, i))
            continue
        have[mine[i]] = True
        chosen.append(i)
    return chosen


def photos(views: Sequence[cloud.View], cam: dict, s: Settings, c: cloud.Settings) -> list:
    """The numbers of the photos that are enough, in the order they were taken in."""
    return sorted(smallest([surfaces(v, cam, s, c) for v in views], s))
