"""Corrects where the cameras stood, so that what several robots saw lies on top of each other. Pure numpy and scipy.

A robot's position drifts slowly. The pictures of one robot are therefore cut into short pieces of its way; inside a piece the positions fit together, and each
piece may be moved as a whole: sideways, forward, turned (never up or tilted). All pieces are moved at the same time, by least squares:
    - where two pieces show the same surface, the surfaces should touch (distance of a point to the plane it belongs to: along a plain wall nothing pulls);
    - a piece should stay near the place its robot believed in, and two pieces that follow each other should not be torn apart;
    - every camera may measure all its distances a little too long or too short (camera_share). Without this unknown that error went into the places: with
      the errors of a real camera the places of a whole hall became worse, not better (n7_pictures_real2, 2026-12-24: 0.09 m before, 0.14 m after).
"""
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree


SAME_FOR_ALL = 1e6              # how firmly the mean of the cameras' errors is held at zero


@dataclass(frozen=True)
class Settings:
    """Values and where they come from: config/depth3d.yaml."""
    rounds: int = 0              # 0: the places stay as the robots believed
    piece_m: float = 2.5         # length of a piece of the way
    piece_pictures: int = 12
    low_m: float = 0.15          # the floor says nothing about the place
    reach_m: tuple = (0.5, 0.15)  # points of two pieces may belong together up to this distance: first round, last round
    normal_points: int = 12
    flat: float = 0.2            # how plane the neighbourhood of a point must be (smallest / middle spread); 0 is a perfect plane
    max_points: int = 1500       # per piece
    min_pairs: int = 60          # two pieces with fewer common points say nothing about each other
    pair_weight: float = 40.0    # so many independent points is one pair of pieces worth: neighbouring points make the same error
    touch_m: float = 0.05        # expected errors: of a point,
    start_m: float = 0.05        # of a robot's position at the start of the mission, where it was put by hand,
    start_deg: float = 0.5
    believed_m: float = 0.3      # and later,
    believed_deg: float = 1.5
    step_m: float = 0.05         # and from one piece to the next
    step_deg: float = 0.5
    camera_share: float = 0.0    # expected error of a camera's distances, the same share for all of them; 0: they are right


def pieces(positions, groups: Sequence, s: Settings) -> list:
    """Numbers of the pictures of every piece. groups: which robot (and camera); the pictures of one robot come in the order they were taken."""
    out, last, way = [], {}, 0.0
    for i, g in enumerate(groups):
        p = np.asarray(positions[i])[:2]
        if g in last:
            piece, before, way = last[g]
            way += float(np.hypot(*(p - before)))
            if way <= s.piece_m and len(piece) < s.piece_pictures:
                piece.append(i)
                last[g] = (piece, p, way)
                continue
        piece = [i]
        out.append(piece)
        last[g] = (piece, p, 0.0)
    return out


def move(c, centre, p):
    """Points or positions (n x 3) after the correction c = (dx, dy, turn) around centre."""
    co, si = np.cos(c[2]), np.sin(c[2])
    d = p[:, :2] - centre
    return np.column_stack([d[:, 0] * co - d[:, 1] * si + centre[0] + c[0], d[:, 0] * si + d[:, 1] * co + centre[1] + c[1], p[:, 2]])


def move_pose(c, centre, pose) -> np.ndarray:
    co, si = np.cos(c[2]), np.sin(c[2])
    out = np.array(pose, float)
    out[:3, :3] = np.array([[co, -si, 0], [si, co, 0], [0, 0, 1]]) @ out[:3, :3]
    out[:3, 3] = move(c, centre, out[None, :3, 3])[0]
    return out


def surfaces(p, eye, s: Settings, rng):
    """Points of a piece above the floor that lie on a plane, the directions in which those planes look (to the side they were seen from), and the way from
    the camera to each point."""
    p, eye = p[p[:, 2] > s.low_m], eye[p[:, 2] > s.low_m]
    if len(p) < max(s.min_pairs, s.normal_points):
        return p[:0], p[:0], p[:0]
    if len(p) > 4 * s.max_points:
        n = rng.choice(len(p), 4 * s.max_points, replace=False)
        p, eye = p[n], eye[n]
    near = p[cKDTree(p).query(p, s.normal_points)[1]]
    spread, axes = np.linalg.eigh(np.einsum('nki,nkj->nij', near - near.mean(1, keepdims=True), near - near.mean(1, keepdims=True)))
    normal = axes[:, :, 0] * np.where(((eye - p) * axes[:, :, 0]).sum(1) < 0, -1.0, 1.0)[:, None]
    good = (spread[:, 0] <= s.flat * spread[:, 1]) & (np.hypot(normal[:, 0], normal[:, 1]) > 0.7)       # upright planes only
    p, normal, eye = p[good], normal[good], eye[good]
    if len(p) > s.max_points:
        n = rng.choice(len(p), s.max_points, replace=False)
        p, normal, eye = p[n], normal[n], eye[n]
    return p, normal, p - eye


def settle(clouds: list, robots: Sequence, s: Settings, seed: int = 0):
    """clouds: for every piece its points (n x 3), at the places the robots believed in, and from where each was seen (n x 3).
    robots: whose piece it is, in the order of time.
    Returns the correction of every piece (dx, dy, turn), the point it turns around, how many pairs of pieces decided, and the factor for the distances
    of every piece (the same for all pieces of a robot; 1 without camera_share)."""
    rng, n = np.random.default_rng(seed), len(clouds)
    centre = np.array([c[:, :2].mean(0) if len(c) else (0.0, 0.0) for c, _ in clouds])
    data = [surfaces(c, eye, s, rng) for c, eye in clouds]
    fix, used = np.zeros((n, 3)), 0
    cameras = {r: k for k, r in enumerate(dict.fromkeys(robots))} if s.camera_share > 0 else {}
    owner, share, size = [3 * n + cameras.get(r, 0) for r in robots], np.zeros(len(cameras)), 3 * n + len(cameras)

    def turned(c, v):
        return np.column_stack([v[:, 0] * np.cos(c[2]) - v[:, 1] * np.sin(c[2]), v[:, 0] * np.sin(c[2]) + v[:, 1] * np.cos(c[2]), v[:, 2]])
    prior = np.tile(1 / np.array([s.believed_m, s.believed_m, np.radians(s.believed_deg)]) ** 2, (n, 1))
    chain = 1 / np.array([s.step_m, s.step_m, np.radians(s.step_deg)]) ** 2
    follows, last = [], {}
    for i, r in enumerate(robots):
        if r in last:
            follows.append((last[r], i))
        else:
            prior[i] = 1 / np.array([s.start_m, s.start_m, np.radians(s.start_deg)]) ** 2
        last[r] = i
    for turn in range(s.rounds):
        reach = s.reach_m[0] * (s.reach_m[1] / s.reach_m[0]) ** (turn / max(1, s.rounds - 1))
        now = [move(fix[i], centre[i], p + v * share[owner[i] - 3 * n] if cameras else p) for i, (p, _, v) in enumerate(data)]
        nor, ray = ([turned(f, q[k]) for f, q in zip(fix, data, strict=True)] for k in (1, 2))
        trees = [cKDTree(p) if len(p) else None for p in now]
        low, high = (np.array([f(p[:, :2], 0) if len(p) else (np.nan, np.nan) for p in now]) for f in (np.min, np.max))
        big, right, used = np.zeros((size, size)), np.zeros(size), 0
        for a in range(n):
            meets = ((low[a] <= high + reach) & (low <= high[a] + reach)).all(1)              # never true for a piece without points
            for b in np.flatnonzero(meets):
                if a == b:
                    continue
                d, j = trees[b].query(now[a], distance_upper_bound=reach)
                k = np.flatnonzero(np.isfinite(d))
                k = k[(nor[a][k] * nor[b][j[k]]).sum(1) > 0.8]       # the back of a thin rack looks the other way than its front
                if len(k) < s.min_pairs:
                    continue
                p, q, m = now[a][k], now[b][j[k]], nor[b][j[k]]
                r = ((p - q) * m).sum(1)
                w = 1 / np.maximum(1, np.abs(r) / s.touch_m) / s.touch_m ** 2 * s.pair_weight / len(k)
                rows = np.column_stack([m[:, 0], m[:, 1], m[:, 1] * (p[:, 0] - centre[a][0] - fix[a][0]) - m[:, 0] * (p[:, 1] - centre[a][1] - fix[a][1]),
                                        -m[:, 0], -m[:, 1], -m[:, 1] * (q[:, 0] - centre[b][0] - fix[b][0]) + m[:, 0] * (q[:, 1] - centre[b][1] - fix[b][1])])
                at = np.r_[3 * a:3 * a + 3, 3 * b:3 * b + 3]
                if cameras and owner[a] != owner[b]:
                    rows = np.column_stack([rows, (ray[a][k] * m).sum(1), -(ray[b][j[k]] * m).sum(1)])
                    at = np.r_[at, owner[a], owner[b]]
                elif cameras:
                    rows = np.column_stack([rows, ((ray[a][k] - ray[b][j[k]]) * m).sum(1)])
                    at = np.r_[at, owner[a]]
                big[np.ix_(at, at)] += rows.T @ (rows * w[:, None])
                right[at] -= rows.T @ (r * w)
                used += 1
        for i in range(n):
            at = np.arange(3 * i, 3 * i + 3)
            big[at, at] += prior[i]
            right[at] -= prior[i] * fix[i]
        for i, j in follows:
            # the relative place of two pieces that follow each other, seen from the middle between them
            for q in range(3):
                lever = (centre[j] - centre[i]) / 2
                row = {(i, q): -1.0, (j, q): 1.0}
                if q < 2:                                                                 # turning one of them moves the joint sideways
                    side = (-lever[1], lever[0])[q]
                    row[(i, 2)], row[(j, 2)] = -side, -side
                at, v = np.array([3 * a + b for a, b in row]), np.array(list(row.values()))
                off = float(v @ fix.reshape(-1)[at])
                big[np.ix_(at, at)] += chain[q] * np.outer(v, v)
                right[at] -= chain[q] * v * off
        for i in range(len(cameras)):
            big[3 * n + i, 3 * n + i] += 1 / s.camera_share ** 2
            right[3 * n + i] -= share[i] / s.camera_share ** 2
        # an error that all cameras share makes the hall larger or smaller; the pictures do not show it, so on average the cameras are right
        if cameras:
            big[3 * n:, 3 * n:] += SAME_FOR_ALL / s.camera_share ** 2
            right[3 * n:] -= SAME_FOR_ALL * share.sum() / s.camera_share ** 2
        step = spsolve(coo_matrix(big).tocsc(), right)
        share += step[3 * n:]
        step = step[:3 * n].reshape(-1, 3)
        fix += step
        if np.abs(step).max() < 1e-4 and turn > s.rounds // 2:
            break
    return fix, centre, used, np.array([1 + share[k - 3 * n] if cameras else 1.0 for k in owner])


def common(poses: Sequence, truth: Sequence):
    """The one movement (dx, dy, turn), around the point also returned, that brings the poses closest to the true ones. An error of the shape of a hall is
    what is left after it; where the hall lies in the world is another question."""
    a, b = (np.array([p[:2, 3] for p in q]) for q in (poses, truth))
    m, n = a.mean(0), b.mean(0)
    x, y = a - m, b - n
    return np.array([*(n - m), np.arctan2((x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]).sum(), (x * y).sum())]), m


def error(poses: Sequence, truth: Sequence) -> dict:
    """Mean distance [m] of the poses from the true ones, and their mean turn [deg]."""
    d = np.array([p[:2, 3] - t[:2, 3] for p, t in zip(poses, truth, strict=True)])
    turn = np.array([np.arctan2(p[1, 2], p[0, 2]) - np.arctan2(t[1, 2], t[0, 2]) for p, t in zip(poses, truth, strict=True)])
    turn = np.abs((turn + np.pi) % (2 * np.pi) - np.pi)
    return {'position_m': round(float(np.hypot(*d.T).mean()), 3), 'heading_deg': round(float(np.degrees(turn).mean()), 2)}
