"""Illustration: robots explore rack_main starting with an EMPTY map. Not the real system.

The robots and the coordinator see only `known`, built from simulated LiDAR rays. The true map is used
for two things only: to produce those rays, and to report coverage afterwards. It never chooses a
target and never decides when to stop. Ignores turning radius, robot-to-robot conflicts and SLAM error.
"""
import math
import os
import sys

import cv2
import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

sys.path.insert(0, os.path.expanduser('~/ackermann_ws/mapping_dev/measure'))
import worldmap as w  # noqa: E402

RES, SPEED, RANGE, STEP = 0.2, 0.18, 12.0, 0.4
NX, NY = int(40 / RES), int(28 / RES)
STARTS = [(8.0 - 0.8 * i, 3.0) for i in range(7)]          # column in the depot, leader first
UNKNOWN, FREE, OCC = 0, 1, 2

truth = w.true_map(os.path.expanduser('~/ackermann_ws/mapping_dev/worlds/rack_main.sdf'))
xs, ys = truth.centres()
hall = (truth.data == w.OCC) & (xs > 0) & (xs < 40) & (ys > 0) & (ys < 28)
world = np.zeros((NY, NX), bool)
world[(ys[hall] / RES).astype(int), (xs[hall] / RES).astype(int)] = True
world[[0, -1], :] = world[:, [0, -1]] = True

ang = np.linspace(0, 2 * math.pi, 720, endpoint=False)
steps = np.arange(int(RANGE / RES))
DR, DC = np.outer(np.sin(ang), steps), np.outer(np.cos(ang), steps)
IDX = np.arange(NX * NY).reshape(NY, NX)
EIGHT = np.ones((3, 3), np.uint8)


def lidar(known, r, c):
    rr = np.clip(np.rint(r + DR).astype(int), 0, NY - 1)
    cc = np.clip(np.rint(c + DC).astype(int), 0, NX - 1)
    hit = world[rr, cc]
    before = np.cumsum(hit, axis=1) == 0
    known[rr[before], cc[before]] = FREE
    first = hit & (np.cumsum(hit, axis=1) == 1)
    known[rr[first], cc[first]] = OCC


def graph_of(drive):
    rows, cols, vals = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, NY - dy), slice(max(-dx, 0), NX - max(dx, 0)))
        b = (slice(dy, NY), slice(max(dx, 0), NX - max(-dx, 0)))
        ok = drive[a] & drive[b]
        rows.append(IDX[a][ok]); cols.append(IDX[b][ok])
        vals.append(np.full(int(ok.sum()), math.hypot(dx, dy) * RES))
    return csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(NX * NY,) * 2)


def explore(k):
    known = np.zeros((NY, NX), np.uint8)
    pos = [(int(y / RES), int(x / RES)) for x, y in STARTS[:k]]
    target, path = [None] * k, [[] for _ in range(k)]
    trail = [[p] for p in pos]
    travelled, t, snaps = [0.0] * k, 0.0, []
    seen_free = ~world
    while t < 7200:
        for p in pos:
            lidar(known, *p)
        drive = (known == FREE) & ~(cv2.dilate((known == OCC).astype(np.uint8), EIGHT) > 0)
        for p in pos:
            drive[p] = True
        near_unknown = cv2.dilate((known == UNKNOWN).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        frontier = drive & near_unknown
        labels, n = ndimage.label(frontier, structure=EIGHT)
        sizes = np.bincount(labels.ravel(), minlength=n + 1)
        frontier &= sizes[labels] >= 3
        graph = graph_of(drive)
        dist, pred = dijkstra(graph, directed=False, indices=[IDX[p] for p in pos], return_predecessors=True)
        cand = np.flatnonzero(frontier.ravel())
        if not np.isfinite(dist[:, cand]).any():
            break                                       # nothing left that the robots know how to reach
        gain = sizes[labels.ravel()[cand]]
        cr, cc = cand // NX, cand % NX
        taken = []
        for i in range(k):                              # coordinator: one target after another
            keep = target[i] is not None and frontier[target[i]] and np.isfinite(dist[i, IDX[target[i]]])
            if keep and all(math.dist(target[i], o) * RES > 4 for o in taken):
                goal = IDX[target[i]]
            else:
                cost = dist[i, cand] - 0.1 * np.minimum(gain, 40)
                for o in taken:                          # spread out: avoid another robot's area
                    cost = cost + 2.0 * np.maximum(0, 10 - np.hypot(cr - o[0], cc - o[1]) * RES)
                cost[~np.isfinite(dist[i, cand])] = np.inf
                goal = cand[int(np.argmin(cost))]
                if not np.isfinite(dist[i, goal]):
                    target[i] = None
                    continue
            target[i] = (goal // NX, goal % NX)
            taken.append(target[i])
            node, route = goal, []
            while node != IDX[pos[i]]:
                route.append(node)
                node = pred[i][node]
            path[i] = route[::-1]
        for i in range(k):
            budget = STEP
            for node in path[i] if target[i] is not None else []:
                cell = (node // NX, node % NX)
                d = math.dist(cell, pos[i]) * RES
                if d > budget + 1e-9:
                    break
                budget -= d
                travelled[i] += d
                pos[i] = cell
                trail[i].append(cell)
        t += STEP / SPEED
        cover = float(((known != UNKNOWN) & seen_free).sum() / seen_free.sum())
        snaps.append((t, cover, known.copy(), [len(tr) for tr in trail]))
    return snaps, trail, travelled


COLORS = [(40, 40, 220), (200, 110, 20), (40, 150, 40), (170, 50, 170)]
S = 3


def draw(known, trail, upto, caption):
    img = np.full((NY, NX, 3), 150, np.uint8)
    img[known == FREE] = 255
    img[known == OCC] = 0
    img = cv2.resize(img, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST)
    for i, tr in enumerate(trail):
        pts = np.array([(c * S + 1, r * S + 1) for r, c in tr[:upto[i]]])
        cv2.polylines(img, [pts], False, COLORS[i], 2, cv2.LINE_AA)
        cv2.circle(img, tuple(int(v) for v in pts[-1]), 7, COLORS[i], -1)
    img = img[::-1].copy()
    head = np.full((34, img.shape[1], 3), 235, np.uint8)
    cv2.putText(head, caption, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
    return cv2.copyMakeBorder(np.vstack([head, img]), 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=(80, 80, 80))


rows = []
for k in (1, 2, 4):
    snaps, trail, travelled = explore(k)
    end = snaps[-1]
    t90 = next((s[0] for s in snaps if s[1] >= 0.90), None)
    name = f"{k} robot{'s' if k > 1 else ''}"
    tiles = [draw(s[2], trail, s[3], f'{name}: after {s[0] / 60:.0f} min, {s[1]:.0%} seen')
             for s in (snaps[min(int(60 * SPEED / STEP), len(snaps) - 1)], snaps[len(snaps) // 2], end)]
    rows.append(np.hstack(tiles))
    print(f'k={k} t90_min={t90 / 60 if t90 else None} end_min={end[0] / 60:.1f} coverage={end[1]:.3f} '
          f'distance_m={[round(d) for d in travelled]}')
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'unknown_map_example.png')
cv2.imwrite(out, np.vstack(rows))
