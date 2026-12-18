"""One-off illustration: routes on rack_main when the map is already known. Not the benchmark solver."""
import math
import os
import sys

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

sys.path.insert(0, os.path.expanduser('~/ackermann_ws/mapping_dev/measure'))
import worldmap as w  # noqa: E402

RES, SPEED, START, RANGE = 0.2, 0.18, (8.0, 3.0), 12.0
NX, NY = int(40 / RES), int(28 / RES)

truth = w.true_map(os.path.expanduser('~/ackermann_ws/mapping_dev/worlds/rack_main.sdf'))
xs, ys = truth.centres()
hall = (truth.data == w.OCC) & (xs > 0) & (xs < 40) & (ys > 0) & (ys < 28)
occ = np.zeros((NY, NX), bool)
occ[(ys[hall] / RES).astype(int), (xs[hall] / RES).astype(int)] = True
drive = ~(cv2.dilate(occ.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
drive[[0, -1], :] = drive[:, [0, -1]] = False
free = ~occ

idx = np.arange(NX * NY).reshape(NY, NX)
rows, cols, vals = [], [], []
for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
    a = (slice(0, NY - dy), slice(max(-dx, 0), NX - max(dx, 0)))
    b = (slice(dy, NY), slice(max(dx, 0), NX - max(-dx, 0)))
    ok = drive[a] & drive[b]
    rows += list(idx[a][ok]); cols += list(idx[b][ok]); vals += [math.hypot(dx, dy) * RES] * int(ok.sum())
graph = csr_matrix((vals, (rows, cols)), shape=(NX * NY, NX * NY))

ang = np.linspace(0, 2 * math.pi, 720, endpoint=False)
steps = np.arange(int(RANGE / RES))
dr, dc = np.outer(np.sin(ang), steps), np.outer(np.cos(ang), steps)


def visible(r, c):
    rr = np.clip(np.rint(r + dr).astype(int), 0, NY - 1)
    cc = np.clip(np.rint(c + dc).astype(int), 0, NX - 1)
    clear = np.cumsum(occ[rr, cc], axis=1) == 0
    seen = np.zeros((NY, NX), bool)
    seen[rr[clear], cc[clear]] = True
    return seen


spots = [(r, c) for r in range(3, NY, 5) for c in range(3, NX, 5) if drive[r, c]]
views = [visible(r, c) for r, c in spots]
start = (int(START[1] / RES), int(START[0] / RES))
seen = visible(*start)
chosen = [start]
while (seen & free).sum() < 0.98 * free.sum():
    gain = [(v & free & ~seen).sum() for v in views]
    best = int(np.argmax(gain))
    chosen.append(spots[best])
    seen |= views[best]

nodes = [r * NX + c for r, c in chosen]
dist, pred = dijkstra(graph, directed=False, indices=nodes, return_predecessors=True)
D = dist[:, nodes]
assert np.isfinite(D).all()


def length(route):
    return sum(D[a, b] for a, b in zip(route, route[1:]))


def two_opt(route):
    again = True
    while again:
        again = False
        for i in range(1, len(route) - 1):
            for j in range(i + 1, len(route)):
                new = route[:i] + route[i:j + 1][::-1] + route[j + 1:]
                if length(new) < length(route) - 1e-6:
                    route, again = new, True
    return route


def plan(k):
    """Cheapest insertion that keeps the longest route short, then 2-opt. Heuristic, not optimal."""
    best = None
    for seed in range(30):
        rng = np.random.default_rng(seed)
        routes = [[0] for _ in range(k)]
        for p in rng.permutation(range(1, len(chosen))):
            options = [(length(rt[:i] + [p] + rt[i:]), n, i) for n, rt in enumerate(routes)
                       for i in range(1, len(rt) + 1)]
            _, n, i = min(options)
            routes[n].insert(i, int(p))
        routes = [two_opt(rt) for rt in routes]
        worst = max(length(rt) for rt in routes)
        if best is None or worst < best[0]:
            best = (worst, routes)
    return best


def cells(a, b):
    path, node = [], nodes[b]
    while node != nodes[a]:
        path.append(node)
        node = pred[a][node]
    return [(n % NX, n // NX) for n in [nodes[a]] + path[::-1]]


S = 4
COLORS = [(40, 40, 220), (200, 110, 20), (40, 150, 40), (170, 50, 170)]
tiles = []
for k in (1, 2, 4):
    worst, routes = plan(k)
    img = np.full((NY, NX, 3), 255, np.uint8)
    img[occ] = (60, 60, 60)
    img = cv2.resize(img, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST)
    for n, rt in enumerate(routes):
        for a, b in zip(rt, rt[1:]):
            pts = np.array([(x * S + S // 2, y * S + S // 2) for x, y in cells(a, b)])
            cv2.polylines(img, [pts], False, COLORS[n], 2, cv2.LINE_AA)
        r, c = chosen[rt[-1]]
        cv2.circle(img, (c * S, r * S), 9, COLORS[n], -1)
    cv2.circle(img, (start[1] * S, start[0] * S), 10, (0, 0, 0), 2)
    img = img[::-1].copy()
    head = np.full((46, img.shape[1], 3), 235, np.uint8)
    name = f'{k} robot' if k == 1 else f'{k} robots (or teams)'
    text = f'{name}: longest route {worst:.0f} m, about {worst / SPEED / 60:.0f} min at {SPEED} m/s'
    cv2.putText(head, text, (8, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (0, 0, 0), 2, cv2.LINE_AA)
    tiles.append(np.vstack([head, img, np.full((8, img.shape[1], 3), 120, np.uint8)]))
    print(k, round(worst, 1), round(worst / SPEED / 60, 1), [round(float(length(r)), 1) for r in routes])

cv2.imwrite(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'known_map_example.png'), np.vstack(tiles))
print('viewpoints', len(chosen) - 1)
