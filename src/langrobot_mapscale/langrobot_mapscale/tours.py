"""Who goes where next, decided for the whole team at once: one tour per robot over everything that is still to be done. ROS-free (used by allocator.py).

Until 2026-12-25 a free robot got the place that was cheapest for itself at that moment. The teammate that would drive past the same place some seconds later
was not asked. Replay of four recorded missions: the same places, given out as joint tours over what was known in the same minute, need 80 to 129 m less way of
333 to 551 m, and the floor driven by two robots falls from 14 to 20 to 8 to 12 %.

A robot that is still driving takes part from the goal it is driving to, with the way it has left. Only free robots get a goal: the first place of their tour.
Everything is planned again every time a robot is free, so a tour is a forecast and never a promise.
Cost of a plan: the way of all robots together + LONGEST x the longest one, which decides when the mission ends."""
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

COARSE = 4               # cells of the map per cell of the way finder (0.2 m): 20 places in 20 ms instead of 1 s
STOP_M = 2.0             # [m] what a stop costs beside the way: 6 s at 0.33 m/s, median of the recorded runs
LONGEST = 1.0            # weight of the longest tour
S_PER_M = 3.0            # [s] per metre of a tour, stops included as STOP_M. 39 photo trips and looks of n7_ware_v3 and n7_fact_dc4: 8 s + 2.5 s per metre
FAR = 1e4                # [m] instead of infinite: a place that a robot cannot reach
ROUNDS = 60              # improvements at most


class Ways:
    """Shortest ways on the known free floor, on a coarser grid. A coarse cell is open when one of its cells is."""

    def __init__(self, open_floor, res, origin):
        h, w = (v // COARSE * COARSE for v in open_floor.shape)
        m = open_floor[:h, :w].reshape(h // COARSE, COARSE, w // COARSE, COARSE).any(axis=(1, 3))
        self.res, self.origin, self.shape = res * COARSE, origin, m.shape
        self.idx = np.full(m.shape, -1)
        self.idx[m] = np.arange(int(m.sum()))
        self.near = ndimage.distance_transform_edt(~m, return_distances=False, return_indices=True) if m.any() else None
        rows, cols, cost = [], [], []
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = self.idx[:m.shape[0] - dr, max(0, -dc):m.shape[1] - max(0, dc)]
            b = self.idx[dr:, max(0, dc):m.shape[1] + min(0, dc)]
            ok = (a >= 0) & (b >= 0)
            rows.append(a[ok])
            cols.append(b[ok])
            cost.append(np.full(int(ok.sum()), math.hypot(dr, dc) * self.res))
        n = int(m.sum())
        self.graph = csr_matrix((np.concatenate(cost), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)) if n else None

    def between(self, points):
        """[m] from every point (x, y) to every other one (n x n), FAR where there is no way."""
        n = len(points)
        if self.graph is None or n == 0:
            return np.full((n, n), FAR)
        p = np.asarray(points, float).reshape(-1, 2)
        c = np.clip(((p[:, 0] - self.origin[0]) / self.res).astype(int), 0, self.shape[1] - 1)
        r = np.clip(((p[:, 1] - self.origin[1]) / self.res).astype(int), 0, self.shape[0] - 1)
        r, c = self.near[0][r, c], self.near[1][r, c]
        node = self.idx[r, c]
        d = np.atleast_2d(dijkstra(self.graph, directed=False, indices=node))[:, node]
        air = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1])
        return np.minimum(np.maximum(np.where(np.isfinite(d), d, FAR), air), FAR)


def length(tour, start, between):
    """[m] of a tour (places in order), with its stops. start: [m] from where the robot begins to every place, with the way it has left before."""
    if not tour:
        return 0.0
    return float(start[tour[0]] + sum(between[a][b] for a, b in zip(tour, tour[1:], strict=False)) + STOP_M * len(tour))


def worth_going_on(plan, start, between, gain, rest_m, per_m):
    """The part of a plan that is worth the time of the whole team at the end of a mission: {robot: its first places}, robots without any left out.
    What is done before the last other job ends (rest_m, [m] like the tours) costs no time. After that the team stays only as long as it finishes per_m
    pieces for every metre that the mission becomes longer, all robots together. gain: pieces per place.
    n7_ware_v3 (Gazebo 2026-12-26): everything was over at 275 s, one robot drove another 19 s for 8 pieces of 1737."""
    ends = sorted((length(t[:i + 1], start[r], between), r, i, gain[k]) for r, t in plan.items() for i, k in enumerate(t))
    until, got = rest_m, 0.0
    for m, _, _, g in ends:
        got += g if m > rest_m else 0.0
        if m > rest_m and got >= per_m * (m - rest_m):
            until = m
    keep = {r: [k for i, k in enumerate(t) if length(t[:i + 1], start[r], between) <= until] for r, t in plan.items()}
    return {r: t for r, t in keep.items() if t}


def _changes(tours, best_place):
    """What can be changed in a plan, as {robot: its new tour}: one place or the whole rest of a tour goes to where it fits best, or a piece is turned round."""
    for a, tour in tours.items():
        for i in range(len(tour)):
            for end in {i + 1, len(tour)}:
                piece, rest = tour[i:end], tour[:i] + tour[end:]
                for b in tours:
                    if b != a:
                        yield {a: rest, b: best_place(b, tours[b], piece)}
                    elif len(piece) == 1:
                        yield {a: best_place(a, rest, piece)}
            for end in range(i + 2, len(tour) + 1):
                yield {a: tour[:i] + tour[i:end][::-1] + tour[end:]}


def share(start, between, longest=LONGEST, worth=None):
    """start: {robot: [m] to every place}, between: [m] place to place -> {robot: [place, ...]}. The cheapest insertion first, then places are moved while
    that helps. The same input gives the same answer. worth: [m] of additional way that each place is worth; one that costs more is left out, and so is
    one that nobody can reach."""
    robots, n = sorted(start), len(between)
    tours, cost = {r: [] for r in robots}, dict.fromkeys(robots, 0.0)
    if not robots:
        return tours
    most = [min(FAR / 2, w) for w in (worth if worth is not None else [FAR] * n)]

    def total(change):
        c = dict(cost, **change)
        return sum(c.values()) + longest * max(c.values())

    def best_place(r, tour, piece):
        return min((length(t := tour[:j] + piece + tour[j:], start[r], between), j, t) for j in range(len(tour) + 1))[2]
    left = set(range(n))
    while left:                                              # the place that costs least now
        ways = [(total({r: c}), k, r, t, c) for k in left for r in robots
                if (c := length(t := best_place(r, tours[r], [k]), start[r], between)) - cost[r] <= most[k]]
        if not ways:
            break
        _, k, r, tours[r], cost[r] = min(ways)
        left.discard(k)
    for _ in range(ROUNDS):
        done = [(total({r: length(t, start[r], between) for r, t in q.items()}), sorted(q), sorted(q.items())) for q in _changes(tours, best_place)]
        if not done or (best := min(done))[0] > total({}) - 1e-6:
            break
        for r, t in best[2]:
            tours[r], cost[r] = t, length(t, start[r], between)
    return tours
