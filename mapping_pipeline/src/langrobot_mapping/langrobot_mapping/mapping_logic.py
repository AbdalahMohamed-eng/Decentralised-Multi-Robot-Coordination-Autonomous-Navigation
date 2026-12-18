"""Pure mapping-mode functions (no ROS): team split, poses, map merge, localisation checks.

Nothing here reads a world file or a prior map (owner's rule: the map is unknown).
Poses are (x, y, yaw). Occupancy follows nav_msgs: -1 unknown, 0..100.
"""
import math

import numpy as np
from scipy.optimize import linear_sum_assignment

OCCUPIED = 65


def team_split(namespaces, n, k):
    """First n robots cut into k consecutive teams of near-equal size; [0] of each team leads."""
    if not 1 <= k <= n <= len(namespaces):
        raise ValueError(f'need 1 <= k <= n <= {len(namespaces)}, got n={n}, k={k}')
    base, extra = divmod(n, k)
    teams, i = [], 0
    for t in range(k):
        size = base + (1 if t < extra else 0)
        teams.append(list(namespaces[i:i + size]))
        i += size
    return teams


def team_registry(robots, team):
    """Registry entries of one team (robots.yaml format); IDs and namespaces are unchanged."""
    by_ns = {r['namespace']: r for r in robots}
    return [dict(by_ns[ns], role='leader' if i == 0 else 'follower') for i, ns in enumerate(team)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def relative(origin, pose):
    """pose expressed in the frame at origin (both in the same parent frame)."""
    return compose(inverse(origin), pose)


def merge(maps, res):
    """Merge team maps into one grid in the common frame.

    maps = [(data[rows, cols], res, (ox, oy) in the team frame, team frame pose in the common frame)].
    A cell is occupied if any team map says so, else free if any says so, else unknown.
    Returns (data, (ox, oy)). The grid covers all team maps and no more.
    """
    if not maps:
        raise ValueError('no maps to merge')
    pts = []
    for data, r, (ox, oy), frame in maps:
        h, w = data.shape
        for x, y in ((0, 0), (w, 0), (0, h), (w, h)):
            pts.append(compose(frame, (ox + x * r, oy + y * r, 0.0))[:2])
    lo = np.floor(np.min(pts, axis=0) / res + 1e-6) * res
    hi = np.ceil(np.max(pts, axis=0) / res - 1e-6) * res
    cols, rows = (int(round((hi[i] - lo[i]) / res)) for i in (0, 1))
    xs, ys = np.meshgrid(lo[0] + (np.arange(cols) + 0.5) * res, lo[1] + (np.arange(rows) + 0.5) * res)
    free, occ = np.zeros((rows, cols), bool), np.zeros((rows, cols), bool)
    for data, r, (ox, oy), frame in maps:
        c, s = math.cos(frame[2]), math.sin(frame[2])
        dx, dy = xs - frame[0], ys - frame[1]
        col = np.floor((c * dx + s * dy - ox) / r).astype(int)
        row = np.floor((-s * dx + c * dy - oy) / r).astype(int)
        inside = (row >= 0) & (col >= 0) & (row < data.shape[0]) & (col < data.shape[1])
        value = np.full((rows, cols), -1, np.int16)
        value[inside] = data[row[inside], col[inside]]
        occ |= value >= OCCUPIED
        free |= (value >= 0) & (value < OCCUPIED)
    out = np.full((rows, cols), -1, np.int8)
    out[free] = 0
    out[occ] = 100
    return out, (float(lo[0]), float(lo[1]))


def localisation_ok(scan_age, cov_x, cov_y, cov_yaw, max_scan_age=0.5, max_xy_std=0.25, max_yaw_std=0.2):
    """False -> stop publishing the correction, so the follower controller stops the robot.
    The limits are proposed values, not yet tuned in simulation."""
    # AMCL with identical particles reports variances like -4e-14: rounding noise, not an error.
    # (A NaN or a clearly negative value still fails.)
    if not (scan_age is not None and scan_age <= max_scan_age and min(cov_x, cov_y, cov_yaw) > -1e-6
            and all(math.isfinite(c) for c in (cov_x, cov_y, cov_yaw))):
        return False
    return (math.sqrt(max(cov_x, 0.0) + max(cov_y, 0.0)) <= max_xy_std
            and math.sqrt(max(cov_yaw, 0.0)) <= max_yaw_std)


def assign(costs, goals, busy_goals=(), min_separation=4.0):
    """Divide frontiers between free teams: minimum total cost, goals kept apart.

    costs[t][i]: team t's cost for frontier i (inf = no goal); goals[t][i]: its goal (x, y, ...) or None.
    busy_goals: goals other teams are already driving to. Returns {team: frontier index}.
    A team left without a frontier stays where it is until the next cycle.
    """
    c = np.array(costs, float)
    if c.size == 0:
        return {}
    for t in range(c.shape[0]):
        for i in range(c.shape[1]):
            g = goals[t][i]
            if g is None or any(math.hypot(g[0] - b[0], g[1] - b[1]) < min_separation for b in busy_goals):
                c[t, i] = np.inf
    big = 1e9
    while True:
        rows, cols = linear_sum_assignment(np.where(np.isfinite(c), c, big))
        pairs = sorted(((c[t, i], int(t), int(i)) for t, i in zip(rows, cols) if np.isfinite(c[t, i])))
        kept, clash = {}, None
        for _, t, i in pairs:            # cheapest first: of two close goals the dearer one is dropped
            g = goals[t][i]
            if any(math.hypot(g[0] - goals[u][j][0], g[1] - goals[u][j][1]) < min_separation
                   for u, j in kept.items()):
                clash = (t, i)
                break
            kept[t] = i
        if clash is None:
            return kept
        c[clash] = np.inf


def nav2_params(base, leader, map_topic='/langrobot/merged_map'):
    """One leader's Nav2 parameters, derived from leader_nav2_params.yaml (the file itself is unchanged):
    frames and topics renamed, global static layer on the merged map, no planning through unknown
    space and the wider inflation that swarm exploration uses today."""
    def rename(v):
        if isinstance(v, dict):
            return {k: rename(x) for k, x in v.items()}
        if isinstance(v, list):
            return [rename(x) for x in v]
        return v.replace('leader/', f'{leader}/') if isinstance(v, str) else v
    cfg = rename(base)
    cfg['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    glob = cfg['global_costmap']['global_costmap']['ros__parameters']
    glob['static_layer']['map_topic'] = map_topic
    glob['inflation_layer'].update({'inflation_radius': 0.8, 'cost_scaling_factor': 2.5})
    return cfg
