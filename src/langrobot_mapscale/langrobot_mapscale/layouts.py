"""Robot names, start layouts and per-world settings (pure, no ROS). Nothing here reads ground truth.

config/start_layouts.yaml: world -> layout -> [[x, y, yaw], ...]; a team of n uses the first n poses.
config/worlds.yaml:        world -> canvas, score_box, overhead_camera, file.
The launch file resolves the poses once (layout + optional seeded jitter) and passes the SAME list to the
spawner, the spawn TF, the merger and team_awareness; eval/manifest.py records it and eval/score.py reads it
back from the manifest.
"""
import hashlib
import json
import math
import os
import re

import numpy as np
import yaml

DEFAULT_LAYOUT = 'row_default'
HASH_OF = 'json.dumps(start_poses_world, sort_keys=True, separators=(",", ":")), poses rounded to 6 decimals'


def sensor_profile(path: str, name: str) -> dict:
    """The exploration sensor profile `name` of config/sensors.yaml, checked."""
    table = load(path)
    if name not in table:
        raise KeyError(f'no sensor profile {name!r} in {path} (known: {sorted(table)})')
    p = table[name]
    lo, hi = p['range']
    if p['kind'] not in ('lidar', 'depth') or not 0 <= lo < hi or not 0.1 < p['fov'] <= 2 * math.pi + 1e-6 \
            or len(p['pose_in_base']) != 3 or hi <= 2.0:
        raise ValueError(f'sensor profile {name!r}: kind, range (max > 2 m), fov or pose_in_base out of range')
    return p


def names(n: int) -> list:
    """Robot namespaces of an n-robot team: robot1 .. robotn."""
    if n < 1:
        raise ValueError(f'team size must be >= 1, got {n}')
    return [f'robot{i}' for i in range(1, n + 1)]


def robot_index(name: str) -> int:
    """0-based index of robotK (robot1 -> 0)."""
    if not name.startswith('robot') or not name[5:].isdigit() or int(name[5:]) < 1:
        raise ValueError(f'not a robot name: {name!r}')
    return int(name[5:]) - 1


def load(path: str) -> dict:
    with open(path) as fh:
        return yaml.safe_load(fh)


def world_name(world: str) -> str:
    """'.../warehouse.sdf' -> 'warehouse'; a bare name is returned unchanged."""
    return os.path.splitext(os.path.basename(world))[0]


def poses(layouts: dict, world: str, layout: str, n: int) -> list:
    """The first n poses [(x, y, yaw)] of a layout. Raises if the world, the layout or enough poses are missing.
    A layout 'formation:<name>[:<spacing m>]@<x>,<y>,<yaw deg>' needs no table entry: see formation_poses."""
    if layout.startswith('formation:'):
        return formation_poses(layout, n)
    if world not in layouts:
        raise KeyError(f'no start layouts for world {world!r} (known: {sorted(layouts)})')
    if layout not in layouts[world]:
        raise KeyError(f'world {world!r} has no layout {layout!r} (known: {sorted(layouts[world])})')
    table = layouts[world][layout]
    if n > len(table):
        raise ValueError(f'layout {world}/{layout} has {len(table)} poses, {n} robots asked for')
    return [tuple(float(v) for v in p) for p in table[:n]]


def formation_poses(text: str, n: int) -> list:
    """Start poses of any formation of the langrobot_formation catalogue, in any world: text
    'formation:<name>[:<spacing>]@<x>,<y>,<yaw deg>' puts the leader slot (robot1) at (x, y, yaw), the others in their
    slots; for circle and semicircle <spacing> is the radius. <name> 'scatter': random places behind the leader, at least <spacing>
    apart, drawn from a fixed seed."""
    m = re.fullmatch(r'formation:([a-z_]+)(?::([\d.]+))?@(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)', text)
    if not m:
        raise ValueError(f"layout {text!r}: expected formation:<name>[:<spacing>]@<x>,<y>,<yaw deg>")
    name, spacing = m.group(1), None if m.group(2) is None else float(m.group(2))
    x, y, yaw = float(m.group(3)), float(m.group(4)), math.radians(float(m.group(5)))
    if n == 1:
        return [(x, y, yaw)]                    # one robot has no shape
    if name == 'scatter':
        gap = 1.0 if spacing is None else spacing
        rng, slots = np.random.default_rng(n), [(0.0, 0.0, 0.0)]
        side = 1.2 * gap * math.sqrt(2 * n)
        for _ in range(10000):
            if len(slots) == n:
                break
            p = (-float(rng.uniform(0.0, side)), float(rng.uniform(-side / 2, side / 2)))
            if all(math.dist(p, q[:2]) >= gap for q in slots):
                slots.append((*p, float(rng.uniform(-math.pi, math.pi))))
        if len(slots) < n:
            raise ValueError(f'layout {text!r}: no room for {n} robots {gap} m apart')
    else:
        from langrobot_formation import formation_catalog
        size = 'radius' if name in ('circle', 'semicircle') else 'spacing'      # the round ones have no spacing
        params = {} if spacing is None else {size: spacing}
        if name == 'cross' and 5 <= n < 7:
            params['arm_rear'] = n - 4                       # centre, front, left and right arm of one robot each, the rest behind
        shape = formation_catalog.build(name, params or None, n)
        lead = shape.slots[0]
        c, s = math.cos(-lead.yaw), math.sin(-lead.yaw)
        slots = [(c * (q.x - lead.x) - s * (q.y - lead.y), s * (q.x - lead.x) + c * (q.y - lead.y), q.yaw - lead.yaw)
                 for q in shape.slots]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v, math.remainder(yaw + w, 2 * math.pi)) for u, v, w in slots]


def jitter(start: list, seed: int, xy: float = 0.0, yaw: float = 0.0) -> list:
    """Uniform jitter in [-xy, xy] m and [-yaw, yaw] rad, drawn from numpy's PCG64 seeded with `seed`.
    With xy == yaw == 0 the poses are returned unchanged and no random number is drawn."""
    if xy < 0 or yaw < 0:
        raise ValueError('jitter must be >= 0')
    if xy == 0.0 and yaw == 0.0:
        return [tuple(p) for p in start]
    rng = np.random.default_rng(seed)
    d = rng.uniform(-1.0, 1.0, size=(len(start), 3)) * np.array([xy, xy, yaw])
    return [(p[0] + float(e[0]), p[1] + float(e[1]), p[2] + float(e[2])) for p, e in zip(start, d, strict=False)]


def layout_record(start: list) -> dict:
    """Manifest entry: name -> pose and the sha256 of its canonical JSON (same hash as eval/manifest.py used before)."""
    table = {name: [round(v, 6) for v in pose] for name, pose in zip(names(len(start)), start, strict=False)}
    text = json.dumps(table, sort_keys=True, separators=(',', ':'))
    return {'start_poses_world': table, 'sha256': hashlib.sha256(text.encode()).hexdigest(), 'hash_of': HASH_OF}


def flat(start: list) -> list:
    """[(x, y, yaw), ...] -> [x1, y1, yaw1, x2, ...] (a ROS double-array parameter)."""
    return [float(v) for p in start for v in p]


def unflat(values: list) -> list:
    if len(values) % 3:
        raise ValueError(f'start_poses has {len(values)} values, not a multiple of 3')
    return [tuple(float(v) for v in values[i:i + 3]) for i in range(0, len(values), 3)]


def colours(n: int) -> list:
    """RGB in [0, 1] for robots 1..n: the 7 colours used so far, then evenly spaced hues."""
    base = [(0.9, 0.12, 0.12), (0.12, 0.35, 1.0), (0.12, 0.8, 0.2), (1.0, 0.82, 0.0), (0.0, 0.84, 0.84),
            (0.84, 0.2, 0.84), (1.0, 0.5, 0.0)]
    out = base[:n]
    for k in range(len(out), n):
        h = (k * 0.618034) % 1.0                          # golden-ratio hue steps
        i, f = int(h * 6), h * 6 - int(h * 6)
        out.append([(1, f, 0), (1 - f, 1, 0), (0, 1, f), (0, 1 - f, 1), (f, 0, 1), (1, 0, 1 - f)][i % 6])
    return [tuple(float(c) for c in col) for col in out]


def colours_bgr(n: int) -> list:
    """The same colours as OpenCV BGR 0..255."""
    return [(int(b * 255), int(g * 255), int(r * 255)) for r, g, b in colours(n)]


def merge_ros_params(node_cfg: dict, overrides: dict) -> dict:
    """A node's parameter-file section ({'ros__parameters': {...}}) with `overrides` applied INSIDE ros__parameters
    (launch slam_profile). Unknown keys are refused, so a misspelt override cannot be silently ignored."""
    params = dict(node_cfg['ros__parameters'])
    unknown = sorted(set(overrides) - set(params))
    if unknown:
        raise ValueError(f'overrides of parameters the base file does not set: {unknown}')
    params.update(overrides)
    return dict(node_cfg, ros__parameters=params)
