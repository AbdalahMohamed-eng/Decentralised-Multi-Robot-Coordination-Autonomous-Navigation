#!/usr/bin/env python3
"""Generate warehouse.sdf, the one exploration world of the experiments, from factory_large.sdf.

    python3 make_worlds.py            # writes next to this file; refuses if the base world changed

Base: worlds/factory_large.sdf (40 x 30 m hall), copied unchanged from feature/factory-world 7f8df26. It already has
several connected areas, two partitioned rooms (north-west, south-east) and irregular geometry (rotated machines,
tanks and pillars). Added, with primitive boxes only so that langrobot_stage1/eval/worldmap.py reads it (no
<include>, no mesh):
  * storage racks: two rows (1.0 m deep) around a 2.6 m wide, 14 m long aisle (long corridor)
  * an intersection: a 2.6 m cross aisle through row B and a 1.4 m door through row A, both at x -3.85
  * a dead end: the aisle closed at the west end of rack_a1 (2.6 m wide, 3.85 m deep, wide enough to turn)
  * narrow passages, straight and pass-through: the 1.4 m door, and a 1.55 m x 4 m corridor between a new wall and
    north_bench
factory.sdf is not touched (the link to the 1/2/7 campaign).

Rule for every ADDED object (from make_factory_large.py on feature/factory-world): it touches another object or
leaves a gap of at least MIN_GAP = 3 x the 0.8 m minimum turning radius, except the pairs in NARROW: straight
pass-through passages, which must still leave a goal clearance of 0.6 m at their centre line (width >= 1.2 m) and
are driven through in Gazebo (eval/drive_through.py). main() refuses to write a world that breaks the rule.
"""
import hashlib
import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, '..', '..')
TURN_RADIUS = 0.8          # [m] leader_nav2_params.yaml: minimum_turning_radius (Smac Hybrid, DUBIN)
MIN_GAP = 3 * TURN_RADIUS  # [m] make_factory_large.py: no passage a robot can enter without being able to turn
COLOURS = {'wall': '0.7 0.7 0.72', 'rack': '0.2 0.35 0.7', 'crate': '0.6 0.45 0.25', 'partition': '0.7 0.72 0.75'}

BASES = {
    'warehouse': (os.path.join(HERE, 'factory_large.sdf'),
                  'e835a4f76a47f3c4376dbc782915c31ec29c86b7ca1dcf900b132691656d3a2d'),
}
GOAL_CLEARANCE = 0.6       # [m] allocator ExploreParams goal_clearance: a narrow passage is at least 2 x this wide

RACK_DEPTH, RACK_H = 1.0, 2.0       # [m] warehouse racks (as the factory_dense.sdf racks: 1.0 m deep, 2.0 m high)

# name, kind, x, y, yaw, size x, size y, height
ADD = {
    'warehouse': [
        ('rack_a1', 'rack', -5.775, -3.2, 0.0, 3.85, RACK_DEPTH, RACK_H),
        ('rack_a2', 'rack', 2.025, -3.2, 0.0, 8.95, RACK_DEPTH, RACK_H),
        ('rack_b1', 'rack', -6.925, 0.4, 0.0, 6.15, RACK_DEPTH, RACK_H),
        ('rack_b2', 'rack', 2.025, 0.4, 0.0, 6.55, RACK_DEPTH, RACK_H),
        ('aisle_cap', 'wall', -7.75, -1.4, 0.0, 0.1, 2.6, 1.0),
        ('corridor_wall', 'wall', 5.5, 13.0, 0.0, 4.0, 0.1, 1.0),
    ],
}
REMOVE = {'warehouse': []}
# pairs of objects allowed closer than MIN_GAP: straight pass-through passages [m, lower bound of the gap]
NARROW = {'warehouse': {frozenset(('rack_a1', 'rack_a2')): 1.4, frozenset(('corridor_wall', 'north_bench')): 1.5}}
for _pairs in NARROW.values():
    assert all(v >= 2 * GOAL_CLEARANCE for v in _pairs.values())


def sha(path):
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


# ------------------------------------------------------------ geometry (from make_factory_large.py, 7f8df26)
def corners(x, y, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v)
            for u, v in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]


def point_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def overlap(p, q):
    """Separating-axis test of two convex polygons (touching counts as overlap)."""
    for poly in (p, q):
        for k, a in enumerate(poly):
            b = poly[(k + 1) % len(poly)]
            n = (a[1] - b[1], b[0] - a[0])
            if n == (0.0, 0.0):
                continue
            pp, qq = ([n[0] * v[0] + n[1] * v[1] for v in r] for r in (p, q))
            if max(pp) < min(qq) - 1e-9 or max(qq) < min(pp) - 1e-9:
                return False
    return True


def polygon_gap(p, q):
    if len(p) > 2 and len(q) > 2 and overlap(p, q):
        return 0.0
    return min(point_segment(v, r[k], r[(k + 1) % len(r)])
               for s, r in ((p, q), (q, p)) for v in s for k in range(len(r)))


def gap(a, b):
    (_, p, ra), (_, q, rb) = a, b
    if len(p) == 1 and len(q) == 1:
        return max(0.0, math.dist(p[0], q[0]) - ra - rb)
    if len(p) < len(q):
        p, q, ra, rb = q, p, rb, ra
    if len(q) == 1:
        inside = overlap(p, [(q[0][0] + dx, q[0][1] + dy) for dx, dy in ((-1e-6, -1e-6), (1e-6, -1e-6), (0, 1e-6))])
        return 0.0 if inside else max(0.0, min(point_segment(q[0], p[k], p[(k + 1) % 4]) for k in range(4)) - rb)
    return polygon_gap(p, q)


# ------------------------------------------------------------ SDF
def base_solids(text):
    """(name, polygon, radius) of every box / cylinder collision of the base world (static, untilted)."""
    out = []
    for m in re.finditer(r"<model name=['\"]([^'\"]+)['\"]>(.*?)</model>", text, re.S):
        name, body = m.group(1), m.group(2)
        pose = re.search(r'<pose>([^<]+)</pose>', body)
        v = [float(t) for t in pose.group(1).split()] if pose else [0.0] * 6
        size = re.search(r'<box><size>([^<]+)</size>', body)
        rad = re.search(r'<cylinder><radius>([^<]+)</radius>', body)
        if size:
            sx, sy, _ = (float(t) for t in size.group(1).split())
            out.append((name, corners(v[0], v[1], v[5], sx, sy), 0.0))
        elif rad:
            out.append((name, [(v[0], v[1])], float(rad.group(1))))
    return out


def box_sdf(name, kind, x, y, yaw, sx, sy, h):
    col = COLOURS[kind]
    geo = f'<geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>'
    return (f"    <model name='{name}'><static>1</static><pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 {yaw:.4f}</pose>"
            f"<link name='l'><collision name='c'>{geo}</collision><visual name='v'>{geo}<material>"
            f"<ambient>{col} 1</ambient><diffuse>{col} 1</diffuse></material></visual></link></model>\n")


def build(world):
    path, expected = BASES[world]
    text = open(path).read()
    got = sha(path)
    if expected is not None and got != expected:
        raise SystemExit(f'{path} changed (sha256 {got}); check the added objects again, then update BASES')
    for name in REMOVE[world]:
        text, k = re.subn(rf"\s*<model name=['\"]{re.escape(name)}['\"]>.*?</model>", '', text, flags=re.S)
        if k != 1:
            raise SystemExit(f'{world}: model {name} not found exactly once in {path}')
    solids = base_solids(text)
    added = [(n, corners(x, y, yaw, sx, sy), 0.0) for n, _, x, y, yaw, sx, sy, _ in ADD[world]]
    narrowest = math.inf
    for a in added:
        for b in solids + [s for s in added if s[0] != a[0]]:
            g = gap(a, b)
            if g <= 1e-6:
                continue
            allowed = NARROW[world].get(frozenset((a[0], b[0])))
            if g < MIN_GAP - 1e-6 and (allowed is None or g < allowed - 1e-6):
                raise SystemExit(f'{world}: {g:.2f} m between {a[0]} and {b[0]}, minimum is {MIN_GAP:.2f} m')
            narrowest = min(narrowest, g)
    header = (f'<!-- GENERATED by langrobot_mapscale/worlds/make_worlds.py ({world}) from '
              f'{os.path.relpath(path, REPO)} (sha256 {got}). Do not edit by hand. -->\n')
    text = re.sub(r'(<\?xml[^>]*\?>\s*)(<!--.*?-->\s*)?', lambda m: m.group(1) + header, text, count=1, flags=re.S)
    text = text.replace('</world>', ''.join(box_sdf(*b) for b in ADD[world]) + '  </world>', 1)
    with open(os.path.join(HERE, f'{world}.sdf'), 'w') as fh:
        fh.write(text)
    return len(added), narrowest


def main():
    for world in BASES:
        n, narrowest = build(world)
        print(f'{world}.sdf: {n} objects added, narrowest new passage {narrowest:.2f} m')


if __name__ == '__main__':
    main()
