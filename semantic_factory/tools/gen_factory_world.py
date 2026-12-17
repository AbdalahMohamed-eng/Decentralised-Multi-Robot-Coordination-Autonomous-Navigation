#!/usr/bin/env python3
"""Authoring tool for worlds/factory.sdf.

Deterministic (fixed seed). The SDF it writes is the single source of truth: the
ground-truth inventory is derived by parsing the SDF (tools/derive_inventory.py),
never from this script's internal lists.

Frame: world origin at the SW interior corner of the floor, x east, y north, z up.
Metres, radians. Every object is one axis-aligned-in-its-own-frame box (one collision,
one visual) standing on the floor; yaw is rotation about +z.

Nothing here has been loaded in Gazebo. See ../REPORT.md.
"""
import math
import os
import random
import sys

SEED = 20261217
W, H = 48.0, 30.0            # interior floor, x by y
WALL_T, WALL_H = 0.3, 6.0
ROBOT_RADIUS_REF = 0.45      # ASSUMED conservative clearance radius, see INTERFACE.md (footprint unknown)

# --- zones: a partition of the floor, x0,y0,x1,y1 --------------------------------
ZONES = {
    "loading_bay":   (0.0, 0.0, 6.0, 30.0),
    "staging":       (6.0, 0.0, 11.0, 30.0),
    "south_walkway": (11.0, 0.0, 37.5, 3.5),
    "racking":       (11.0, 3.5, 37.5, 17.0),
    "main_walkway":  (11.0, 17.0, 37.5, 22.5),
    "machine_cells": (11.0, 22.5, 48.0, 30.0),
    "assembly":      (37.5, 0.0, 48.0, 22.5),
}
ZONE_RGBA = {
    "loading_bay": (0.62, 0.62, 0.55), "staging": (0.58, 0.60, 0.62),
    "south_walkway": (0.50, 0.62, 0.52), "racking": (0.60, 0.60, 0.60),
    "main_walkway": (0.50, 0.62, 0.52), "machine_cells": (0.60, 0.58, 0.55),
    "assembly": (0.58, 0.60, 0.64),
}
CLASS_RGB = {
    "machine": (0.50, 0.62, 0.58), "rack": (0.18, 0.28, 0.55), "pallet": (0.72, 0.55, 0.32),
    "door": (0.55, 0.56, 0.62), "forklift": (0.95, 0.80, 0.10), "workbench": (0.55, 0.42, 0.28),
    "barrier": (0.80, 0.15, 0.10), "obstacle": (0.25, 0.25, 0.28),
}

objs = []   # dicts: cls, tag, cx, cy, yaw, sx, sy, sz


def zone_of(x, y):
    x = min(max(x, 0.0), W - 1e-6)
    y = min(max(y, 0.0), H - 1e-6)
    for n, (x0, y0, x1, y1) in ZONES.items():
        if x0 <= x < x1 and y0 <= y < y1:
            return n
    raise ValueError((x, y))


def add(cls, tag, cx, cy, sx, sy, sz, yaw=0.0):
    objs.append(dict(cls=cls, tag=tag, cx=cx, cy=cy, yaw=yaw, sx=sx, sy=sy, sz=sz))


# --- geometry helpers (self-contained; independent of the evaluator) --------------
def corners(o, grow=0.0):
    c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
    hx, hy = o["sx"] / 2 + grow, o["sy"] / 2 + grow
    return [(o["cx"] + c * x - s * y, o["cy"] + s * x + c * y)
            for x, y in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def _axes(p):
    out = []
    for i in range(4):
        dx, dy = p[(i + 1) % 4][0] - p[i][0], p[(i + 1) % 4][1] - p[i][1]
        out.append((-dy, dx))
    return out


def overlap(a, b, grow=0.0, eps=1e-4):
    """Strict-interior overlap of two oriented rectangles (SAT); touching is not overlap."""
    pa, pb = corners(a, grow), corners(b, grow)
    for ax in _axes(pa) + _axes(pb):
        ra = [ax[0] * x + ax[1] * y for x, y in pa]
        rb = [ax[0] * x + ax[1] * y for x, y in pb]
        n = math.hypot(*ax)
        if min(ra[0:4] + [1e9]) >= max(rb) - eps * n or min(rb) >= max(ra) - eps * n:
            return False
    return True


def inside_floor(o, margin=0.3):
    return all(margin <= x <= W - margin and margin <= y <= H - margin for x, y in corners(o))


# --- 1. doors (in the wall plane) ----------------------------------------------------
DOCK_W, DOCK_H, PERS_W, PERS_H = 3.0, 3.6, 1.0, 2.1
doors = []   # (wall, centre along wall, width, height)
for y in (6.0, 15.0, 24.0):
    add("door", f"dock{int(y)}", -WALL_T / 2, y, 0.12, DOCK_W, DOCK_H)
    doors.append(("W", y, DOCK_W, DOCK_H))
add("door", "pers_n", 8.5, H + WALL_T / 2, PERS_W, 0.12, PERS_H); doors.append(("N", 8.5, PERS_W, PERS_H))
add("door", "pers_e", W + WALL_T / 2, 20.0, 0.12, PERS_W, PERS_H); doors.append(("E", 20.0, PERS_W, PERS_H))
add("door", "pers_s", 40.0, -WALL_T / 2, PERS_W, 0.12, PERS_H); doors.append(("S", 40.0, PERS_W, PERS_H))

# --- 2. racking: three double-sided rows (2.2 m deep, 4.5 m high), 3.0 m aisles ------
RACK_D, RACK_Z = 2.2, 4.5
row_y = (5.1, 10.3, 15.5)
mod_x = (14.85, 20.95, 27.05, 33.15)
for r, y in enumerate(row_y, 1):
    for m, x in enumerate(mod_x, 1):
        if r == 3 and m == 4:
            add("rack", f"r{r}m{m}", 31.65, y, 2.7, RACK_D, RACK_Z)     # short end module
        else:
            add("rack", f"r{r}m{m}", x, y, 5.7, RACK_D, RACK_Z)
# column/end protectors (low barriers) at rack-row ends
for r, y in enumerate(row_y, 1):
    add("barrier", f"rackguard_w{r}", 11.55, y, 0.3, RACK_D, 0.5)
add("barrier", "rackguard_e1", 36.45, row_y[0], 0.3, RACK_D, 0.5)
add("barrier", "rackguard_e2", 36.45, row_y[1], 0.3, RACK_D, 0.5)

# --- 3. machine cells along the north wall ---------------------------------------------
MACH = [  # tag, kind, cx, sx, sy, sz
    ("m1", "cnc_mill", 14.0, 3.2, 2.6, 2.4), ("m2", "lathe", 19.5, 3.0, 1.5, 1.7),
    ("m3", "press", 25.0, 2.6, 2.4, 3.2), ("m4", "cnc_mill", 31.0, 3.2, 2.6, 2.4),
    ("m5", "laser_cutter", 37.5, 4.0, 2.2, 2.0), ("m6", "injection_mould", 44.0, 4.2, 2.4, 2.6),
]
BACK_Y = 29.5
for tag, kind, cx, sx, sy, sz in MACH:
    add("machine", f"{tag}_{kind}", cx, BACK_Y - sy / 2, sx, sy, sz)
    front = BACK_Y - sy
    yb = front - 0.9
    half = sx / 2 + 0.45
    add("barrier", f"{tag}_front", cx, yb, 2 * half, 0.1, 1.1)
    for side, sgn in (("l", -1), ("r", 1)):
        add("barrier", f"{tag}_side{side}", cx + sgn * (half + 0.05), (yb + 0.05 + front) / 2,
            0.1, front - yb - 0.05, 1.1)

# --- 4. forklifts (mast down, 2.6 x 1.15 x 2.1) --------------------------------------
add("forklift", "fl1", 4.2, 10.5, 2.6, 1.15, 2.1, math.radians(90))
add("forklift", "fl2", 3.6, 19.6, 2.6, 1.15, 2.1, math.radians(-78))
add("forklift", "fl3", 9.2, 3.2, 2.6, 1.15, 2.1, math.radians(180))
# forklift exclusion rails between loading bay and staging (gaps left for traffic)
for tag, y in (("rail1", 3.5), ("rail2", 21.0), ("rail3", 27.0)):
    add("barrier", tag, 6.0, y, 0.1, 3.0, 1.1)

# --- 5. workbenches ------------------------------------------------------------------
for i, y in enumerate((3.0, 5.2, 7.4, 12.0, 14.4), 1):
    add("workbench", f"wall{i}", 47.4, y, 0.8, 1.8, 0.9, math.radians(0))   # along east wall (sy=1.8 along y)
add("workbench", "island1", 42.5, 14.0, 3.0, 1.2, 0.9)
add("workbench", "back1", 42.0, 6.0, 2.4, 0.9, 0.9)
add("workbench", "back2", 42.0, 7.0, 2.4, 0.9, 0.9)
add("workbench", "qa1", 40.5, 2.8, 1.8, 0.8, 0.9, math.radians(4))

# --- 6. pallets (manual placements) ----------------------------------------------------
PAL = (1.2, 0.8)
man_pal = [  # tag, x, y, yaw, height
    ("rk3a", 33.9, 14.95, 0.0, 1.2), ("rk3b", 35.2, 14.95, 0.03, 0.15), ("rk3c", 34.5, 16.05, -0.05, 1.5),
    ("aisle1", 22.0, 8.2, 0.15, 1.0), ("aisle2", 29.7, 7.0, -0.2, 0.15),
    ("asm1", 44.5, 18.5, 0.1, 0.9), ("asm2", 43.5, 21.0, 1.57, 0.15), ("asm3", 40.0, 19.0, 0.0, 1.2),
    ("mw1", 16.5, 17.75, 0.0, 1.2), ("mw2", 24.0, 17.75, 1.57, 0.15), ("mw3", 33.0, 21.4, 0.05, 1.1),
]
for tag, x, y, yaw, h in man_pal:
    add("pallet", tag, x, y, PAL[0], PAL[1], h, yaw)

# --- 7. seeded random placement: staging/bay pallets, then clutter ---------------------
rng = random.Random(SEED)
LANES = [  # keep traffic lanes free of clutter and random pallets
    (11.0, 7.0, 37.5, 8.4), (11.0, 12.2, 37.5, 13.5), (11.0, 19.0, 37.5, 20.5),
    (11.0, 1.2, 37.5, 2.4), (5.4, 0.0, 6.7, 30.0), (0.0, 0.0, 2.3, 30.0),
    (7.5, 27.0, 9.5, 30.0), (38.0, 0.0, 41.0, 2.0),
]


def in_lane(o):
    for x0, y0, x1, y1 in LANES:
        lane = dict(cls="lane", tag="", cx=(x0 + x1) / 2, cy=(y0 + y1) / 2, yaw=0.0, sx=x1 - x0, sy=y1 - y0, sz=1)
        if overlap(o, lane):
            return True
    return False


def try_place(make, region, n, margin, max_try=4000, use_lanes=True):
    placed = 0
    for _ in range(max_try):
        if placed == n:
            break
        o = make(region)
        if not inside_floor(o, 0.3) or (use_lanes and in_lane(o)):
            continue
        if any(overlap(o, p, grow=margin / 2) for p in objs):
            continue
        objs.append(o)
        placed += 1
    if placed != n:
        raise RuntimeError(f"placed {placed}/{n} for {region}")


cnt = {"p": 0, "o": 0}


def make_pallet(region):
    x0, y0, x1, y1 = region
    cnt["p"] += 1
    base = rng.choice((0.0, math.pi / 2))
    h = rng.choice((0.15, 0.15, 1.0, 1.3, 1.5))
    return dict(cls="pallet", tag=f"stg{cnt['p']}", cx=rng.uniform(x0, x1), cy=rng.uniform(y0, y1),
                yaw=base + rng.gauss(0, math.radians(6)), sx=PAL[0], sy=PAL[1], sz=h)


try_place(make_pallet, (6.8, 1.0, 10.4, 26.0), 12, 0.5)
try_place(make_pallet, (2.4, 1.0, 5.3, 29.0), 8, 0.6)

KINDS = [("bin", 0.8, 0.6, 0.8), ("drum", 0.6, 0.6, 0.9), ("cone", 0.3, 0.3, 0.7), ("cart", 1.0, 0.6, 0.9),
         ("crate", 0.7, 0.7, 0.5), ("extinguisher", 0.3, 0.3, 1.1), ("cable_reel", 1.0, 1.0, 0.8),
         ("tool_chest", 0.9, 0.5, 1.2)]
CLUSTERS = [  # cx, cy, sigma, n  -- clutter clumps near walls, rack ends, cell sides; not an even grid
    (9.0, 15.0, 2.5, 5), (4.5, 27.0, 1.5, 3), (12.5, 20.5, 1.5, 3), (36.0, 19.0, 1.5, 3),
    (47.0, 10.0, 2.0, 4), (39.0, 12.0, 2.0, 3), (22.0, 24.0, 1.5, 3), (35.0, 24.0, 1.3, 2),
    (11.8, 1.0, 1.2, 2), (30.0, 1.0, 2.0, 2), (46.5, 1.2, 1.0, 2), (8.0, 8.5, 1.5, 2),
]


def make_obstacle_factory(cx, cy, sig):
    def make(_):
        cnt["o"] += 1
        kind, sx, sy, sz = rng.choice(KINDS)
        return dict(cls="obstacle", tag=f"{kind}{cnt['o']}", cx=rng.gauss(cx, sig), cy=rng.gauss(cy, sig),
                    yaw=rng.uniform(0, math.pi), sx=sx, sy=sy, sz=sz)
    return make


for cx, cy, sig, n in CLUSTERS:
    try_place(make_obstacle_factory(cx, cy, sig), None, n, 0.25)

# --- validation -----------------------------------------------------------------------
for i, a in enumerate(objs):
    for b in objs[i + 1:]:
        if overlap(a, b):
            raise RuntimeError(f"overlap {a['cls']}.{a['tag']} / {b['cls']}.{b['tag']}")
tags = [f"{o['cls']}.{o['tag']}" for o in objs]
assert len(tags) == len(set(tags)), "duplicate object tags"
for o in objs:
    if o["cls"] != "door":
        assert inside_floor(o, 0.2), (o["cls"], o["tag"])


def connectivity_report():
    """Largest clearance radius r for which all key points lie in one free component.
    Pure-python BFS on a 0.1 m grid. Robot footprint is unknown; this is a property of the world."""
    res = 0.1
    nx, ny = int(W / res), int(H / res)

    def blocked(r):
        occ = [[False] * ny for _ in range(nx)]
        for o in objs:
            if o["cls"] == "door":
                continue
            c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
            hx, hy = o["sx"] / 2, o["sy"] / 2
            ext = abs(c) * hx + abs(s) * hy + r, abs(s) * hx + abs(c) * hy + r
            for i in range(max(0, int((o["cx"] - ext[0]) / res)), min(nx, int((o["cx"] + ext[0]) / res) + 1)):
                for j in range(max(0, int((o["cy"] - ext[1]) / res)), min(ny, int((o["cy"] + ext[1]) / res) + 1)):
                    px, py = (i + .5) * res - o["cx"], (j + .5) * res - o["cy"]
                    u, v = c * px + s * py, -s * px + c * py
                    dx, dy = max(abs(u) - hx, 0), max(abs(v) - hy, 0)
                    if math.hypot(dx, dy) <= r:
                        occ[i][j] = True
        for i in range(nx):
            for j in range(ny):
                x, y = (i + .5) * res, (j + .5) * res
                if min(x, W - x, y, H - y) < r:
                    occ[i][j] = True
        return occ

    keys = [(1.2, 6.0), (1.2, 15.0), (1.2, 24.0), (8.5, 28.8), (24.0, 7.6), (24.0, 12.9), (24.0, 19.7),
            (24.0, 2.0), (30.0, 24.8), (44.0, 4.0), (44.0, 11.0), (46.8, 20.0), (40.0, 1.2)]
    best = None
    r = 0.20
    while r <= 1.30:
        occ = blocked(r)
        ks = [(int(x / res), int(y / res)) for x, y in keys]
        if any(occ[i][j] for i, j in ks):
            break
        seen = {ks[0]}
        stack = [ks[0]]
        while stack:
            i, j = stack.pop()
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                a, b = i + di, j + dj
                if 0 <= a < nx and 0 <= b < ny and not occ[a][b] and (a, b) not in seen:
                    seen.add((a, b)); stack.append((a, b))
        if all(k in seen for k in ks):
            best = round(r, 2)
        else:
            break
        r += 0.05
    return best, len(keys)


# --- SDF writer -------------------------------------------------------------------------
def f(v):
    return f"{v:.4f}".rstrip("0").rstrip(".") if abs(v) > 1e-9 else "0"


def box_model(name, cx, cy, cz, yaw, sx, sy, sz, rgb, collide=True, a=1.0):
    mat = (f"<material><ambient>{rgb[0]:.2f} {rgb[1]:.2f} {rgb[2]:.2f} {a}</ambient>"
           f"<diffuse>{rgb[0]:.2f} {rgb[1]:.2f} {rgb[2]:.2f} {a}</diffuse></material>")
    col = (f"<collision name='collision'><geometry><box><size>{f(sx)} {f(sy)} {f(sz)}</size></box></geometry></collision>"
           if collide else "")
    return (f"    <model name='{name}'><static>true</static><pose>{f(cx)} {f(cy)} {f(cz)} 0 0 {f(yaw)}</pose>"
            f"<link name='body'>{col}<visual name='visual'><geometry><box><size>{f(sx)} {f(sy)} {f(sz)}</size></box></geometry>"
            f"{mat}</visual></link></model>\n")


def structure():
    out = [box_model("structure__floor", W / 2, H / 2, -0.05, 0, W, H, 0.1, (0.55, 0.55, 0.57))]
    walls = {"W": (-WALL_T / 2, None), "E": (W + WALL_T / 2, None), "S": (None, -WALL_T / 2), "N": (None, H + WALL_T / 2)}
    for side, (fx, fy) in walls.items():
        along_x = fx is None          # N/S walls run along x
        lo, hi = (-WALL_T, W + WALL_T) if along_x else (-WALL_T, H + WALL_T)
        ops = sorted((c - w / 2, c + w / 2, h) for s, c, w, h in doors if s == side)
        cur, k = lo, 0

        def seg(a, b, z0, z1):
            nonlocal k
            if b - a < 1e-6:
                return
            mid, ln, hz = (a + b) / 2, b - a, z1 - z0
            if along_x:
                out.append(box_model(f"structure__wall_{side}{k}", mid, fy, z0 + hz / 2, 0, ln, WALL_T, hz, (0.82, 0.82, 0.80)))
            else:
                out.append(box_model(f"structure__wall_{side}{k}", fx, mid, z0 + hz / 2, 0, WALL_T, ln, hz, (0.82, 0.82, 0.80)))
            k += 1
        for a, b, h in ops:
            seg(cur, a, 0, WALL_H)
            seg(a, b, h, WALL_H)       # lintel above the door leaf
            cur = b
        seg(cur, hi, 0, WALL_H)
    return "".join(out)


def decals():
    out = []
    for n, (x0, y0, x1, y1) in ZONES.items():
        out.append(box_model(f"zone__{n}", (x0 + x1) / 2, (y0 + y1) / 2, 0.005, 0, x1 - x0, y1 - y0, 0.01,
                             ZONE_RGBA[n], collide=False))
    return "".join(out)


def sdf():
    head = f"""<?xml version="1.0" ?>
<!-- GENERATED by tools/gen_factory_world.py (seed {SEED}). NOT loaded in Gazebo by the author:
     no ROS 2 / Gazebo exists in the authoring container. Written for Gazebo Harmonic (gz-sim 8, SDF 1.9).
     Frame: origin at SW interior floor corner, x east, y north, z up. Interior {W:g} x {H:g} m.
     Model names: <class>__<zone>__<tag> = ground-truth object; structure__* = floor/walls (not objects);
     zone__* = floor decals (visual only, no collision). The inventory is derived from THIS file. -->
<sdf version="1.9">
  <world name="semantic_factory">
    <physics name="default_physics" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.75 0.78 0.82 1</background><shadows>true</shadows></scene>
    <light type="directional" name="roof_sun"><cast_shadows>true</cast_shadows><pose>{W/2:g} {H/2:g} 12 0 0 0</pose>
      <diffuse>0.8 0.8 0.78 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -1</direction></light>
"""
    body = ["    <!-- ===== structure ===== -->\n", structure(), "    <!-- ===== zone decals (visual only) ===== -->\n", decals(),
            "    <!-- ===== ground-truth objects ===== -->\n"]
    for o in sorted(objs, key=lambda o: (o["cls"], o["tag"])):
        z = zone_of(o["cx"], o["cy"])
        body.append(box_model(f"{o['cls']}__{z}__{o['tag']}", o["cx"], o["cy"], o["sz"] / 2, o["yaw"],
                              o["sx"], o["sy"], o["sz"], CLASS_RGB[o["cls"]]))
    return head + "".join(body) + "  </world>\n</sdf>\n"


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..", "worlds", "factory.sdf")
    with open(out, "w") as fh:
        fh.write(sdf())
    by = {}
    for o in objs:
        by[o["cls"]] = by.get(o["cls"], 0) + 1
    best, nk = connectivity_report()
    print("objects:", len(objs), dict(sorted(by.items())))
    print(f"free-space connectivity: all {nk} key points connected up to clearance radius {best} m (grid 0.1 m)")
    print("wrote", os.path.normpath(out))
