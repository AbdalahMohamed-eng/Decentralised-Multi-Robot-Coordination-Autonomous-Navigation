#!/usr/bin/env python3
"""Derive the ground-truth object inventory from worlds/factory.sdf.

Reads ONLY the SDF (no import of the generator). One entry per <class>__<zone>__<tag> model.
Re-checks, independently of the generator: class set, unique ids, one collision box per model,
visual == collision size, roll = pitch = 0, no pairwise overlap, object centre inside its named zone.

Usage: derive_inventory.py [world.sdf] [out.json]
"""
import hashlib
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

CLASSES = ("machine", "rack", "pallet", "door", "forklift", "workbench", "barrier", "obstacle")
ZONE_TOL = 0.35   # doors sit in the 0.3 m wall plane, just outside the floor rectangle


def floats(text, n):
    v = [float(t) for t in text.split()]
    assert len(v) == n, text
    return v


def corners(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * x - s * y, cy + s * x + c * y)
            for x, y in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]


def overlap(a, b, eps=1e-4):
    pa = corners(a["position"][0], a["position"][1], a["yaw_rad"], *a["dimensions"][:2])
    pb = corners(b["position"][0], b["position"][1], b["yaw_rad"], *b["dimensions"][:2])
    za = (a["position"][2] - a["dimensions"][2] / 2, a["position"][2] + a["dimensions"][2] / 2)
    zb = (b["position"][2] - b["dimensions"][2] / 2, b["position"][2] + b["dimensions"][2] / 2)
    if za[1] <= zb[0] + eps or zb[1] <= za[0] + eps:
        return False
    for p in (pa, pb):
        for i in range(4):
            ax = (-(p[(i + 1) % 4][1] - p[i][1]), p[(i + 1) % 4][0] - p[i][0])
            n = math.hypot(*ax)
            ra = [ax[0] * x + ax[1] * y for x, y in pa]
            rb = [ax[0] * x + ax[1] * y for x, y in pb]
            if min(ra) >= max(rb) - eps * n or min(rb) >= max(ra) - eps * n:
                return False
    return True


def parse(path):
    root = ET.parse(path).getroot()
    world = root.find("world")
    objects, structure, zones = [], [], {}
    for m in world.findall("model"):
        name = m.get("name")
        pose = floats(m.find("pose").text, 6)
        assert abs(pose[3]) < 1e-9 and abs(pose[4]) < 1e-9, f"{name}: roll/pitch must be 0"
        link = m.find("link")
        vis = link.find("visual/geometry/box/size")
        vsz = floats(vis.text, 3)
        cols = link.findall("collision")
        parts = name.split("__")
        if parts[0] == "zone":
            assert not cols
            zones[parts[1]] = [pose[0] - vsz[0] / 2, pose[1] - vsz[1] / 2, pose[0] + vsz[0] / 2, pose[1] + vsz[1] / 2]
            continue
        assert len(cols) == 1, f"{name}: need exactly one collision"
        csz = floats(cols[0].find("geometry/box/size").text, 3)
        assert csz == vsz, f"{name}: visual != collision size"
        if parts[0] == "structure":
            structure.append(dict(id=name, position=pose[:3], yaw_rad=pose[5], dimensions=csz))
            continue
        assert len(parts) == 3 and parts[0] in CLASSES, f"unrecognised model {name}"
        objects.append(dict(id=name, **{"class": parts[0]}, zone=parts[1], position=pose[:3],
                            yaw_rad=pose[5], yaw_deg=round(math.degrees(pose[5]), 4), dimensions=csz, source_model=name))
    return objects, structure, zones


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    sdf = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "worlds", "factory.sdf")
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, "..", "worlds", "factory_inventory.json")
    objects, structure, zones = parse(sdf)
    objects.sort(key=lambda o: o["id"])
    ids = [o["id"] for o in objects]
    assert len(ids) == len(set(ids))
    for o in objects:
        assert o["zone"] in zones, o["id"]
        x0, y0, x1, y1 = zones[o["zone"]]
        x, y = o["position"][:2]
        assert x0 - ZONE_TOL <= x <= x1 + ZONE_TOL and y0 - ZONE_TOL <= y <= y1 + ZONE_TOL, f"{o['id']} outside zone {o['zone']}"
    for i, a in enumerate(objects):
        for b in objects[i + 1:]:
            assert not overlap(a, b), f"overlap {a['id']} {b['id']}"
    floor = next(s for s in structure if s["id"] == "structure__floor")
    counts = {c: sum(o["class"] == c for o in objects) for c in CLASSES}
    assert all(counts.values()), f"every class in the fixed set must occur in the world: {counts}"
    with open(sdf, "rb") as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    doc = {
        "schema": "factory_inventory/1",
        "derived_from": os.path.basename(sdf),
        "world_sha256": sha,
        "frame": "world: origin at SW interior floor corner, x east, y north, z up; metres, radians",
        "dimensions_convention": "dimensions = [sx, sy, sz] along the object's own x, y, z axes; position = box centre; yaw about +z",
        "floor_interior": [floor["dimensions"][0], floor["dimensions"][1]],
        "class_set": list(CLASSES),
        "counts": counts,
        "n_objects": len(objects),
        "zones": {k: [round(v, 4) for v in z] for k, z in sorted(zones.items())},
        "structure_not_objects": sorted(s["id"] for s in structure),
        "objects": objects,
    }
    with open(out, "w") as fh:
        json.dump(doc, fh, indent=1)
        fh.write("\n")
    print(f"{len(objects)} objects {counts}; wrote {os.path.normpath(out)}; sdf sha256 {sha[:12]}")


if __name__ == "__main__":
    main()
