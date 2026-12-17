"""Load and validate the ground-truth inventory and a semantic map. Failures raise ValueError (never silently repaired)."""
import json
import math

from .spec import CLASSES


def _vec(v, n, what):
    if not (isinstance(v, (list, tuple)) and len(v) == n and all(isinstance(x, (int, float)) and math.isfinite(x) for x in v)):
        raise ValueError(f"{what}: expected {n} finite numbers, got {v!r}")
    return [float(x) for x in v]


def load_inventory(path):
    with open(path) as fh:
        inv = json.load(fh)
    if inv.get("schema") != "factory_inventory/1":
        raise ValueError("inventory: unexpected schema")
    if tuple(inv["class_set"]) != CLASSES:
        raise ValueError("inventory class_set differs from the frozen class set")
    seen = set()
    for o in inv["objects"]:
        if o["class"] not in CLASSES or o["id"] in seen:
            raise ValueError(f"inventory: bad/duplicate object {o['id']}")
        seen.add(o["id"])
        _vec(o["position"], 3, o["id"]); _vec(o["dimensions"], 3, o["id"])
    return inv


def load_map(path):
    with open(path) as fh:
        return validate_map(json.load(fh))


def validate_map(m):
    if m.get("schema") != "semantic_map/1":
        raise ValueError("semantic map: unexpected schema (want semantic_map/1)")
    run = m.get("run") or {}
    for k in ("configuration", "n_robots", "depth_source", "simulation_only"):
        if k not in run:
            raise ValueError(f"run.{k} missing")
    if run["depth_source"] not in ("sim_metric", "monocular_relative"):
        raise ValueError("run.depth_source must be sim_metric or monocular_relative")
    ids = set()
    for r in m.get("records", []):
        if r["record_id"] in ids:
            raise ValueError(f"duplicate record_id {r['record_id']}")
        ids.add(r["record_id"])
        if r["class"] not in CLASSES:
            raise ValueError(f"record {r['record_id']}: class {r['class']!r} outside the fixed class set")
        _vec(r["position"], 3, r["record_id"])
        d = _vec(r["dimensions"], 3, r["record_id"])
        if min(d) <= 0:
            raise ValueError(f"record {r['record_id']}: non-positive dimension")
        if not (isinstance(r["yaw_rad"], (int, float)) and math.isfinite(r["yaw_rad"])):
            raise ValueError(f"record {r['record_id']}: bad yaw")
        if not (0.0 <= r["confidence"] <= 1.0):
            raise ValueError(f"record {r['record_id']}: confidence outside [0,1]")
    dets = m.get("detections")
    if dets is not None:
        did = set()
        for d in dets:
            if d["detection_id"] in did:
                raise ValueError(f"duplicate detection_id {d['detection_id']}")
            did.add(d["detection_id"])
            if d["class"] not in CLASSES:
                raise ValueError(f"detection {d['detection_id']}: class outside the fixed class set")
            _vec(d["position"], 3, d["detection_id"]); _vec(d["camera_position"], 3, d["detection_id"])
        owner = {}
        for r in m.get("records", []):
            for dd in r.get("member_detections", []):
                if dd not in did:
                    raise ValueError(f"record {r['record_id']} cites unknown detection {dd}")
                if dd in owner:
                    raise ValueError(f"detection {dd} belongs to two records")
                owner[dd] = r["record_id"]
    return m
