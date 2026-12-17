"""Evaluate one semantic map against the inventory.

    python -m semantic_eval.evaluate --inventory worlds/factory_inventory.json --map run.json --out result.json

Reads the inventory (ground truth). The detection / association code must never import this package or read the inventory.
"""
import argparse
import json

from . import metrics as M
from .loaders import load_inventory, load_map
from .spec import SPEC_VERSION


def evaluate(inv, smap):
    gt, recs, dets = inv["objects"], smap.get("records", []), smap.get("detections")
    run = smap["run"]
    out = {
        "schema": "semantic_eval_result/1", "spec_version": SPEC_VERSION, "inventory_world_sha256": inv["world_sha256"],
        "run": run,
        "label": "SIMULATION-ONLY" if run["simulation_only"] else "hardware-comparable",
        "metrics": {},
    }
    m = out["metrics"]
    m["detection"] = M.detection_metrics(gt, recs)
    m["semantic_miou"] = M.semantic_miou(gt, recs)
    m["localisation"] = M.localisation(gt, recs)
    m["coverage"] = M.coverage(gt, recs)
    if dets is None:
        why = "map has no 'detections' list (raw per-frame detections with robot id and camera position are required)"
        m["depth_scale"] = M.nc(why)
        m["association"] = M.nc(why)
    else:
        m["depth_scale"] = M.depth_scale(gt, dets)
        m["association"] = M.association(gt, recs, dets)
        m["association"]["rule_under_test"] = run.get("association_rule", M.nc("run.association_rule not stated in the map"))
    fl = smap.get("frame_log")
    m["latency_and_rate"] = M.latency_rate(fl) if fl else M.nc("map has no 'frame_log' (every scheduled frame, processed or skipped, is required)")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--inventory", required=True)
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    res = evaluate(load_inventory(a.inventory), load_map(a.map))
    with open(a.out, "w") as fh:
        json.dump(res, fh, indent=1)
        fh.write("\n")


if __name__ == "__main__":
    main()
