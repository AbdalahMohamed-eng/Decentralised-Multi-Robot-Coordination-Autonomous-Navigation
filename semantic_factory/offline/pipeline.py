"""generator -> association -> semantic map -> evaluator. SYNTHETIC end to end; not a result about the real system.

This is the only module that imports the generator, the association module and the evaluator together. Information flow:
  inventory --(read)--> generator --> detections (+ truth side-channel)
  detections minus depth_ref_m ------> association ------> records            (no inventory, no truth)
  records + detections + frame_log --> semantic_map/1 --> evaluator (reads the inventory: the scoring step)
  truth side-channel ---------------> offline checks only (oracle association counts)
"""
import os
import time

from semantic_eval.evaluate import evaluate
from semantic_eval.loaders import load_inventory, validate_map
from semantic_pipeline.association import AssocParams, associate, identity_associate
from semantic_pipeline.semantic_map import build_map
from synthgen.generator import SynthConfig, generate, load_inventory_raw

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
INV_PATH = os.path.join(ROOT, "worlds", "factory_inventory.json")
LABEL = "SYNTHETIC: not a result about the real system"


def oracle_association(records, truth):
    """Association counts from the generator's own truth (independent of the evaluator's viewing-ray assignment).
    Only detections whose class was not corrupted ('tp') are counted, mirroring what the evaluator can credit."""
    gt_recs, rec_gts = {}, {}
    for r in records:
        for d in r["member_detections"]:
            t = truth[d]
            if t["kind"] != "tp":
                continue
            gt_recs.setdefault(t["gt"], set()).add(r["record_id"])
            rec_gts.setdefault(r["record_id"], set()).add(t["gt"])
    return {"splits": sum(len(v) - 1 for v in gt_recs.values()),
            "wrong_merges": sum(len(v) - 1 for v in rec_gts.values()),
            "objects_observed": len(gt_recs)}


def run_pipeline(cfg: SynthConfig, params: AssocParams = None, associator="rule", inv=None, inv_raw=None):
    inv = inv or load_inventory(INV_PATH)
    inv_raw = inv_raw or load_inventory_raw(INV_PATH)
    t0 = time.time()
    run = generate(inv_raw, cfg)
    t1 = time.time()
    for_assoc = [{k: v for k, v in d.items() if k != "depth_ref_m"} for d in run.detections]
    recs = identity_associate(for_assoc) if associator == "identity" else associate(for_assoc, params or AssocParams())
    t2 = time.time()
    smap = build_map({"configuration": f"synthetic_{cfg.n_robots}r_{cfg.depth_mode}", "n_robots": cfg.n_robots,
                      "depth_source": cfg.depth_mode, "simulation_only": True, "label": LABEL,
                      "association_rule": "semantic_pipeline.association.associate (offline/ASSOCIATION.md)"
                      if associator == "rule" else "identity (no association)"},
                     recs, run.detections, run.frame_log)
    res = evaluate(inv, validate_map(smap))
    t3 = time.time()
    return {"result": res, "oracle": oracle_association(recs, run.truth), "meta": run.meta, "records": recs, "run": run,
            "timing_s": {"generate": t1 - t0, "associate": t2 - t1, "evaluate": t3 - t2}}
