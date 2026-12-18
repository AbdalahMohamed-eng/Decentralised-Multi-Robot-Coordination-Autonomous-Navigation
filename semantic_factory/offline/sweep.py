"""Noise sweeps through generator -> association -> semantic map -> evaluator. SYNTHETIC; not a result about the real system.

    python3 -m offline.sweep axes          # prove the evaluator: every axis, metric direction vs offline/expectations.py
    python3 -m offline.sweep sensitivity   # fine grids: where association starts to split / merge
    python3 -m offline.sweep configs       # 1/2/7 robots x two depth modes x three arbitrary noise presets
"""
import json
import math
import multiprocessing as mp
import os
import sys
import time
from dataclasses import replace

import numpy as np

from offline import expectations as X
from offline.pipeline import INV_PATH, ROOT, run_pipeline
from semantic_eval import metrics as M
from semantic_eval.loaders import load_inventory
from synthgen.generator import SynthConfig, load_inventory_raw

OUT = os.path.join(ROOT, "offline", "results")
LABEL = "SYNTHETIC: not a result about the real system"
SEEDS = (0, 1, 2)
NAN = float("nan")

AXES = {
    "pos_sigma_m": [0, 0.05, 0.1, 0.2, 0.4, 0.8, 1.6],
    "bearing_sigma_deg": [0, 0.5, 1, 2, 4, 8],
    "yaw_sigma_deg": [0, 5, 10, 20, 40, 60],
    "dim_sigma_frac": [0, 0.1, 0.2, 0.4, 0.8],
    "miss_rate": [0, 0.1, 0.2, 0.4, 0.6, 0.8],
    "fp_per_frame": [0, 0.5, 1, 2, 4],
    "fp_per_frame@fp_conf_mean=0.85": [0, 0.5, 1, 2, 4],
    "confusion_rate": [0, 0.1, 0.2, 0.4, 0.6],
    "mono_scale_bias": [0.5, 0.75, 1.0, 1.25, 1.5, 2.0],
    "mono_robot_sigma": [0, 0.05, 0.1, 0.2, 0.4],
    "service_time_s": [0.1, 0.3, 0.5, 0.7, 1.0, 1.5],
}
MONO_AXES = {"mono_scale_bias", "mono_robot_sigma"}

_G = {}


def _init():
    _G["inv"], _G["raw"] = load_inventory(INV_PATH), load_inventory_raw(INV_PATH)


def _v(x):
    return NAN if (x is None or (isinstance(x, dict) and "not_computed" in x)) else float(x)


def scalars(out, inv):
    m = out["result"]["metrics"]
    d25, d50 = m["detection"]["iou0.25"], m["detection"]["iou0.50"]
    tp = sum(p["tp"] for p in d25["per_class"].values()); fp = sum(p["fp"] for p in d25["per_class"].values())
    fn = sum(p["fn"] for p in d25["per_class"].values())
    loc, cov, a, ds, lr = m["localisation"], m["coverage"], m["association"], m["depth_scale"], m["latency_and_rate"]
    run = out["run"]
    asg = M.assign_detections(inv["objects"], run.detections)
    tpd = [d for d in run.detections if run.truth[d["detection_id"]]["kind"] == "tp"]
    acc = sum(asg[d["detection_id"]][0] == run.truth[d["detection_id"]]["gt"] for d in tpd) / len(tpd) if tpd else NAN
    return {
        "mAP25": _v(d25["mAP"]), "mAP50": _v(d50["mAP"]), "mIoU": _v(m["semantic_miou"]["mIoU"]),
        "precision": tp / (tp + fp) if tp + fp else NAN, "recall": tp / (tp + fn) if tp + fn else NAN,
        "e_loc": _v(loc["position_error_3d_m"].get("mean")), "unmatched": float(loc["unmatched_records"]),
        "e_yaw": _v(loc["orientation_error_deg"].get("mean")) if isinstance(loc["orientation_error_deg"], dict) else NAN,
        "cov_same": _v(cov["fraction_same_class"]), "cov_any": _v(cov["fraction_any_class"]),
        "splits": float(a["splits"]), "wrong": float(a["wrong_merges"]), "merge_rate": _v(a["correct_merge_rate"]),
        "opportunities": _v(a["cross_robot_opportunities"]), "correct_merges": _v(a["correct_merges"]),
        "scale_med": _v(ds["scale_median_ratio_depth_ref"]), "det_err": _v(ds["detection_position_error_3d_m"].get("mean")),
        "ray_lat": _v(ds["ray_lateral_offset_m"].get("mean")), "assigned_frac": ds["assigned_to_gt"] / max(ds["detections"], 1),
        "latency_p50": _v(lr["latency_s_all_robots"].get("p50")) if isinstance(lr, dict) and "latency_s_all_robots" in lr else NAN,
        "dropped": float(sum(p["dropped"] for p in lr["per_robot"].values())), "sustained": 1.0 if lr["all_robots_sustained"] else 0.0,
        "n_det": float(len(run.detections)), "n_rec": float(len(out["records"])),
        "oracle_splits": float(out["oracle"]["splits"]), "oracle_wrong": float(out["oracle"]["wrong_merges"]),
        "observed": float(out["oracle"]["objects_observed"]), "m3_acc": acc,
    }


def _job(args):
    cfgd, associator = args
    cfg = SynthConfig(**cfgd)
    out = run_pipeline(cfg, associator=associator, inv=_G["inv"], inv_raw=_G["raw"])
    return scalars(out, _G["inv"])


def run_many(cfgs, associator="rule", procs=4):
    with mp.Pool(procs, initializer=_init) as pool:
        return pool.map(_job, [(dict(c.__dict__ | {"confusion_matrix": None}), associator) for c in cfgs], chunksize=1)


def axis_cfgs(axis, levels, base, seeds):
    key, _, extra = axis.partition("@")
    ov = dict(kv.split("=") for kv in extra.split(",")) if extra else {}
    ov = {k: float(v) for k, v in ov.items()}
    if key in MONO_AXES:
        ov["depth_mode"] = "monocular_relative"
    return [replace(base, **{**ov, key: lv, "seed": sd}) for lv in levels for sd in seeds], key


def seed_mean(rows, n_levels, n_seeds, metric):
    out = []
    for i in range(n_levels):
        v = [rows[i * n_seeds + j][metric] for j in range(n_seeds)]
        v = [x for x in v if not math.isnan(x)]
        out.append(float(np.mean(v)) if v else NAN)
    return out


REVISED = True


def prove_axes(n_robots=7, seeds=SEEDS):
    base = SynthConfig(n_robots=n_robots)
    report, rawrows = {}, {}
    for axis, levels in AXES.items():
        levels = X.LEVEL_OVERRIDES.get(axis, levels) if REVISED else levels
        t0 = time.time()
        cfgs, key = axis_cfgs(axis, levels, base, seeds)
        rows = run_many(cfgs)
        rawrows[axis] = {"levels": levels, "seeds": list(seeds), "rows": rows}
        checks = {}
        for metric, kind0 in X.EXPECT[axis].items():
            means = seed_mean(rows, len(levels), len(seeds), metric)
            kind = kind0
            rev = X.REVISIONS.get((axis, metric))
            if rev and REVISED:
                kind = rev[0]
            if kind.startswith("EQ_ORACLE:"):
                orc = seed_mean(rows, len(levels), len(seeds), kind.split(":")[1])
                ok = all(abs(a - b) <= 3.0 for a, b in zip(means, orc))
                msg = f"|{metric} - {kind.split(':')[1]}| <= 3 at every level; max gap {max(abs(a - b) for a, b in zip(means, orc)):.2f}"
            elif kind == "NOT_ASSERTED":
                ok, msg = True, "not asserted (see revision reason); values recorded"
            elif kind == "MIN_AT_1":
                i1 = levels.index(1.0)
                ok = means[i1] < 1e-6 and all(m > 0.5 for i, m in enumerate(means) if i != i1)
                msg = "zero at bias 1.0 and > 0.5 m at every other level (matched-only mean; see unmatched)"
            elif kind == "ID":
                tgt = levels
                ok = all(abs(m - t) <= (0.02 * t if metric == "scale_med" else 1e-6) for m, t in zip(means, tgt) if not math.isnan(m))
                msg = f"|value - injected| <= {'2 %' if metric == 'scale_med' else '1e-6'} at every level"
            elif kind.startswith("EXACT"):
                period = 1.0 / base.rate_hz
                ok = all((m == 1.0) == (lv <= period + 1e-9) for m, lv in zip(means, levels))
                msg = f"sustained == (service <= {period:.2f} s) at every level"
            else:
                ok, msg = X.check(kind, metric, means, levels, X.KIND[metric])
            checks[metric] = {"expected": kind, "pre_registered": kind0, "revised": bool(rev and REVISED), "means": means, "ok": ok, "detail": msg}
            if rev and REVISED:
                checks[metric]["revision_reason"] = rev[1]
        report[axis] = {"levels": levels, "checks": checks, "seconds": round(time.time() - t0, 1)}
        bad = [m for m, c in checks.items() if c["ok"] is False]
        print(f"{axis:34s} {len(cfgs):3d} runs {time.time() - t0:5.1f}s   {'ALL AS EXPECTED' if not bad and all(c['ok'] for c in checks.values()) else 'CONTRADICTED: ' + ','.join(bad)}", flush=True)
    return report, rawrows


def onset(levels, values, thr):
    base = values[0]
    prev_l, prev_v = levels[0], 0.0
    for l, v in zip(levels, values):
        d = v - base
        if d >= thr:
            return prev_l + (l - prev_l) * (thr - prev_v) / (d - prev_v) if d > prev_v else l
        prev_l, prev_v = l, d
    return None


SENS_AXES = {   # axis -> (fine levels, mono?)
    "pos_sigma_m": [round(0.1 * i, 2) for i in range(0, 16)],
    "bearing_sigma_deg": [round(0.5 * i, 2) for i in range(0, 17)],
    "yaw_sigma_deg": [5 * i for i in range(0, 19)],
    "dim_sigma_frac": [round(0.1 * i, 2) for i in range(0, 11)],
    "mono_robot_sigma": [round(0.05 * i, 2) for i in range(0, 11)],
}
BACKGROUND = {"dim_sigma_frac": 0.05, "yaw_sigma_deg": 5.0, "range_sigma_frac": 0.02}


def sensitivity(seeds=(0, 1, 2, 3, 4)):
    res = {}
    for n in (7, 2):
        for bg_name, bg in (("clean", {}), ("background", BACKGROUND)):
            if bg and n != 7:
                continue
            for axis, levels in SENS_AXES.items():
                base = SynthConfig(n_robots=n, **{k: v for k, v in bg.items() if k != axis})
                if bg and axis == "dim_sigma_frac":
                    base = replace(base, dim_sigma_frac=0.0)
                sd = seeds if not bg else seeds[:3]
                cfgs, key = axis_cfgs(axis, levels, base, sd)
                rows = run_many(cfgs)
                means = {m: seed_mean(rows, len(levels), len(sd), m) for m in ("splits", "wrong", "oracle_splits", "oracle_wrong", "observed", "m3_acc", "merge_rate", "n_rec", "mAP25", "e_loc")}
                obs = float(np.nanmean(means["observed"]))
                thr_mat = X.SENSITIVITY["material_fraction"] * obs
                res[f"{n}robots/{bg_name}/{axis}"] = {
                    "n_robots": n, "background": bg_name, "axis": axis, "levels": levels, "seeds": len(sd), "mean_objects_observed": obs,
                    "curves": means,
                    "first_split_evaluator": onset(levels, means["splits"], X.SENSITIVITY["first_event_count"]),
                    "first_split_truth": onset(levels, means["oracle_splits"], X.SENSITIVITY["first_event_count"]),
                    "material_split_evaluator": onset(levels, means["splits"], thr_mat),
                    "material_split_truth": onset(levels, means["oracle_splits"], thr_mat),
                    "first_wrong_merge_evaluator": onset(levels, means["wrong"], X.SENSITIVITY["first_event_count"]),
                    "first_wrong_merge_truth": onset(levels, means["oracle_wrong"], X.SENSITIVITY["first_event_count"]),
                    "material_wrong_merge_evaluator": onset(levels, means["wrong"], thr_mat),
                    "material_wrong_merge_truth": onset(levels, means["oracle_wrong"], thr_mat),
                }
                print(f"{n} robots / {bg_name:10s} / {axis:20s} done", flush=True)
    return res


PRESETS = {
    "clean": {},
    "moderate": dict(pos_sigma_m=0.1, bearing_sigma_deg=1.0, yaw_sigma_deg=5.0, dim_sigma_frac=0.05, miss_rate=0.1, fp_per_frame=0.5, confusion_rate=0.05),
    "harsh": dict(pos_sigma_m=0.3, bearing_sigma_deg=3.0, yaw_sigma_deg=15.0, dim_sigma_frac=0.15, miss_rate=0.3, fp_per_frame=1.5, confusion_rate=0.15),
}
MONO_PRESET = {"clean": {}, "moderate": dict(mono_scale_bias=1.2, mono_scale_sigma=0.05, mono_robot_sigma=0.1),
               "harsh": dict(mono_scale_bias=1.5, mono_scale_sigma=0.15, mono_robot_sigma=0.2)}


def configs(seeds=SEEDS):
    out = {}
    for n in (1, 2, 7):
        for mode in ("sim_metric", "monocular_relative"):
            for p, kw in PRESETS.items():
                ov = dict(kw)
                if mode == "monocular_relative":
                    ov |= MONO_PRESET[p]
                rows = run_many([SynthConfig(n_robots=n, depth_mode=mode, seed=s, **ov) for s in seeds])
                out[f"{n}r/{mode}/{p}"] = {m: seed_mean(rows, 1, len(seeds), m)[0] for m in rows[0]}
                print(f"{n} robots {mode:20s} {p}", flush=True)
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    cmd = sys.argv[1] if len(sys.argv) > 1 else "axes"
    if cmd == "axes":
        rep, raw = prove_axes()
        json.dump({"label": LABEL, "spec": "metrics-spec/1.1", "n_robots": 7, "report": rep}, open(os.path.join(OUT, "axes_check.json"), "w"), indent=1)
        json.dump({"label": LABEL, "raw": raw}, open(os.path.join(OUT, "axes_rows.json"), "w"))
    elif cmd == "sensitivity":
        json.dump({"label": LABEL, "spec": "metrics-spec/1.1", "results": sensitivity()}, open(os.path.join(OUT, "sensitivity.json"), "w"), indent=1)
    elif cmd == "configs":
        json.dump({"label": LABEL, "spec": "metrics-spec/1.1", "results": configs()}, open(os.path.join(OUT, "configs.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
