"""Metric implementations. Formulas are in ../METRICS.md; keep the two in step (SPEC_VERSION).

A metric that cannot be computed returns {"value": None, "not_computed": "<reason>"}; it is never 0 or NaN.
"""
import math

import numpy as np

from . import geometry as G
from .spec import (CLASSES, EXAMPLES_MAX, GATE_FLOOR_M, IOU_THRESHOLDS, MIN_RANGE_M, PERCENTILES, RASTER_RES_M,
                   RASTER_X, RASTER_Y, RATE_FRACTION, REF_GATE_M, YAW_MIN_ASPECT)


def nc(reason):
    return {"value": None, "not_computed": reason}


def stats(values, unit):
    v = np.asarray(values, dtype=float)
    if v.size == 0:
        return nc("no samples")
    out = {"n": int(v.size), "unit": unit, "mean": float(v.mean()), "rmse": float(np.sqrt((v ** 2).mean())),
           "min": float(v.min()), "max": float(v.max())}
    for p in PERCENTILES:
        out[f"p{p}"] = float(np.percentile(v, p))
    return out


def object_radius(o):
    """metrics-spec/1.1: matching radius of a ground-truth object = max(0.5 m, half BEV diagonal of its box)."""
    return max(GATE_FLOOR_M, 0.5 * math.hypot(o["dimensions"][0], o["dimensions"][1]))


def gt_box(o):
    return tuple(o["position"]) + (o["yaw_rad"],) + tuple(o["dimensions"])


def rec_box(r):
    return tuple(r["position"]) + (r["yaw_rad"],) + tuple(r["dimensions"])


# ------------------------------------------------------------------ M1: IoU matching, P/R/AP
def ap_all_point(tp_flags, n_gt):
    if n_gt == 0:
        return None
    if not tp_flags:
        return 0.0
    tp = np.cumsum(tp_flags)
    fp = np.cumsum([1 - f for f in tp_flags])
    rec, prec = tp / n_gt, tp / (tp + fp)
    mrec = np.concatenate(([0.0], rec, [1.0]))
    mpre = np.concatenate(([0.0], prec, [0.0]))
    for i in range(len(mpre) - 2, -1, -1):
        mpre[i] = max(mpre[i], mpre[i + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    return float(((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]).sum())


def detection_metrics(gt, records):
    """Per class and per IoU threshold: TP/FP/FN, precision, recall, AP; mAP over classes with >=1 GT object."""
    res = {}
    for thr in IOU_THRESHOLDS:
        per = {}
        for c in CLASSES:
            g = [o for o in gt if o["class"] == c]
            rs = sorted((r for r in records if r["class"] == c), key=lambda r: (-r["confidence"], r["record_id"]))
            used, flags = set(), []
            for r in rs:
                best, bi = 0.0, None
                for k, o in enumerate(g):
                    if k in used:
                        continue
                    v = G.iou3d(rec_box(r), gt_box(o))
                    if v > best:
                        best, bi = v, k
                if bi is not None and best >= thr:
                    used.add(bi)
                    flags.append(1)
                else:
                    flags.append(0)
            tp, fp, n = sum(flags), len(flags) - sum(flags), len(g)
            per[c] = {
                "n_gt": n, "n_records": len(rs), "tp": tp, "fp": fp, "fn": n - tp,
                "precision": (tp / (tp + fp)) if (tp + fp) else nc("no records of this class: precision undefined"),
                "recall": (tp / n) if n else nc("no ground-truth objects of this class"),
                "ap": ap_all_point(flags, n),
            }
        aps = [p["ap"] for p in per.values() if p["ap"] is not None]
        res[f"iou{thr:.2f}"] = {"per_class": per, "mAP": float(np.mean(aps)) if aps else nc("no class with ground truth")}
    return res


# ------------------------------------------------------------------ mIoU (BEV raster)
def semantic_miou(gt, records):
    grid = G.make_grid(RASTER_X, RASTER_Y, RASTER_RES_M)
    per, ious = {}, []
    for c in CLASSES:
        gm = G.rasterise([(o["position"][0], o["position"][1], o["yaw_rad"], o["dimensions"][0], o["dimensions"][1])
                          for o in gt if o["class"] == c], grid)
        pm = G.rasterise([(r["position"][0], r["position"][1], r["yaw_rad"], r["dimensions"][0], r["dimensions"][1])
                          for r in records if r["class"] == c], grid)
        u = int((gm | pm).sum())
        if u == 0:
            per[c] = nc("empty union: class absent in ground truth and prediction")
            continue
        i = int((gm & pm).sum())
        per[c] = {"iou": i / u, "intersection_cells": i, "union_cells": u}
        if gm.any():
            ious.append(i / u)
    return {"per_class": per, "mIoU": float(np.mean(ious)) if ious else nc("no class with ground truth"),
            "raster_res_m": RASTER_RES_M, "classes_averaged": len(ious)}


# ------------------------------------------------------------------ M2: one-to-one distance matching
def match_m2(gt, records, same_class=True):
    cand = []
    for ri, r in enumerate(records):
        for gi, o in enumerate(gt):
            if same_class and r["class"] != o["class"]:
                continue
            d = math.dist(r["position"], o["position"])
            if d <= object_radius(o):
                cand.append((d, r["record_id"], o["id"], ri, gi))
    cand.sort()
    ur, ug, pairs = set(), set(), []
    for d, _, _, ri, gi in cand:
        if ri in ur or gi in ug:
            continue
        ur.add(ri); ug.add(gi); pairs.append((ri, gi, d))
    return pairs


def localisation(gt, records):
    pairs = match_m2(gt, records)
    e3, exy, ez, eyaw, skipped = [], [], [], [], 0
    for ri, gi, d in pairs:
        r, o = records[ri], gt[gi]
        e3.append(d)
        exy.append(math.dist(r["position"][:2], o["position"][:2]))
        ez.append(abs(r["position"][2] - o["position"][2]))
        a, b = sorted(o["dimensions"][:2])
        if b / a >= YAW_MIN_ASPECT:
            eyaw.append(G.yaw_error_deg(r["yaw_rad"], o["yaw_rad"]))
        else:
            skipped += 1
    return {
        "matched_records": len(pairs), "records": len(records), "unmatched_records": len(records) - len(pairs),
        "unmatched_gt": len(gt) - len(pairs), "gate": "max(0.5 m, half BEV diagonal of the ground-truth box)",
        "position_error_3d_m": stats(e3, "m"), "position_error_xy_m": stats(exy, "m"), "position_error_z_m": stats(ez, "m"),
        "orientation_error_deg": stats(eyaw, "deg") if eyaw else nc("no matched object with BEV aspect >= %.1f" % YAW_MIN_ASPECT),
        "orientation_excluded_near_square": skipped,
    }


def coverage(gt, records):
    same = {gt[gi]["id"] for _, gi, _ in match_m2(gt, records)}
    anyc = {gt[gi]["id"] for _, gi, _ in match_m2(gt, records, same_class=False)}
    per = {}
    for c in CLASSES:
        ids = [o["id"] for o in gt if o["class"] == c]
        per[c] = {"found": sum(i in same for i in ids), "total": len(ids)}
    return {"found_same_class": len(same), "found_any_class": len(anyc), "total": len(gt),
            "fraction_same_class": len(same) / len(gt) if gt else nc("empty inventory"),
            "fraction_any_class": len(anyc) / len(gt) if gt else nc("empty inventory"), "per_class": per,
            "missed_ids": sorted(o["id"] for o in gt if o["id"] not in same)}


# ------------------------------------------------------------------ M3: per-detection assignment
def assign_detections(gt, dets):
    """Which physical object did this detection observe?  Returns {det_id: (gt_id|None, lateral_offset_m|None, basis)}.

    metrics-spec/1.1.  basis "reference": the detection logs depth_ref_m (range along its viewing ray to the surface the
    simulated depth sensor saw). The reference surface point q* = cam + depth_ref_m * u (u = unit vector cam -> reported
    position) is independent of any monocular scale error; the object is the same-class ground-truth box nearest to q*,
    provided that distance <= REF_GATE_M.
    basis "ray" (no depth_ref_m): metrics-spec/1.0 rule, unchanged: same class, in front of the camera, the viewing ray passes
    within object_radius of the centre; the smallest lateral_offset / radius wins (ties: id).
    lateral_offset_m = distance from the assigned object's centre to the viewing ray."""
    out = {}
    for d in dets:
        c, p = np.array(d["camera_position"]), np.array(d["position"])
        u = p - c
        n = np.linalg.norm(u)
        best, basis = None, "ray"
        if n > 0:
            u = u / n
            ref = d.get("depth_ref_m")
            if ref is not None and ref > 0:
                basis = "reference"
                q = c + ref * u
                for o in gt:
                    if o["class"] != d["class"]:
                        continue
                    dist = G.point_box_distance(q, o["position"], o["yaw_rad"], o["dimensions"])
                    if dist <= REF_GATE_M and (best is None or (dist, o["id"]) < (best[0], best[1])):
                        v = np.array(o["position"]) - c
                        best = (dist, o["id"], float(np.linalg.norm(v - float(v @ u) * u)))
            else:
                for o in gt:
                    if o["class"] != d["class"]:
                        continue
                    v = np.array(o["position"]) - c
                    t = float(v @ u)
                    if t <= 0:
                        continue
                    lat = float(np.linalg.norm(v - t * u))
                    if lat / object_radius(o) <= 1.0 and (best is None or (lat / object_radius(o), o["id"]) < (best[0], best[1])):
                        best = (lat / object_radius(o), o["id"], lat)
        out[d["detection_id"]] = (best[1], best[2], basis) if best else (None, None, basis)
    return out


def _basis_counts(asg):
    return {"reference": sum(v[2] == "reference" for v in asg.values()), "ray": sum(v[2] == "ray" for v in asg.values())}


def depth_scale(gt, dets):
    """Scale error (depth ratio) kept separate from localisation error.
    Primary: per-detection depth_est_m / depth_ref_m when the layer logs both (depth_ref_m = the simulated depth
    sensor's median depth in the same box, logged for evaluation only). Proxy (always computed): range to the reported
    position over range to the assigned GT centre. Localisation: distance of the reported position to the assigned GT centre."""
    byid = {o["id"]: o for o in gt}
    asg = assign_detections(gt, dets)
    ratio_ref = [d["depth_est_m"] / d["depth_ref_m"] for d in dets
                 if d.get("depth_est_m") and d.get("depth_ref_m") and d["depth_ref_m"] >= MIN_RANGE_M]
    s, loc, lat, short = [], [], [], 0
    for d in dets:
        gid, off, _ = asg[d["detection_id"]]
        if gid is None:
            continue
        p, q, cam = np.array(d["position"]), np.array(byid[gid]["position"]), np.array(d["camera_position"])
        loc.append(float(np.linalg.norm(p - q)))
        lat.append(off)
        true_r, est_r = np.linalg.norm(q - cam), np.linalg.norm(p - cam)
        if true_r < MIN_RANGE_M:
            short += 1
            continue
        s.append(float(est_r / true_r))
    n_matched = sum(v[0] is not None for v in asg.values())
    ref = stats(ratio_ref, "ratio") if ratio_ref else nc("no detection carries depth_est_m and depth_ref_m")
    return {
        "detections": len(dets), "assigned_to_gt": n_matched, "not_assigned": len(dets) - n_matched,
        "assignment_basis": _basis_counts(asg),
        "scale_depth_est_over_ref": ref,
        "scale_median_ratio_depth_ref": float(np.median(ratio_ref)) if ratio_ref else nc("no detection carries depth_est_m and depth_ref_m"),
        "scale_proxy_range_ratio": stats(s, "ratio") if s else nc("no assigned detection with true range >= %.1f m" % MIN_RANGE_M),
        "scale_proxy_median_ratio": float(np.median(s)) if s else nc("no assigned detection"),
        "scale_proxy_caveat": "GT-centre range; biased for large objects seen in part (reported centre is the visible part's centre)",
        "range_too_short_excluded": short,
        "detection_position_error_3d_m": stats(loc, "m"),
        "ray_lateral_offset_m": stats(lat, "m"),
    }


# ------------------------------------------------------------------ association
def association(gt, records, dets):
    full = assign_detections(gt, dets)
    asg = {k: v[0] for k, v in full.items()}
    robot = {d["detection_id"]: d["robot"] for d in dets}
    in_rec = {}
    for r in records:
        for dd in r.get("member_detections", []):
            in_rec[dd] = r["record_id"]
    orphans = [d["detection_id"] for d in dets if d["detection_id"] not in in_rec]
    rec_gts, gt_recs, gt_robots, rec_gt_robots, fp_members = {}, {}, {}, {}, 0
    for dd, rid in in_rec.items():
        g = asg.get(dd)
        if g is None:
            fp_members += 1
            continue
        rec_gts.setdefault(rid, set()).add(g)
        gt_recs.setdefault(g, set()).add(rid)
        gt_robots.setdefault(g, set()).add(robot[dd])
        rec_gt_robots.setdefault((rid, g), set()).add(robot[dd])
    splits, wrong, ex_s, ex_w, ex_c = 0, 0, [], [], []
    for g, rs in sorted(gt_recs.items()):
        if len(rs) > 1:
            splits += len(rs) - 1
            ex_s.append({"gt": g, "records": sorted(rs)})
    for rid, gs in sorted(rec_gts.items()):
        if len(gs) > 1:
            wrong += len(gs) - 1
            ex_w.append({"record": rid, "gt": sorted(gs)})
    opp = sorted(g for g, rb in gt_robots.items() if len(rb) >= 2)
    correct = 0
    for g in opp:
        for rid in sorted(gt_recs[g]):
            if rec_gts[rid] == {g} and len(rec_gt_robots[(rid, g)]) >= 2:
                correct += 1
                ex_c.append({"gt": g, "record": rid, "robots": sorted(rec_gt_robots[(rid, g)])})
                break
    n_robots = len({d["robot"] for d in dets})
    return {
        "rule_under_test": "see run.association_rule in the map",
        "detections": len(dets), "detections_matched_to_gt": sum(v is not None for v in asg.values()),
        "assignment_basis": _basis_counts(full),
        "detections_not_in_any_record": len(orphans), "false_positive_members": fp_members,
        "splits": splits, "wrong_merges": wrong,
        "cross_robot_opportunities": len(opp) if n_robots >= 2 else nc("fewer than two robots produced detections: no cross-robot opportunity"),
        "correct_merges": correct if n_robots >= 2 else nc("fewer than two robots produced detections: no cross-robot opportunity"),
        "correct_merge_rate": (correct / len(opp)) if (n_robots >= 2 and opp) else nc("no ground-truth object was seen by two robots"),
        "examples": {"splits": ex_s[:EXAMPLES_MAX], "wrong_merges": ex_w[:EXAMPLES_MAX], "correct_merges": ex_c[:EXAMPLES_MAX]},
    }


# ------------------------------------------------------------------ latency and sustained rate
def latency_rate(frame_log):
    target = frame_log["target_rate_hz"]
    by = {}
    for fr in frame_log["frames"]:
        by.setdefault(fr["robot"], []).append(fr)
    per, all_lat = {}, []
    for rb, frs in sorted(by.items()):
        done = [f for f in frs if f["processed"]]
        lat = [f["t_done_s"] - f["t_capture_s"] for f in done]
        all_lat += lat
        if not done:
            per[rb] = {"scheduled": len(frs), "processed": 0, "dropped": len(frs), "sustained": False,
                       "sustained_rate_hz": nc("no frame processed")}
            continue
        span = max(f["t_done_s"] for f in done) - min(f["t_capture_s"] for f in frs)
        rate = len(done) / span if span > 0 else None
        dropped = len(frs) - len(done)
        per[rb] = {"scheduled": len(frs), "processed": len(done), "dropped": dropped,
                   "sustained_rate_hz": rate if rate is not None else nc("zero time span"),
                   "sustained": bool(rate is not None and dropped == 0 and rate >= RATE_FRACTION * target),
                   "latency_s": stats(lat, "s")}
    return {"target_rate_hz": target, "rate_fraction_required": RATE_FRACTION, "per_robot": per,
            "latency_s_all_robots": stats(all_lat, "s"),
            "all_robots_sustained": bool(per) and all(p["sustained"] for p in per.values())}
