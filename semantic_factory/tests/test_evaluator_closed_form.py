"""PROVE THE EVALUATOR against known ground truth: inject a known noise level through the generator and require the
evaluator to report the value that probability theory says it should. SYNTHETIC; not a result about the real system.

Reference values (X ~ N(0, s^2) per axis):
  mean |3D isotropic noise|   = 2*sqrt(2/pi) * s  = 1.5958 s
  mean |2D noise|             = sqrt(pi/2) * s     = 1.2533 s      (horizontal error; also the ray-lateral offset of a 3D point error)
  mean |1D noise|             = sqrt(2/pi) * s     = 0.7979 s      (z error; yaw error mod 180 for s << 90 deg)
"""
import math
import os
import unittest

from offline.pipeline import INV_PATH, run_pipeline
from semantic_eval import metrics as M
from semantic_eval.evaluate import evaluate
from semantic_eval.loaders import load_inventory, validate_map
from semantic_pipeline.semantic_map import build_map
from synthgen.generator import SynthConfig, generate, load_inventory_raw

INV, RAW = load_inventory(INV_PATH), load_inventory_raw(INV_PATH)


def one_record_per_object(run):
    """Truth-built records (TEST ONLY): the first true detection of each object becomes that object's only record."""
    seen, recs = set(), []
    for d in run.detections:
        t = run.truth[d["detection_id"]]
        if t["kind"] == "tp" and t["gt"] not in seen:
            seen.add(t["gt"])
            recs.append({"record_id": f"r_{t['gt']}", "class": d["class"], "position": d["position"], "yaw_rad": d["yaw_rad"],
                         "dimensions": d["dimensions"], "confidence": d["confidence"], "observed_by": [d["robot"]],
                         "last_observed_s": d["t_s"], "member_detections": [d["detection_id"]]})
    return recs, seen


def ev(run, recs, depth="sim_metric"):
    m = build_map({"configuration": "t", "n_robots": 7, "depth_source": depth, "simulation_only": True}, recs, run.detections, run.frame_log)
    return evaluate(INV, validate_map(m))["metrics"]


def rel(a, b):
    return abs(a - b) / b


class ClosedForm(unittest.TestCase):
    def test_position_error(self):
        s = 0.1
        run = generate(RAW, SynthConfig(n_robots=7, pos_sigma_m=s, seed=11))
        recs, _ = one_record_per_object(run)
        m = ev(run, recs)["localisation"]
        self.assertEqual(m["unmatched_records"], 0)
        self.assertLess(rel(m["position_error_3d_m"]["mean"], 1.5958 * s), 0.12)
        self.assertLess(rel(m["position_error_xy_m"]["mean"], 1.2533 * s), 0.12)
        self.assertLess(rel(m["position_error_z_m"]["mean"], 0.7979 * s), 0.15)

    def test_position_error_scales_linearly_until_truncation_and_truncation_is_exact(self):
        gt = {o["id"]: o for o in INV["objects"]}
        means = {}
        for s in (0.05, 0.1, 0.2):
            run = generate(RAW, SynthConfig(n_robots=7, pos_sigma_m=s, seed=11))
            recs, _ = one_record_per_object(run)
            m = ev(run, recs)["localisation"]
            err = {r["record_id"][2:]: math.dist(r["position"], gt[r["record_id"][2:]]["position"]) for r in recs}
            inside = [e for g, e in err.items() if e <= M.object_radius(gt[g])]
            self.assertEqual(m["matched_records"], len(inside))                       # unmatched == beyond the object's radius, exactly
            self.assertEqual(m["unmatched_records"], len(err) - len(inside))
            self.assertAlmostEqual(m["position_error_3d_m"]["mean"], sum(inside) / len(inside), places=9)
            means[s] = (m["position_error_3d_m"]["mean"], m["unmatched_records"])
        self.assertLess(rel(means[0.1][0] / means[0.05][0], 2.0), 0.03)               # untruncated: linear in sigma
        self.assertEqual(means[0.05][1], 0)
        self.assertGreater(means[0.2][1], 0)                                          # truncation appears, and is reported, at 0.2 m

    def test_orientation_error(self):
        s = 10.0
        run = generate(RAW, SynthConfig(n_robots=7, yaw_sigma_deg=s, seed=12))
        recs, _ = one_record_per_object(run)
        m = ev(run, recs)["localisation"]
        self.assertLess(rel(m["orientation_error_deg"]["mean"], 0.7979 * s), 0.15)
        self.assertGreater(m["orientation_excluded_near_square"], 0)                  # near-square objects are skipped, and counted
        self.assertLess(m["position_error_3d_m"]["max"], 1e-9)                         # yaw noise must not move position metrics

    def test_ray_lateral_offset_from_position_noise(self):
        s = 0.1
        run = generate(RAW, SynthConfig(n_robots=7, pos_sigma_m=s, seed=13))
        d = ev(run, one_record_per_object(run)[0])["depth_scale"]
        self.assertEqual(d["not_assigned"], 0)
        self.assertLess(rel(d["ray_lateral_offset_m"]["mean"], 1.2533 * s), 0.05)
        self.assertLess(rel(d["detection_position_error_3d_m"]["mean"], 1.5958 * s), 0.05)

    def test_bearing_noise_gives_range_proportional_lateral_offset(self):
        sb = 2.0
        run = generate(RAW, SynthConfig(n_robots=7, bearing_sigma_deg=sb, seed=14))
        d = ev(run, one_record_per_object(run)[0])["depth_scale"]
        gt = {o["id"]: o for o in INV["objects"]}
        expect = sum(1.2533 * math.radians(sb) * math.dist(x["camera_position"], gt[run.truth[x["detection_id"]]["gt"]]["position"])
                     for x in run.detections) / len(run.detections)
        self.assertLess(rel(d["ray_lateral_offset_m"]["mean"], expect), 0.08)
        self.assertAlmostEqual(d["scale_median_ratio_depth_ref"] if d["scale_median_ratio_depth_ref"] is not None else 1.0, 1.0, places=9)

    def test_monocular_scale_is_recovered(self):
        for bias in (0.7, 1.0, 1.3, 2.0):
            run = generate(RAW, SynthConfig(n_robots=7, depth_mode="monocular_relative", mono_scale_bias=bias, seed=15))
            d = ev(run, one_record_per_object(run)[0], "monocular_relative")["depth_scale"]
            self.assertAlmostEqual(d["scale_median_ratio_depth_ref"], bias, places=9)
            self.assertAlmostEqual(d["scale_proxy_median_ratio"], bias, places=6)       # proxy agrees when nothing else is wrong
            self.assertEqual(d["not_assigned"], 0, "scale error must not remove detections")
        run = generate(RAW, SynthConfig(n_robots=7, depth_mode="monocular_relative", mono_scale_bias=1.3, mono_scale_sigma=0.1, seed=15))
        d = ev(run, one_record_per_object(run)[0], "monocular_relative")["depth_scale"]
        self.assertLess(rel(d["scale_median_ratio_depth_ref"], 1.3), 0.03)

    def test_coverage_equals_objects_with_a_true_detection(self):
        run = generate(RAW, SynthConfig(n_robots=7, pos_sigma_m=0.05, seed=16))
        from semantic_pipeline.association import identity_associate
        recs = identity_associate([{k: v for k, v in d.items() if k != "depth_ref_m"} for d in run.detections])
        c = ev(run, recs)["coverage"]
        seen = {t["gt"] for t in run.truth.values() if t["kind"] == "tp"}
        self.assertEqual(c["found_same_class"], len(seen))
        self.assertEqual(set(c["missed_ids"]), {o["id"] for o in INV["objects"]} - seen)
        self.assertEqual(c["total"], 127)

    def test_frame_log_metrics_match_generator(self):
        for service, expect_sustained in ((0.2, True), (0.9, False)):
            run = generate(RAW, SynthConfig(n_robots=2, service_time_s=service, seed=17))
            m = ev(run, [])["latency_and_rate"]
            dropped = sum(not f["processed"] for f in run.frame_log["frames"])
            self.assertEqual(sum(p["dropped"] for p in m["per_robot"].values()), dropped)
            self.assertAlmostEqual(m["latency_s_all_robots"]["p50"], service, places=9)
            self.assertEqual(m["all_robots_sustained"], expect_sustained)

    def test_evaluator_association_counts_match_generator_oracle_within_assignment_error_at_low_noise(self):
        """Evaluator vs the generator's own truth. They can differ only through detections the evaluator credits to the
        wrong object; one such detection can add at most one split and one wrong merge."""
        o = run_pipeline(SynthConfig(n_robots=7, pos_sigma_m=0.08, bearing_sigma_deg=0.5, seed=18))
        a = o["result"]["metrics"]["association"]
        run = o["run"]
        asg = M.assign_detections(INV["objects"], run.detections)
        tp = [d for d in run.detections if run.truth[d["detection_id"]]["kind"] == "tp"]
        bad = sum(asg[d["detection_id"]][0] != run.truth[d["detection_id"]]["gt"] for d in tp)
        self.assertGreaterEqual(1 - bad / len(tp), 0.999)
        self.assertLessEqual(abs(a["splits"] - o["oracle"]["splits"]), bad)
        self.assertLessEqual(abs(a["wrong_merges"] - o["oracle"]["wrong_merges"]), bad)
        self.assertEqual(a["assignment_basis"]["ray"], 0)

    def test_evaluator_sees_a_forced_wrong_merge_and_split_that_the_generator_planted(self):
        run = generate(RAW, SynthConfig(n_robots=7, seed=19))
        recs, _ = one_record_per_object(run)
        by_cls = {}
        for r in recs:
            by_cls.setdefault(r["class"], []).append(r)
        a, b = by_cls["pallet"][:2]
        full = {d["detection_id"]: d for d in run.detections}
        # plant: merge two different pallets into one record; split a rack's detections over two records
        dets_a = [d["detection_id"] for d in run.detections if run.truth[d["detection_id"]]["gt"] == a["record_id"][2:]]
        dets_b = [d["detection_id"] for d in run.detections if run.truth[d["detection_id"]]["gt"] == b["record_id"][2:]]
        a["member_detections"] = dets_a + dets_b
        rack = by_cls["rack"][0]
        gid = rack["record_id"][2:]
        rd = [d["detection_id"] for d in run.detections if run.truth[d["detection_id"]]["gt"] == gid]
        self.assertGreaterEqual(len(rd), 2)
        recs = [r for r in recs if r is not b]
        for r in recs:
            if r is not a and r is not rack:
                r["member_detections"] = [d["detection_id"] for d in run.detections if run.truth[d["detection_id"]]["gt"] == r["record_id"][2:]]
        rack["member_detections"] = rd[:1]
        recs.append(dict(rack, record_id="rack_second_half", member_detections=rd[1:]))
        m = ev(run, recs)["association"]
        self.assertEqual(m["wrong_merges"], 1)
        self.assertEqual(m["splits"], 1)
        self.assertEqual(m["examples"]["splits"][0]["gt"], gid)


if __name__ == "__main__":
    unittest.main()
