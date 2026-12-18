import json
import math
import os
import unittest

from semantic_eval import geometry as G
from semantic_eval import metrics as M
from semantic_eval.evaluate import evaluate
from semantic_eval.loaders import load_inventory, validate_map
from tests.synthetic import clone, perfect_map

ROOT = os.path.join(os.path.dirname(__file__), "..")
INV = load_inventory(os.path.join(ROOT, "worlds", "factory_inventory.json"))


def ev(m):
    return evaluate(INV, validate_map(m))["metrics"]


class Geometry(unittest.TestCase):
    def test_iou_identity_and_disjoint(self):
        b = (0, 0, 1, 0.3, 2, 1, 2)
        self.assertAlmostEqual(G.iou3d(b, b), 1.0)
        self.assertEqual(G.iou3d(b, (10, 0, 1, 0, 2, 1, 2)), 0.0)

    def test_iou_half_overlap(self):
        a, b = (0, 0, 1, 0, 2, 2, 2), (1, 0, 1, 0, 2, 2, 2)           # half of each box shared
        self.assertAlmostEqual(G.iou3d(a, b), 4 / 12)                  # inter 4, union 12

    def test_iou_square_rotated_90_is_same(self):
        self.assertAlmostEqual(G.iou3d((0, 0, 1, 0, 2, 2, 2), (0, 0, 1, math.pi / 2, 2, 2, 2)), 1.0)

    def test_iou_vertical_miss(self):
        self.assertEqual(G.iou3d((0, 0, 1, 0, 2, 2, 2), (0, 0, 5, 0, 2, 2, 2)), 0.0)

    def test_yaw_error_half_turn_symmetry(self):
        self.assertAlmostEqual(G.yaw_error_deg(math.pi, 0.0), 0.0)
        self.assertAlmostEqual(G.yaw_error_deg(math.radians(100), 0.0), 80.0)
        self.assertAlmostEqual(G.yaw_error_deg(math.radians(-170), math.radians(170)), 20.0)

    def test_raster_area(self):
        grid = G.make_grid((-1, 11), (-1, 11), 0.05)
        m = G.rasterise([(5, 5, 0.7, 4.0, 2.0)], grid)
        self.assertAlmostEqual(m.sum() * 0.05 ** 2, 8.0, delta=0.15)


class AP(unittest.TestCase):
    def test_ap_hand_computed(self):
        self.assertAlmostEqual(M.ap_all_point([1, 0], 2), 0.5)
        self.assertAlmostEqual(M.ap_all_point([1, 1], 2), 1.0)
        self.assertEqual(M.ap_all_point([], 2), 0.0)
        self.assertIsNone(M.ap_all_point([1], 0))


class Perfect(unittest.TestCase):
    def test_perfect_two_robots(self):
        m = ev(perfect_map(INV, ("R1", "R2")))
        for k, d in m["detection"].items():
            self.assertAlmostEqual(d["mAP"], 1.0, msg=k)
            for c, p in d["per_class"].items():
                self.assertEqual((p["precision"], p["recall"]), (1.0, 1.0), msg=(k, c))
        self.assertAlmostEqual(m["semantic_miou"]["mIoU"], 1.0)
        self.assertEqual(m["semantic_miou"]["classes_averaged"], 8)
        self.assertAlmostEqual(m["localisation"]["position_error_3d_m"]["max"], 0.0)
        self.assertAlmostEqual(m["localisation"]["orientation_error_deg"]["max"], 0.0, places=6)
        self.assertEqual(m["coverage"]["found_same_class"], len(INV["objects"]))
        a = m["association"]
        self.assertEqual((a["splits"], a["wrong_merges"]), (0, 0))
        self.assertEqual(a["correct_merges"], a["cross_robot_opportunities"])
        self.assertEqual(a["correct_merges"], len(INV["objects"]))
        self.assertAlmostEqual(m["depth_scale"]["scale_proxy_median_ratio"], 1.0)


class Failures(unittest.TestCase):
    def test_missing_class(self):
        s = perfect_map(INV)
        s["records"] = [r for r in s["records"] if r["class"] != "pallet"]
        m = ev(s)
        p = m["detection"]["iou0.25"]["per_class"]["pallet"]
        self.assertEqual(p["recall"], 0.0)
        self.assertIn("not_computed", p["precision"])
        self.assertEqual(p["ap"], 0.0)
        self.assertLess(m["detection"]["iou0.25"]["mAP"], 1.0)
        self.assertEqual(m["semantic_miou"]["per_class"]["pallet"]["iou"], 0.0)
        self.assertLess(m["coverage"]["fraction_same_class"], 1.0)
        self.assertTrue(all("pallet" in i for i in m["coverage"]["missed_ids"]))

    def test_translation_error_is_reported(self):
        s = perfect_map(INV)
        for r in s["records"]:
            r["position"][0] += 0.1
        m = ev(s)["localisation"]
        self.assertAlmostEqual(m["position_error_3d_m"]["p50"], 0.1, places=9)
        self.assertEqual(m["unmatched_records"], 0)

    def test_yaw_flip_is_free_but_90_is_not(self):
        s = perfect_map(INV)
        for r in s["records"]:
            r["yaw_rad"] += math.pi
        self.assertAlmostEqual(ev(s)["localisation"]["orientation_error_deg"]["max"], 0.0, places=6)
        s = perfect_map(INV)
        for r in s["records"]:
            r["yaw_rad"] += math.radians(30)
        self.assertAlmostEqual(ev(s)["localisation"]["orientation_error_deg"]["p50"], 30.0, places=6)

    def test_far_record_is_unmatched_not_hidden(self):
        s = perfect_map(INV)
        s["records"][0]["position"][0] += 5.0
        m = ev(s)["localisation"]
        self.assertEqual(m["unmatched_records"], 1)
        self.assertEqual(m["unmatched_gt"], 1)

    def test_duplicate_record_is_fp_and_split(self):
        s = perfect_map(INV)
        victim = next(r for r in s["records"] if r["class"] == "rack")
        gid = victim["record_id"][4:]
        dup = clone(victim); dup["record_id"] = "dup"; dup["confidence"] = 0.5
        d2 = clone(next(d for d in s["detections"] if d["detection_id"] == f"d_R1_{gid}")); d2["detection_id"] = "d_R1_dup"
        s["detections"].append(d2)
        dup["member_detections"] = ["d_R1_dup"]
        victim["member_detections"] = [x for x in victim["member_detections"] if x != "d_R1_dup"]
        s["records"].append(dup)
        m = ev(s)
        self.assertEqual(m["association"]["splits"], 1)
        self.assertEqual(m["association"]["examples"]["splits"][0]["gt"], gid)
        p = m["detection"]["iou0.25"]["per_class"]["rack"]
        self.assertEqual(p["fp"], 1)
        self.assertAlmostEqual(p["precision"], 12 / 13)

    def test_wrong_merge(self):
        s = perfect_map(INV)
        a, b = [r for r in s["records"] if r["class"] == "pallet"][:2]
        a["member_detections"] += b["member_detections"]
        s["records"].remove(b)
        m = ev(s)["association"]
        self.assertEqual(m["wrong_merges"], 1)
        self.assertEqual(len(m["examples"]["wrong_merges"][0]["gt"]), 2)

    def test_two_robots_one_record_per_robot_is_split_and_missed_merge(self):
        s = perfect_map(INV, ("R1", "R2"))
        r = s["records"][0]
        gid = r["record_id"][4:]
        r2 = clone(r); r2["record_id"] = "second"
        r["member_detections"] = [f"d_R1_{gid}"]; r2["member_detections"] = [f"d_R2_{gid}"]
        s["records"].append(r2)
        a = ev(s)["association"]
        self.assertEqual(a["splits"], 1)
        self.assertEqual(a["correct_merges"], len(INV["objects"]) - 1)


class DepthScale(unittest.TestCase):
    @staticmethod
    def scaled(k):
        s = perfect_map(INV)
        for d in s["detections"]:
            c, p = d["camera_position"], d["position"]
            d["position"] = [c[i] + k * (p[i] - c[i]) for i in range(3)]
            true_r = math.dist(c, p)
            d["depth_ref_m"] = true_r; d["depth_est_m"] = true_r * k
        return s

    def test_scale_separate_from_bearing(self):
        m = ev(self.scaled(1.3))["depth_scale"]
        self.assertAlmostEqual(m["scale_median_ratio_depth_ref"], 1.3, places=9)
        self.assertAlmostEqual(m["scale_proxy_median_ratio"], 1.3, places=6)
        self.assertLess(m["ray_lateral_offset_m"]["max"], 1e-6)         # bearing perfect, only range is wrong
        self.assertGreater(m["detection_position_error_3d_m"]["p50"], 1.0)

    def test_large_scale_error_does_not_change_identity(self):
        s = self.scaled(2.0)                                            # 5 m range error, far outside any distance gate
        m = ev(s)
        self.assertEqual(m["depth_scale"]["assigned_to_gt"], len(INV["objects"]))
        self.assertEqual(m["depth_scale"]["assignment_basis"]["reference"], len(INV["objects"]))
        a = m["association"]
        self.assertEqual((a["splits"], a["wrong_merges"]), (0, 0))      # same records, same members: identity unchanged
        # ...but the record positions are as wrong as the detections: localisation shows it as unmatched, not hidden
        for r in s["records"]:
            c = [r["position"][0] - 5.0, r["position"][1], 0.3]
            r["position"] = [c[i] + 2.0 * (r["position"][i] - c[i]) for i in range(3)]
        loc = ev(s)["localisation"]
        self.assertGreater(loc["unmatched_records"], 0)

    def test_no_reference_depth_is_declared(self):
        s = perfect_map(INV)
        self.assertIn("not_computed", ev(s)["depth_scale"]["scale_median_ratio_depth_ref"])

    def test_false_positive_detection_is_not_assigned(self):
        s = perfect_map(INV)
        s["detections"][0]["position"] = [500.0, 500.0, 1.0]
        m = ev(s)["depth_scale"]
        self.assertEqual(m["not_assigned"], 1)


class Amendment11(unittest.TestCase):
    """metrics-spec/1.1: object-relative M2 gate, and reference-point M3 assignment. Hand-built, synthetic."""
    @staticmethod
    def two_pallets():
        a = {"id": "A", "class": "pallet", "position": [10.0, 5.0, 0.5], "yaw_rad": 0.0, "dimensions": [1.2, 0.8, 1.0]}
        b = dict(a, id="B", position=[10.0, 6.1, 0.5])
        return a, b

    def test_duplicate_record_no_longer_finds_a_neighbour_within_the_old_2m_gate(self):
        a, b = self.two_pallets()
        recs = [{"record_id": f"r{i}", "class": "pallet", "position": list(a["position"]), "yaw_rad": 0.0, "dimensions": [1.2, .8, 1.0],
                 "confidence": .8, "observed_by": ["R1"], "last_observed_s": 0, "member_detections": []} for i in range(2)]
        pairs = M.match_m2([a, b], recs)
        self.assertEqual(len(pairs), 1)                     # the duplicate sits 1.1 m from B: inside 2.0 m, outside max(0.5, 0.72)
        self.assertEqual(M.coverage([a, b], recs)["found_same_class"], 1)

    def test_radius_grows_with_object_size(self):
        rack = {"id": "K", "class": "rack", "position": [20.0, 10.0, 2.25], "yaw_rad": 0.0, "dimensions": [5.7, 2.2, 4.5]}
        self.assertAlmostEqual(M.object_radius(rack), 0.5 * math.hypot(5.7, 2.2))
        cone = {"id": "C", "class": "obstacle", "position": [1.0, 1.0, 0.3], "yaw_rad": 0.0, "dimensions": [0.3, 0.3, 0.7]}
        self.assertEqual(M.object_radius(cone), 0.5)

    def test_reference_point_beats_a_farther_object_on_the_same_ray(self):
        near = {"id": "near", "class": "pallet", "position": [5.0, 0.0, 0.5], "yaw_rad": 0.0, "dimensions": [1.2, .8, 1.0]}
        far = dict(near, id="far", position=[14.0, 0.0, 0.5])
        d = {"detection_id": "d", "robot": "R1", "class": "pallet", "position": [5.05, 0.0, 0.5], "camera_position": [0.0, 0.0, 0.5]}
        no_ref = M.assign_detections([near, far], [d])["d"]
        with_ref = M.assign_detections([near, far], [dict(d, depth_ref_m=4.4)])["d"]
        self.assertEqual(with_ref[0], "near")
        self.assertEqual(with_ref[2], "reference")
        self.assertEqual(no_ref[2], "ray")                   # 1.0 rule retained as the fallback

    def test_reference_point_is_scale_proof(self):
        near = {"id": "near", "class": "pallet", "position": [5.0, 0.0, 0.5], "yaw_rad": 0.0, "dimensions": [1.2, .8, 1.0]}
        far = dict(near, id="far", position=[11.0, 0.0, 0.5])
        d = {"detection_id": "d", "robot": "R1", "class": "pallet", "position": [10.0, 0.0, 0.5], "camera_position": [0.0, 0.0, 0.5],
             "depth_ref_m": 4.4}                             # reported at twice the range (scale 2), sensor says the surface is at 4.4 m
        self.assertEqual(M.assign_detections([near, far], [d])["d"][0], "near")

    def test_reference_point_far_from_every_object_is_unassigned(self):
        a, _ = self.two_pallets()
        d = {"detection_id": "d", "robot": "R1", "class": "pallet", "position": [3.0, 0.0, 0.5], "camera_position": [0.0, 0.0, 0.5], "depth_ref_m": 3.0}
        self.assertIsNone(M.assign_detections([a], [d])["d"][0])


class LatencyRate(unittest.TestCase):
    def test_rate_and_drop(self):
        fl = {"target_rate_hz": 2.0, "frames":
              [{"robot": "R1", "frame_id": i, "t_capture_s": i * 0.5, "t_done_s": i * 0.5 + 0.3, "processed": True} for i in range(5)] +
              [{"robot": "R2", "frame_id": i, "t_capture_s": i * 0.5, "t_done_s": i * 0.5 + 0.9 if i != 2 else None,
                "processed": i != 2} for i in range(5)]}
        m = M.latency_rate(fl)
        r1, r2 = m["per_robot"]["R1"], m["per_robot"]["R2"]
        self.assertTrue(r1["sustained"]); self.assertAlmostEqual(r1["latency_s"]["p50"], 0.3)
        self.assertFalse(r2["sustained"]); self.assertEqual(r2["dropped"], 1)
        self.assertFalse(m["all_robots_sustained"])


class NotComputed(unittest.TestCase):
    def test_missing_inputs_are_declared_not_zeroed(self):
        s = perfect_map(INV)
        del s["detections"]
        for r in s["records"]:
            r.pop("member_detections")
        m = ev(s)
        for k in ("association", "depth_scale", "latency_and_rate"):
            self.assertIn("not_computed", m[k], k)

    def test_single_robot_merge_not_computed(self):
        a = ev(perfect_map(INV, ("R1",)))["association"]
        self.assertIn("not_computed", a["correct_merges"])
        self.assertEqual((a["splits"], a["wrong_merges"]), (0, 0))

    def test_validation_rejects_bad_input(self):
        s = perfect_map(INV)
        s["records"][0]["class"] = "person"
        with self.assertRaises(ValueError):
            validate_map(s)
        s = perfect_map(INV)
        s["records"][1]["member_detections"].append(s["records"][0]["member_detections"][0])
        with self.assertRaises(ValueError):
            validate_map(s)

    def test_result_is_json_serialisable_and_labelled(self):
        r = evaluate(INV, validate_map(perfect_map(INV)))
        json.dumps(r)
        self.assertEqual(r["label"], "SIMULATION-ONLY")


if __name__ == "__main__":
    unittest.main()


class ProposedMiouConf(unittest.TestCase):
    def test_tau_zero_equals_frozen_miou_and_cut_removes_low_confidence_records(self):
        from semantic_eval.metrics import semantic_miou
        from semantic_eval.proposed.miou_conf import semantic_miou_conf
        gt = [{"id": "a", "class": "pallet", "position": [5.0, 5.0, 0.5], "yaw_rad": 0.0, "dimensions": [1.2, 0.8, 1.0]}]
        good = {"record_id": "r1", "class": "pallet", "position": [5.0, 5.0, 0.5], "yaw_rad": 0.0, "dimensions": [1.2, 0.8, 1.0], "confidence": 0.95}
        junk = {"record_id": "r2", "class": "pallet", "position": [9.0, 9.0, 0.5], "yaw_rad": 0.0, "dimensions": [1.2, 0.8, 1.0], "confidence": 0.3}
        self.assertEqual(semantic_miou_conf(gt, [good, junk], 0.0)["mIoU"], semantic_miou(gt, [good, junk])["mIoU"])
        self.assertLess(semantic_miou(gt, [good, junk])["mIoU"], 0.6)
        self.assertAlmostEqual(semantic_miou_conf(gt, [good, junk], 0.5)["mIoU"], 1.0)
