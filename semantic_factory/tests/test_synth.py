"""Generator behaviour. SYNTHETIC; the generator is the one component allowed to read the inventory."""
import json
import math
import os
import unittest

import numpy as np

from synthgen.generator import DEFAULT_TOURS, SynthConfig, generate, route_pose

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
INV = json.load(open(os.path.join(ROOT, "worlds", "factory_inventory.json")))
GT = {o["id"]: o for o in INV["objects"]}
ALLOWED = {"detection_id", "robot", "frame_id", "t_s", "class", "confidence", "position", "yaw_rad", "dimensions",
           "camera_position", "depth_est_m", "depth_ref_m"}


def gen(**kw):
    return generate(INV, SynthConfig(**kw))


class Generator(unittest.TestCase):
    def test_tours_keep_every_camera_outside_every_footprint(self):
        r = gen(n_robots=7)
        for (robot, f), (x, y, z, h) in r.cameras.items():
            for o in INV["objects"]:
                if o["class"] == "door":
                    continue
                c, s = math.cos(o["yaw_rad"]), math.sin(o["yaw_rad"])
                u = (x - o["position"][0]) * c + (y - o["position"][1]) * s
                v = -(x - o["position"][0]) * s + (y - o["position"][1]) * c
                self.assertFalse(abs(u) <= o["dimensions"][0] / 2 + 0.15 and abs(v) <= o["dimensions"][1] / 2 + 0.15,
                                 f"{robot} frame {f} at ({x:.2f},{y:.2f}) is inside/too close to {o['id']}")

    def test_deterministic_and_seed_sensitive(self):
        a, b = gen(seed=3, pos_sigma_m=0.1), gen(seed=3, pos_sigma_m=0.1)
        self.assertEqual(a.detections, b.detections)
        self.assertNotEqual(a.detections, gen(seed=4, pos_sigma_m=0.1).detections)

    def test_detection_records_carry_no_truth(self):
        r = gen(n_robots=2, fp_per_frame=1.0, confusion_rate=0.2)
        for d in r.detections:
            self.assertEqual(set(d), ALLOWED)
        self.assertEqual(set(r.truth), {d["detection_id"] for d in r.detections})

    def test_noise_free_detections_sit_on_ground_truth(self):
        r = gen(n_robots=2)
        self.assertGreater(len(r.detections), 100)
        for d in r.detections:
            o = GT[r.truth[d["detection_id"]]["gt"]]
            self.assertLess(np.linalg.norm(np.array(d["position"]) - o["position"]), 1e-9)
            self.assertEqual(d["class"], o["class"])
            self.assertAlmostEqual(d["depth_est_m"], d["depth_ref_m"], places=9)

    def test_visibility_respects_fov_range_and_occlusion(self):
        r = gen(n_robots=1)
        for d in r.detections:
            cam = np.array(d["camera_position"])
            rng = np.linalg.norm(np.array(d["position"])[:2] - cam[:2])
            self.assertTrue(0.8 - 1e-9 <= rng <= 9.0 + 1e-9)
        far = gen(n_robots=1, max_range_m=3.0)
        self.assertLess(len(far.detections), len(r.detections))

    def test_miss_rate(self):
        base = len(gen(n_robots=2).detections)
        self.assertAlmostEqual(len(gen(n_robots=2, miss_rate=0.5, seed=1).detections) / base, 0.5, delta=0.06)
        self.assertEqual(len(gen(n_robots=2, miss_rate=1.0).detections), 0)

    def test_false_positive_rate(self):
        r = gen(n_robots=2, fp_per_frame=2.0, seed=2)
        fp = sum(t["kind"] == "fp" for t in r.truth.values())
        self.assertAlmostEqual(fp / r.meta["n_processed"], 2.0, delta=0.2)

    def test_class_confusion(self):
        r = gen(n_robots=2, confusion_rate=0.3, seed=5)
        tps = [d for d in r.detections if r.truth[d["detection_id"]]["kind"] != "fp"]
        wrong = sum(d["class"] != GT[r.truth[d["detection_id"]]["gt"]]["class"] for d in tps)
        self.assertAlmostEqual(wrong / len(tps), 0.3, delta=0.04)
        self.assertEqual(wrong, sum(r.truth[d["detection_id"]]["kind"] == "confused" for d in tps))
        m = gen(n_robots=2, confusion_rate=1.0, confusion_matrix={"pallet": {"obstacle": 1.0}})
        for d in m.detections:
            if GT[m.truth[d["detection_id"]]["gt"]]["class"] == "pallet":
                self.assertEqual(d["class"], "obstacle")

    def test_monocular_scale_applies_to_range_and_size(self):
        r = gen(n_robots=2, depth_mode="monocular_relative", mono_scale_bias=1.4)
        for d in r.detections:
            o = GT[r.truth[d["detection_id"]]["gt"]]
            cam = np.array(d["camera_position"])
            self.assertAlmostEqual(d["depth_est_m"] / d["depth_ref_m"], 1.4, places=9)
            self.assertAlmostEqual(np.linalg.norm(np.array(d["position"]) - cam), 1.4 * np.linalg.norm(np.array(o["position"]) - cam), places=6)
            self.assertAlmostEqual(d["dimensions"][0], 1.4 * o["dimensions"][0], places=9)

    def test_robot_scale_offset_is_persistent_per_robot(self):
        r = gen(n_robots=2, depth_mode="monocular_relative", mono_robot_sigma=0.3, seed=7)
        s = {}
        for d in r.detections:
            s.setdefault(d["robot"], set()).add(round(d["depth_est_m"] / d["depth_ref_m"], 6))
        self.assertTrue(all(len(v) == 1 for v in s.values()))
        self.assertNotEqual(s["R1"], s["R2"])

    def test_service_time_over_period_drops_frames_and_logs_them(self):
        ok = gen(n_robots=2, service_time_s=0.3)
        self.assertTrue(all(f["processed"] for f in ok.frame_log["frames"]))
        slow = gen(n_robots=2, service_time_s=1.0)                     # period 0.5 s: every second frame is dropped
        dropped = [f for f in slow.frame_log["frames"] if not f["processed"]]
        self.assertAlmostEqual(len(dropped) / len(slow.frame_log["frames"]), 0.5, delta=0.02)
        self.assertTrue(all(f["t_done_s"] is None for f in dropped))
        self.assertEqual(len(slow.frame_log["frames"]), len(ok.frame_log["frames"]))
        self.assertTrue({d["frame_id"] for d in slow.detections if d["robot"] == "R1"}.isdisjoint({f["frame_id"] for f in dropped if f["robot"] == "R1"}))

    def test_route_pose_out_and_back(self):
        p = [(0.0, 0.0), (10.0, 0.0)]
        self.assertEqual(route_pose(p, 5.0)[:2], (5.0, 0.0))
        x, y, h = route_pose(p, 15.0)
        self.assertAlmostEqual(x, 5.0); self.assertAlmostEqual(abs(h), math.pi)


if __name__ == "__main__":
    unittest.main()
