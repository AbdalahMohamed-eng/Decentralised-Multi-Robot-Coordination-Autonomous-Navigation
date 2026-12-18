"""Association rule, one clause per test. Hand-built detection records; synthetic; no ground truth involved."""
import os
import math
import random
import unittest

from semantic_pipeline.association import AssocParams, associate


def det(i, robot="R1", frame=0, cls="pallet", pos=(0.0, 0.0, 0.5), yaw=0.0, dims=(1.2, 0.8, 1.0), conf=0.8, cam=None, t=None):
    return {"detection_id": i, "robot": robot, "frame_id": frame, "t_s": float(frame if t is None else t), "class": cls,
            "confidence": conf, "position": list(pos), "yaw_rad": yaw, "dimensions": list(dims),
            "camera_position": list(cam if cam is not None else (pos[0], pos[1], 0.25))}   # range ~0 unless a camera is given


class Rule(unittest.TestCase):
    def test_same_object_two_robots_one_record(self):
        r = associate([det("a", "R1", 0, pos=(5, 5, .5)), det("b", "R2", 0, pos=(5.1, 5.05, .5))])
        self.assertEqual(len(r), 1)
        self.assertEqual(r[0]["observed_by"], ["R1", "R2"])
        self.assertEqual(sorted(r[0]["member_detections"]), ["a", "b"])

    def test_adjacent_objects_same_frame_stay_apart(self):
        r = associate([det("a", pos=(5, 5, .5)), det("b", pos=(6.1, 5, .5)), det("c", "R2", pos=(5.05, 5, .5)), det("d", "R2", pos=(6.12, 5, .5))])
        self.assertEqual(len(r), 2)
        self.assertTrue(all(len(x["member_detections"]) == 2 for x in r))

    def test_far_apart_stay_apart(self):
        self.assertEqual(len(associate([det("a", pos=(1, 1, .5)), det("b", "R2", pos=(8, 8, .5))])), 2)

    def test_class_must_match(self):
        self.assertEqual(len(associate([det("a", cls="pallet"), det("b", "R2", cls="obstacle")])), 2)

    def test_cannot_link_same_robot_frame(self):
        r = associate([det("a", pos=(5, 5, .5)), det("b", pos=(5.2, 5, .5))])        # one frame cannot see one object twice
        self.assertEqual(len(r), 2)

    def test_same_robot_later_frame_merges(self):
        self.assertEqual(len(associate([det("a", frame=0, pos=(5, 5, .5)), det("b", frame=1, pos=(5.1, 5, .5))])), 1)

    def test_yaw_gate_only_for_elongated(self):
        a, b = det("a", yaw=0.0, dims=(5.7, 2.2, 4.5), cls="rack"), det("b", "R2", yaw=math.pi / 2, dims=(5.7, 2.2, 4.5), cls="rack")
        self.assertEqual(len(associate([a, b])), 2)
        a, b = det("a", yaw=0.0, dims=(0.6, 0.6, 0.9), cls="obstacle"), det("b", "R2", yaw=math.pi / 2, dims=(0.6, 0.6, 0.9), cls="obstacle")
        self.assertEqual(len(associate([a, b])), 1)
        a, b = det("a", yaw=0.1, dims=(5.7, 2.2, 4.5), cls="rack"), det("b", "R2", yaw=math.pi - 0.1, dims=(5.7, 2.2, 4.5), cls="rack")
        self.assertEqual(len(associate([a, b])), 1, "headings are mod 180")

    def test_size_gate(self):
        self.assertEqual(len(associate([det("a", dims=(1.2, .8, 1)), det("b", "R2", dims=(3.6, 2.4, 3))])), 2)

    def test_range_term_widens_gate(self):
        near = associate([det("a", pos=(5, 5, .5), cam=(5, 5, .5)), det("b", "R2", pos=(5.7, 5, .5), cam=(5.7, 5, .5))])
        far = associate([det("a", pos=(5, 5, .5), cam=(13, 5, .5)), det("b", "R2", pos=(5.7, 5, .5), cam=(13.7, 5, .5))])
        self.assertEqual((len(near), len(far)), (2, 1))                # 0.7 m apart: > 0.5 m at zero range, < 0.5 + 0.05*8 at 8 m

    def test_merge_pass_repairs_a_split(self):
        seq = [det("A", "R1", 1, pos=(5.0, 5, .5)), det("B", "R2", 2, pos=(5.6, 5, .5)), det("C", "R3", 3, pos=(5.3, 5, .5))]
        self.assertEqual(len(associate(seq)), 1)
        self.assertEqual(len(associate(seq, AssocParams(merge_records=False))), 2)

    def test_fusion(self):
        r = associate([det("a", "R1", pos=(0, 0, .5), conf=0.9, yaw=0.1), det("b", "R2", pos=(0.2, 0, .5), conf=0.3, yaw=math.pi - 0.1)])[0]
        self.assertAlmostEqual(r["position"][0], 0.2 * 0.3 / 1.2, places=9)           # weighted mean
        self.assertAlmostEqual(r["confidence"], 1 - 0.1 * 0.7, places=9)              # noisy-or
        self.assertLess(abs(math.sin(r["yaw_rad"])), 0.2)                             # circular mean mod pi, not pi/2

    def test_refuses_non_detection_fields(self):
        for bad in ("gt_id", "depth_ref_m", "true_position"):
            d = det("a"); d[bad] = 1
            with self.assertRaises(ValueError):
                associate([d])
        d = det("a"); del d["camera_position"]
        with self.assertRaises(ValueError):
            associate([d])

    def test_order_independent(self):
        rnd = random.Random(1)
        ds = [det(f"d{i}", f"R{i % 3}", i // 3, pos=(rnd.uniform(0, 3), rnd.uniform(0, 3), .5)) for i in range(60)]
        a = associate(ds)
        rnd.shuffle(ds)
        self.assertEqual(a, associate(ds))

    def test_records_conform_to_schema(self):
        r = associate([det("a")])[0]
        self.assertEqual(set(r), {"record_id", "class", "position", "yaw_rad", "dimensions", "confidence", "observed_by", "last_observed_s", "member_detections"})


if __name__ == "__main__":
    unittest.main()


class IncrementalEquivalence(unittest.TestCase):
    def _dets(self, seed, **kw):
        from synthgen.generator import SynthConfig, generate, load_inventory_raw
        from semantic_eval.loaders import load_inventory
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "worlds", "factory_inventory.json")
        run = generate(load_inventory_raw(path), SynthConfig(n_robots=7, seed=seed, **kw))
        return [{k: v for k, v in d.items() if k != "depth_ref_m"} for d in run.detections]

    def test_streaming_by_whole_batches_equals_batch_associate(self):
        import itertools
        from semantic_pipeline.association import IncrementalAssociator, associate
        dets = self._dets(5, pos_sigma_m=0.2, bearing_sigma_deg=1.0, miss_rate=0.1, fp_per_frame=0.5, confusion_rate=0.05)
        dets.sort(key=lambda d: (d["t_s"], str(d["robot"]), d["frame_id"], d["detection_id"]))
        groups = [list(g) for _, g in itertools.groupby(dets, key=lambda d: (d["t_s"], str(d["robot"]), d["frame_id"]))]
        inc = IncrementalAssociator()
        for i in range(0, len(groups), 3):
            inc.add([d for g in groups[i:i + 3] for d in g])
        self.assertEqual(inc.records(), associate(dets))

    def test_an_older_batch_after_a_newer_one_is_refused(self):
        from semantic_pipeline.association import IncrementalAssociator
        dets = self._dets(6)
        dets.sort(key=lambda d: d["t_s"])
        inc = IncrementalAssociator().add(dets[-5:])
        with self.assertRaises(ValueError):
            inc.add(dets[:5])
