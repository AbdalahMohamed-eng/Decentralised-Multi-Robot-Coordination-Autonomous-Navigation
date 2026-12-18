import json
import os

import numpy as np

from offline import expectations as X
from semantic_pipeline.backproject import backproject, intrinsics, optical_pose, project

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_backproject_round_trip():
    K = intrinsics(900, 905, 960, 540)
    T = optical_pose(3.0, -2.0, 0.4, 0.7, pitch=0.1)
    rng = np.random.default_rng(1)
    uv = rng.uniform([0, 0], [1920, 1080], (200, 2))
    z = rng.uniform(0.8, 9, 200)
    p = backproject(uv, z, K, T)
    uv2, z2 = project(p, K, T)
    assert np.abs(uv2 - uv).max() < 1e-8 and np.abs(z2 - z).max() < 1e-9


def test_every_revision_names_an_existing_expectation_and_has_a_reason():
    for (axis, metric), (kind, reason) in X.REVISIONS.items():
        assert metric in X.EXPECT[axis], (axis, metric)
        assert len(reason) > 40


def test_pre_registered_table_was_not_edited_for_the_revised_metrics():
    # the original directions stay in EXPECT; revisions live in REVISIONS only
    assert X.EXPECT["pos_sigma_m"]["splits"] == "U" and X.EXPECT["confusion_rate"]["e_loc"] == "F"


def test_check_kinds_on_toy_data():
    spec = X.KIND["mAP25"]
    assert X.check("D", "mAP25", [0.9, 0.7, 0.4], [0, 1, 2], spec)[0]
    assert not X.check("D", "mAP25", [0.9, 0.9, 0.9], [0, 1, 2], spec)[0]
    assert X.check("Us", "splits", [0, 10, 400, 392], [0, 1, 2, 3], X.COUNT)[0]
    assert X.check("F_upto:1", "e_yaw", [0, 1, 50], [0, 1, 2], X.DEGREES)[0]


def test_recorded_sweep_result_says_every_axis_ok_and_labels_itself_synthetic():
    p = os.path.join(ROOT, "offline", "results", "axes_check.json")
    d = json.load(open(p))
    assert "SYNTHETIC" in d["label"] and d["spec"] == "metrics-spec/1.1"
    for axis, a in d["report"].items():
        for m, c in a["checks"].items():
            assert c["ok"] is True, (axis, m, c["detail"])
