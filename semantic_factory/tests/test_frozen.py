"""Fails if the current metric specification or its parameters change without a new version.
A deliberate change = a new spec version, a new FROZEN.json history entry and a logged deviation."""
import hashlib
import json
import os
import unittest

from semantic_eval.spec import SPEC_VERSION

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def sha(p):
    return hashlib.sha256(open(os.path.join(ROOT, p), "rb").read()).hexdigest()


class Frozen(unittest.TestCase):
    def test_current_spec_unchanged_since_it_was_recorded(self):
        fz = json.load(open(os.path.join(ROOT, "FROZEN.json")))
        self.assertEqual(SPEC_VERSION, fz["spec_version"])
        self.assertEqual(fz["history"][-1]["spec_version"], SPEC_VERSION)
        for path, digest in fz["sha256"].items():
            self.assertEqual(sha(path), digest, f"{path} changed after being recorded: needs a new spec version and a logged deviation")

    def test_history_keeps_the_approved_1_0_record_and_flags_unapproved_amendments(self):
        fz = json.load(open(os.path.join(ROOT, "FROZEN.json")))
        v10 = fz["history"][0]
        self.assertEqual((v10["spec_version"], v10["commit"]), ("metrics-spec/1.0", "aaf8e93"))
        self.assertIn("approved by the project owner", v10["owner_approval"])
        for h in fz["history"][1:]:
            self.assertEqual(h["runs_of_the_study_so_far"], 0, "an amendment made after a study run saw data would be a protocol violation")
            self.assertTrue(h["owner_approval"].startswith(("NOT APPROVED", "approved by the project owner")))


if __name__ == "__main__":
    unittest.main()
