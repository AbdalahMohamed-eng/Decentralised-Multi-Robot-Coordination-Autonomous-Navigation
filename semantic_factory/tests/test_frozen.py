"""Fails if the frozen metric specification or its parameters change. A deliberate change = metrics-spec/1.1 + a logged deviation."""
import hashlib
import json
import os
import unittest

from semantic_eval.spec import SPEC_VERSION

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def sha(p):
    return hashlib.sha256(open(os.path.join(ROOT, p), "rb").read()).hexdigest()


class Frozen(unittest.TestCase):
    def test_spec_unchanged_since_freeze(self):
        fz = json.load(open(os.path.join(ROOT, "FROZEN.json")))
        self.assertEqual(SPEC_VERSION, fz["spec_version"])
        for path, digest in fz["sha256"].items():
            self.assertEqual(sha(path), digest, f"{path} changed after the freeze: needs metrics-spec/1.1 and a logged deviation")


if __name__ == "__main__":
    unittest.main()
