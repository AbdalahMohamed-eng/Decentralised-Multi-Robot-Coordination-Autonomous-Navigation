import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SDF = os.path.join(ROOT, "worlds", "factory.sdf")
INVJ = os.path.join(ROOT, "worlds", "factory_inventory.json")


class WorldChain(unittest.TestCase):
    def test_generator_reproduces_committed_sdf(self):
        with tempfile.TemporaryDirectory() as t:
            out = os.path.join(t, "w.sdf")
            subprocess.run([sys.executable, os.path.join(ROOT, "tools", "gen_factory_world.py"), out], check=True, capture_output=True)
            self.assertEqual(open(out, "rb").read(), open(SDF, "rb").read())

    def test_inventory_is_derived_from_committed_sdf(self):
        with tempfile.TemporaryDirectory() as t:
            out = os.path.join(t, "i.json")
            subprocess.run([sys.executable, os.path.join(ROOT, "tools", "derive_inventory.py"), SDF, out], check=True, capture_output=True)
            self.assertEqual(json.load(open(out)), json.load(open(INVJ)))
        self.assertEqual(json.load(open(INVJ))["world_sha256"], hashlib.sha256(open(SDF, "rb").read()).hexdigest())

    def test_every_object_model_is_in_inventory_and_class_set(self):
        inv = json.load(open(INVJ))
        import xml.etree.ElementTree as ET
        names = {m.get("name") for m in ET.parse(SDF).getroot().iter("model")}
        objs = {n for n in names if not n.startswith(("structure__", "zone__"))}
        self.assertEqual(objs, {o["id"] for o in inv["objects"]})
        self.assertEqual({o["class"] for o in inv["objects"]}, set(inv["class_set"]))
        self.assertEqual(inv["n_objects"], len(objs))


if __name__ == "__main__":
    unittest.main()
