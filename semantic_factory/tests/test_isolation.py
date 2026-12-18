"""The association module and the other semantic_pipeline modules must not be able to read ground truth.
Static check: parse the source, whitelist imports, forbid file access and any reference to the inventory / world / evaluator."""
import ast
import glob
import os
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
ALLOWED_IMPORTS = {"math", "dataclasses", "numpy"}
FORBIDDEN_STRINGS = ("inventory", "factory.sdf", ".sdf", "semantic_eval", "synthgen", "ground_truth", "ground truth object")


class Isolation(unittest.TestCase):
    def files(self):
        fs = sorted(glob.glob(os.path.join(ROOT, "semantic_pipeline", "*.py")))
        self.assertGreaterEqual(len(fs), 4)
        return fs

    def test_imports_are_whitelisted(self):
        for f in self.files():
            for n in ast.walk(ast.parse(open(f).read())):
                mods = [a.name for a in n.names] if isinstance(n, ast.Import) else [n.module or ""] if isinstance(n, ast.ImportFrom) and n.level == 0 else []
                for m in mods:
                    self.assertIn(m.split(".")[0], ALLOWED_IMPORTS, f"{os.path.basename(f)} imports {m}")

    def test_no_file_access_calls(self):
        for f in self.files():
            for n in ast.walk(ast.parse(open(f).read())):
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Name):
                    self.assertNotIn(n.func.id, ("open", "exec", "eval", "__import__", "compile"), f)

    def test_no_reference_to_ground_truth_artifacts_in_code(self):
        for f in self.files():
            tree = ast.parse(open(f).read())
            for n in ast.walk(tree):
                if isinstance(n, ast.Constant) and isinstance(n.value, str) and len(n.value) < 200:     # code strings, not docstrings
                    for bad in FORBIDDEN_STRINGS:
                        self.assertNotIn(bad, n.value.lower() if bad.islower() else n.value, f"{os.path.basename(f)}: string literal mentions {bad!r}")
                if isinstance(n, (ast.Name, ast.Attribute)):
                    name = n.id if isinstance(n, ast.Name) else n.attr
                    for bad in ("inventory", "ground_truth", "gt_id", "truth"):
                        self.assertNotIn(bad, name.lower(), f"{os.path.basename(f)} uses identifier {name}")

    def test_association_has_no_evaluator_or_generator_in_its_namespace(self):
        import semantic_pipeline.association as a
        self.assertFalse({"semantic_eval", "synthgen", "json", "os"} & set(vars(a)))


if __name__ == "__main__":
    unittest.main()
