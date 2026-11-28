"""High-friction test conditions (cluster/high_friction_conditions.py) and the CONDITIONS switch in the scripts."""
import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from cluster import high_friction_conditions as hf  # noqa: E402


def run(code, env=None):
    return subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True,
                          env=dict(os.environ, PYTHONPATH=str(ROOT), **(env or {})))


class TestConditions(unittest.TestCase):
    def test_every_condition_uses_the_high_range(self):
        for L in hf.CONDITIONS:
            self.assertEqual(hf.overrides(L)["FRICTION_RANGE"], (0.3, 1.0))
            self.assertEqual(hf.overrides(L)["FRICTION_MODE"], "random")

    def test_set_args_have_no_spaces_inside_a_value(self):
        for L in hf.CONDITIONS:
            args = hf.set_args(L).split(" ")
            self.assertEqual(len(args), len(hf.overrides(L)))
        self.assertIn("FRICTION_RANGE=(0.3,1.0)", hf.set_args("D2"))

    def test_probes(self):
        for L in ("D2", "F2"):
            self.assertNotIn("PROBE_ENABLED", hf.overrides(L))
        for L in ("E2", "G2"):  # middle pushes only: the config default PROBE_END_PULLS is off
            self.assertTrue(hf.overrides(L)["PROBE_ENABLED"])
            self.assertNotIn("PROBE_END_PULLS", hf.overrides(L))
        self.assertTrue(hf.overrides("H2")["PROBE_END_PULLS"] and hf.overrides("H2")["PROBE_EDGE_PUSH"])

    def test_comparisons_name_real_conditions(self):
        for _, a, b, kind in hf.COMPARISONS:
            self.assertIn(a, hf.CONDITIONS)
            self.assertIn(b, hf.CONDITIONS)
            self.assertEqual(kind, "difference")

    def test_refuses_to_print_submit_lines_without_thresholds(self):
        if hf.PUSH_N is None or hf.EDGE_N is None:
            r = subprocess.run([sys.executable, "cluster/high_friction_conditions.py"], cwd=ROOT,
                               capture_output=True, text=True)
            self.assertNotEqual(r.returncode, 0)
            self.assertEqual(r.stdout, "")


class TestSwitch(unittest.TestCase):
    def test_scripts_read_the_named_conditions_file(self):
        code = ("import sys; sys.path.insert(0, 'cluster'); import replays; from cluster import analyze_final; "
                "print(sorted(replays.fc.CONDITIONS), sorted(analyze_final.fc.CONDITIONS))")
        out = run(code, {"CONDITIONS": "high_friction_conditions"}).stdout
        self.assertEqual(out.count("'D2'"), 2)
        self.assertNotIn("'A'", out)

    def test_default_is_the_final_run(self):
        out = run("import sys; sys.path.insert(0, 'cluster'); import replays; print(sorted(replays.fc.CONDITIONS))").stdout
        self.assertIn("'A'", out)


if __name__ == "__main__":
    unittest.main()
