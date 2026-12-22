import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(ROOT, "scripts", "realcore", "device_stats.py")
A = {"tick_rate": 1000, "threads": [
    {"name": "app_thread", "id": 1, "busy": 100, "idle": 900},
    {"name": "nvmf_tgt_poll_group_000", "id": 2, "busy": 1000, "idle": 1000},
    {"name": "nvmf_tgt_poll_group_001", "id": 3, "busy": 0, "idle": 2000}]}
B = {"tick_rate": 1000, "threads": [
    {"name": "app_thread", "id": 1, "busy": 150, "idle": 1850},
    {"name": "nvmf_tgt_poll_group_000", "id": 2, "busy": 1600, "idle": 1400},
    {"name": "nvmf_tgt_poll_group_001", "id": 3, "busy": 100, "idle": 2900}]}


class DeviceStatsTest(unittest.TestCase):
    def run_tool(self, a, b):
        with tempfile.TemporaryDirectory() as tmp:
            pa, pb, out = (os.path.join(tmp, n) for n in ("a.json", "b.json", "o.json"))
            json.dump(a, open(pa, "w")); json.dump(b, open(pb, "w"))
            r = subprocess.run([sys.executable, "-I", SCRIPT, pa, pb, "--out", out],
                               capture_output=True, text=True)
            res = json.load(open(out)) if r.returncode == 0 else None
            return r, res

    def test_busy_fractions(self):
        r, res = self.run_tool(A, B)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("MAX_BUSY=0.6", r.stdout)
        self.assertAlmostEqual(res["poll_groups"]["nvmf_tgt_poll_group_000"], 0.6)
        self.assertAlmostEqual(res["poll_groups"]["nvmf_tgt_poll_group_001"], 0.1)
        self.assertEqual(res["active_poll_groups"], 2)

    def test_engine_threads_count_toward_max_busy(self):
        a, b = json.loads(json.dumps(A)), json.loads(json.dumps(B))
        a["threads"].append({"name": "iau_engine_0", "id": 9, "busy": 0, "idle": 1000})
        b["threads"].append({"name": "iau_engine_0", "id": 9, "busy": 800, "idle": 1200})
        r, res = self.run_tool(a, b)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertAlmostEqual(res["engines"]["iau_engine_0"], 0.8)
        self.assertAlmostEqual(res["max_busy_engine"], 0.8)
        self.assertAlmostEqual(res["max_busy_ssd"], 0.6)
        self.assertIn("MAX_BUSY=0.8000", r.stdout)
        self.assertEqual(res["active_poll_groups"], 2)

    def test_no_poll_groups_is_error(self):
        a = {"tick_rate": 1, "threads": [{"name": "app_thread", "id": 1, "busy": 1, "idle": 1}]}
        r, _ = self.run_tool(a, a)
        self.assertEqual(r.returncode, 2)


if __name__ == "__main__":
    unittest.main()
