import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore"))
import fastpath_model as fm  # noqa: E402


class FastPathTest(unittest.TestCase):
    def test_unloaded_is_lmin(self):
        r = fm.simulate(iops=1e6, n=10000)
        self.assertAlmostEqual(r["mean_us"], 1.0, places=9)
        self.assertAlmostEqual(r["p99_us"], 1.0, places=9)

    def test_overload_queues(self):
        r = fm.simulate(iops=500000, n=100, channels=1, tmax=250000)
        self.assertGreater(r["p50_us"], 50.0)
        self.assertAlmostEqual(r["max_us"], 1.0 + 99 * 2.0, places=6)

    def test_lba_policy(self):
        r = fm.simulate(iops=1e6, n=64, policy=1, lbas=[0] * 64)
        self.assertGreater(r["mean_us"], 1.0)

    def test_cli(self):
        out = subprocess.run([sys.executable, "-I", os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "fastpath_model.py"),
                              "--iops", "1000000", "--n", "1000"], capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertIn('"mean_us": 1.0', out.stdout)


if __name__ == "__main__":
    unittest.main()
