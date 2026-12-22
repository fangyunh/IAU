"""drive_sum.py groups CL3's drive and dbbench folders (docs/realistic_ssd) the way RESULTS.md reports them."""
import os
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "anchor"))
CL3 = os.path.join(ROOT, "docs", "realistic_ssd", "cl3_sm110p_intel")


@unittest.skipUnless(os.path.isdir(CL3), "CL3 data not present")
class DriveSum(unittest.TestCase):
    def test_drive_groups(self):
        import drive_sum
        by = drive_sum.groups(os.path.join(CL3, "cl3_drv"), 18.0)
        med, rng, n = drive_sum.stat(by["S1d1"], "iops")
        self.assertEqual(n, 3)
        self.assertTrue(549000 < med < 551000, med)
        self.assertEqual(drive_sum.stat(by["S1d4"], "iops")[2], 3)

    def test_dbbench_groups(self):
        import drive_sum
        by = drive_sum.groups(os.path.join(CL3, "cl3_db"), 18.0)
        med, rng, n = drive_sum.stat(by["dbbench_sq"], "a_b2b_ns")
        self.assertEqual(n, 3)
        self.assertTrue(127.0 < med < 129.0, med)

    def test_delta_rule(self):
        import drive_sum
        d = drive_sum.delta([10.0, 10.2, 10.1], [12.0, 12.1, 12.2])
        self.assertTrue(d["real"])
        self.assertAlmostEqual(d["delta"], 2.0, places=6)
        self.assertFalse(drive_sum.delta([10.0, 11.0, 10.5], [10.6, 11.4, 11.0])["real"])


if __name__ == "__main__":
    unittest.main()
