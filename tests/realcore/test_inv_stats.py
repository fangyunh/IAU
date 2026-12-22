import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "inv"))
import invstats as st  # noqa: E402


class StatsTest(unittest.TestCase):
    def test_effect_real(self):
        e = st.effect([110.0, 111.0, 112.0], [98.0, 98.5, 99.0])
        self.assertAlmostEqual(e["delta"], -12.5)
        self.assertAlmostEqual(e["spread"], 2.0)
        self.assertTrue(e["real"])

    def test_effect_noise(self):
        e = st.effect([110.0, 111.0, 114.0], [109.0, 112.0, 113.0])
        self.assertFalse(e["real"])            # |1.0| <= max(1, 2*4)

    def test_effect_floor(self):
        self.assertFalse(st.effect([100.0, 100.1], [100.9, 101.0])["real"])   # 0.9 ns < 1 ns floor

    def test_headroom_and_verdict(self):
        self.assertAlmostEqual(st.headroom([8e6, 8e6], [8.8e6, 8.8e6]), 0.1)
        self.assertEqual(st.verdict(0.10, 1.0), "device-limited")
        self.assertEqual(st.verdict(0.002, 0.95), "cpu-bound")
        self.assertEqual(st.verdict(-0.004, 1.12), "cpu-bound")
        self.assertEqual(st.verdict(0.002, 0.5), "inconclusive")

    def test_slope(self):
        # 32 injected cycles at 3.2 GHz = 10 ns; measured +10 ns -> slope 1
        self.assertAlmostEqual(st.slope([100.0, 100.0], [110.0, 110.0], 32.0, 3.2), 1.0)

    def test_slope_fit(self):
        self.assertAlmostEqual(st.slope_fit([10, 20, 40], [15.0, 25.0, 45.0]), 1.0)
        self.assertAlmostEqual(st.slope_fit([10, 20, 40], [105.0, 110.0, 120.0]), 0.5)

    def test_per_sq_util(self):
        self.assertAlmostEqual(st.per_sq_util(6.54e6, 1, 1), 6.54e6 / 8e6)


class BootstrapTest(unittest.TestCase):
    def test_ci_contains_true_difference_and_is_deterministic(self):
        base = [100.0, 101.0, 99.0, 100.5, 99.5]
        test = [90.0, 91.0, 89.0, 90.5, 89.5]
        lo, hi = st.bootstrap_ci(base, test, n_boot=2000, seed=7)
        self.assertLessEqual(lo, -10.0)
        self.assertGreaterEqual(hi, -10.0)
        self.assertLess(lo, hi)
        self.assertEqual((lo, hi), st.bootstrap_ci(base, test, n_boot=2000, seed=7))

    def test_ci_spans_zero_for_identical_arms(self):
        v = [100.0, 102.0, 98.0, 101.0, 99.0]
        lo, hi = st.bootstrap_ci(v, list(v), n_boot=2000, seed=1)
        self.assertLessEqual(lo, 0.0)
        self.assertGreaterEqual(hi, 0.0)

    def test_empty_arm_rejected(self):
        with self.assertRaises(ValueError):
            st.bootstrap_ci([], [1.0])


if __name__ == "__main__":
    unittest.main()
