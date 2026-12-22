"""cl_node.sh pin / unpin on a fake sysfs tree (no root): one clock on every CPU, turbo off at or below base, uncore min = max,
unpin restores; pinchk prints one GHz line per CPU and a verdict (real perf, skipped without it)."""
import glob
import os
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CL = os.path.join(ROOT, "scripts/realcore/next/node/cl_node.sh")
PERF = os.environ.get("RC_PERF_TOOL") or max(glob.glob("/usr/lib/linux-tools-*/perf") or [""])   # newest installed linux-tools perf


def put(p, v):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w") as f:
        f.write("%s\n" % v)


def get(p):
    with open(p) as f:
        return f.read().strip()


class Pin(unittest.TestCase):
    def setUp(self):
        self.t = tempfile.TemporaryDirectory()
        self.P = os.path.join(self.t.name, "cpu")
        self.H = os.path.join(self.t.name, "home")
        put(os.path.join(self.P, "intel_pstate/no_turbo"), 0)
        for c in range(4):
            d = os.path.join(self.P, "cpu%d/cpufreq" % c)
            put(d + "/base_frequency", 2100000)
            put(d + "/scaling_governor", "powersave")
            put(d + "/scaling_min_freq", 800000)
            put(d + "/scaling_max_freq", 3700000)
        self.U = os.path.join(self.P, "intel_uncore_frequency/package_00_die_00")
        put(self.U + "/max_freq_khz", 2500000)
        put(self.U + "/min_freq_khz", 800000)
        put(self.U + "/initial_min_freq_khz", 800000)

    def tearDown(self):
        self.t.cleanup()

    def cl(self, *a):
        env = dict(os.environ, CL_SYSFS=self.P, CL_SUDO="", HOME=self.H)
        r = subprocess.run(["bash", CL] + list(a), env=env, capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        return r.stdout

    def f(self, name):
        return [get(os.path.join(self.P, "cpu%d/cpufreq/%s" % (c, name))) for c in range(4)]

    def test_pin_base_above_unpin(self):
        out = self.cl("pin", "base")
        self.assertIn("PIN_DONE khz=2100000 no_turbo=1 governor=performance min=2100000 max=2100000", out)
        self.assertEqual(get(self.U + "/min_freq_khz"), "2500000")
        out = self.cl("pin", "2700000")
        self.assertIn("PIN_DONE khz=2700000 no_turbo=0 governor=performance min=2700000 max=2700000", out)
        out = self.cl("unpin")
        self.assertIn("UNPIN_DONE no_turbo=0 governor=powersave min=800000 max=3700000", out)
        self.assertEqual(self.f("scaling_max_freq"), ["3700000"] * 4)
        self.assertEqual(get(self.U + "/min_freq_khz"), "800000")
        self.assertFalse(os.path.exists(os.path.join(self.H, "cl_node/pstate_before.txt")))

    def test_no_uncore_sysfs(self):
        os.rename(os.path.join(self.P, "intel_uncore_frequency"), os.path.join(self.t.name, "gone"))
        self.assertIn("UNCORE not pinned", self.cl("pin", "base"))

    @unittest.skipUnless(os.access(PERF, os.X_OK), "no perf")
    def test_pinchk_lines_and_verdict(self):
        r = subprocess.run(["bash", CL, "pinchk", "9-10", "1000000000"], env=dict(os.environ, RC_PERF_TOOL=PERF),
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        L = r.stdout.splitlines()
        g = {l.split()[0]: float(l.split()[1]) for l in L if l[:1].isdigit()}
        self.assertEqual(sorted(g), ["10", "9"])
        self.assertTrue(all(0.5 < x < 6 for x in g.values()), g)
        self.assertTrue(L[-1].startswith("PINCHK FAIL"), L[-1])   # 1 THz is never met


if __name__ == "__main__":
    unittest.main()
