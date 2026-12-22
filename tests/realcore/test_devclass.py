import csv
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
NEXT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "next")
sys.path.insert(0, NEXT)
import devclass as dc  # noqa: E402

G5_ENV = "IAU_DEV_MODEL=ctrlr;IAU_DEV_CHANNELS=8;IAU_DEV_TMAX=308750;IAU_DEV_LMIN_NS=50000"
CELL_HDR = "cell_id,app_cpus,dev_cpus,qd,qpairs,controllers,compute,lat,placement,env,workload,rwmix,io_size,engine_cpus\n"
SUM_HDR = "arm,cell,n,ns_med,ns_min,ns_max,iops_med,cyc_med,ghz_med,mmio_med,p50_med,p99_med,busy_max,idle_med,idle_n,bound\n"


def row(name, cap, lmin, insts, status="validated"):
    return {"class": name, "cap_iops": str(cap), "lmin_ns": str(lmin), "insts": str(insts), "status": status,
            "source": "test"}


def write(d, name, text):
    p = os.path.join(d, name)
    with open(p, "w") as f:
        f.write(text)
    return p


class DevClassTest(unittest.TestCase):
    def setUp(self):
        self.cls = dc.load_classes()

    def test_table(self):
        self.assertEqual(sorted(self.cls), ["SW-G5", "SW-G5-L10", "SW-G5-L155", "SW-G5-N1", "SW-G5-N64",
                                            "SW-T10", "SW-T40"])

    def test_env_g5(self):
        self.assertEqual(self.cls["SW-G5"].env(), G5_ENV)

    def test_swarmio_delays(self):
        c = self.cls["SW-G5"]
        self.assertEqual((c.sched_ns, c.min_ns), (3238, 46762))
        self.assertEqual(self.cls["SW-G5-N1"].sched_ns, 404)
        self.assertEqual(self.cls["SW-G5-N64"].sched_ns, 25910)
        self.assertEqual(self.cls["SW-T10"].sched_ns, 800)
        self.assertEqual(self.cls["SW-T40"].sched_ns, 200)

    def test_tmax_rounding(self):
        c = self.cls["SW-G5-N64"]
        self.assertEqual((c.tmax, c.cap_eff), (38594, 2470016))

    def test_sched_above_lmin_refused(self):
        with self.assertRaises(ValueError):
            dc.DevClass(row("bad", 2470000, 10000, 64))

    def test_insts_range_refused(self):
        with self.assertRaises(ValueError):
            dc.DevClass(row("bad", 2470000, 50000, 65))

    def test_qd_rule(self):
        g5, t10 = self.cls["SW-G5"], self.cls["SW-T10"]
        self.assertEqual([g5.qd(fo, 14e6) for fo in (1, 2, 4, 5, 6, 8, 16, 32)],
                         [176, 176, 176, 176, 176, 128, 64, 32])
        self.assertEqual([t10.qd(fo, 14e6) for fo in (1, 2, 4)], [704, 496, 256])
        self.assertEqual(self.cls["SW-G5-L10"].qd(16, 14e6), 16)
        self.assertEqual(self.cls["SW-G5-L155"].qd(16, 14e6), 192)

    def test_lint(self):
        with tempfile.TemporaryDirectory() as d:
            cells = write(d, "c.csv", CELL_HDR
                          + "ok,0,2+3+4+5,176,1,1,0,1,same-socket,%s,randread,100,4096,6+7\n" % G5_ENV
                          + "drift,0,2+3+4+5,176,1,1,0,1,same-socket,%s,randread,100,4096,6+7\n"
                          % G5_ENV.replace("308750", "308751")
                          + "ovr,0,2+3+4+5,176,1,1,0,1,same-socket,%s;IAU_DEV_TMAX_C0=1,randread,100,4096,6+7\n"
                          % G5_ENV
                          + "badqd,0,2+3+4+5,100,1,1,0,1,same-socket,%s,randread,100,4096,6+7\n" % G5_ENV)
            mp = write(d, "m.csv", "cell,class,kind\nok,SW-G5,run\ndrift,SW-G5,run\novr,SW-G5,run\n"
                       "badqd,SW-G5,run\nproj,SW-T40,run\n")
            arms = write(d, "a.csv", "arm_id,variant,tgt_variant,mode,env,trace\nS1,nx-x,,0,,\n"
                         "S1t,nx-x,,0,IAU_DEV_TMAX=500000,\nS1f,nx-x,,0,IAU_DEV_FAULT_ERR_EVERY=1000,\n")
            errs = dc.lint(cells, mp, self.cls, arms, 14e6)
        text = "\n".join(errs)
        self.assertNotIn("ok:", text)
        self.assertIn("drift: IAU_DEV_TMAX=308751", text)
        self.assertIn("ovr: per-controller override IAU_DEV_TMAX_C0", text)
        self.assertIn("badqd: qd 100, the P6.0 rule gives 176", text)
        self.assertIn("proj: class SW-T40 is a projection", text)
        self.assertIn("arm S1t sets IAU_DEV_TMAX", text)
        self.assertNotIn("S1f", text)
        self.assertEqual(len(errs), 5)

    def test_calcheck(self):
        with tempfile.TemporaryDirectory() as d:
            summ = write(d, "s.csv", SUM_HDR
                         + "S1,cap_ok,3,1,1,1,2440000,,,,1,1,0.4,0,3,device\n"
                         + "I1,cap_ok,3,1,1,1,2460000,,,,1,1,0.4,0,3,device\n"
                         + "S1,cap_low,3,1,1,1,2300000,,,,1,1,0.4,0,3,device\n"
                         + "S1,lat_ok,3,1,1,1,19000,,,,52.1,60,0.1,0.9,3,latency\n"
                         + "S1,lat_bad,3,1,1,1,19000,,,,49.0,60,0.1,0.9,3,latency\n")
            mp = write(d, "m.csv", "cell,class,kind\ncap_ok,SW-G5,cap\ncap_low,SW-G5,cap\nlat_ok,SW-G5,lat\n"
                       "lat_bad,SW-G5,lat\nmissing,SW-G5,cap\n")
            res = dc.calcheck(summ, mp, self.cls)
        verdicts = {r[0]: r[3] for r in res}
        self.assertEqual(verdicts, {"cap_ok": "PASS", "cap_low": "FAIL", "lat_ok": "PASS", "lat_bad": "FAIL",
                                    "missing": "FAIL"})

    def test_cli_env(self):
        out = subprocess.run([sys.executable, "-I", os.path.join(NEXT, "devclass.py"), "env", "SW-G5"],
                             capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertEqual(out.stdout.strip(), G5_ENV)


if __name__ == "__main__":
    unittest.main()
