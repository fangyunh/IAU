import os, subprocess, sys, tempfile, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
TAB = os.path.normpath(os.path.join(HERE, "..", "perf", "lat_table.py"))
SUM = os.path.normpath(os.path.join(HERE, "..", "perf", "summarize.py"))
PCTS = (1, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 99)


def stage(name, vals):
    """The PERF fields perf.cpp prints for one stage from its per-IO cycles: nearest-rank percentiles, max, n, 32 quantiles."""
    v = sorted(vals)
    n = len(v)
    f = {f"{name}_n": n, **{f"{name}_p{x}": v[(x * n + 99) // 100 - 1] for x in PCTS}, f"{name}_max": v[-1]}
    f[f"{name}_q"] = ",".join(str(v[(2 * i + 1) * n // 64]) for i in range(32))
    return f


def lat(k, d, hold=0, stages=None, **kv):
    p = dict(kind="lat", var="read", f=300, k=k, d=d, hold_ns=hold, lat_ns=10000, sb_errors=0, busy0=0, lat_bad=0)
    if d:
        p.update(offered=k * d, delivered=min(k * d, 150.0))
    for s, vals in (stages or {}).items():
        p.update(stage(s, vals))
    p.update(kv, ok=kv.get("ok", 1))
    return "PERF " + " ".join(f"{k}={v}" for k, v in p.items()) + "\n"


CONST = {"s1": [5] * 64, "s2": [8] * 64, "s3": [6] * 64, "s4": [9] * 64}
# 100 IOs: s1 spread p99 - p1 = 2 (still constant), the others vary
SPREAD2 = {"s1": [5] * 50 + [7] * 50, "s2": [8] * 100, "s3": [6] * 100, "s4": [9] * 100}
LOADED = {"s1": list(range(10, 110)), "s2": [8] * 100, "s3": [6] * 99 + [40], "s4": [9 + (i % 4) for i in range(100)]}


class T(unittest.TestCase):
    def put(self, rel, text):
        path = os.path.join(self.d, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)

    def run_tab(self):
        return subprocess.run([sys.executable, "-I", TAB, self.d, "--out", self.h], capture_output=True, text=True)

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = self.tmp.name
        self.h = os.path.join(self.d, "out", "lat.h")
        self.put("lat/d1.log", "SB events checked: S1=1\n" + lat(1, 0, stages=CONST))
        self.put("lat/k2.log", lat(2, 15, stages=LOADED))
        self.put("lat/k1.log", lat(1, 15, stages=SPREAD2))
        self.put("lat/cap.log", lat(16, 32.2, stages=LOADED))           # 515 offered, 150 delivered: the cap shows
        self.put("lat/h128.log", lat(1, 15, hold=128, stages=LOADED))   # the table is HOLD 0: a HOLD 128 point stays out

    def tearDown(self):
        self.tmp.cleanup()

    def test_header(self):
        r = self.run_tab()
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        with open(self.h) as f:
            h = f.read()
        self.assertIn("struct iau2ts_lat_row {", h)
        self.assertIn("#define IAU2TS_LAT_NROWS 4", h)
        self.assertIn("#define IAU2TS_LAT_Q 32", h)
        self.assertIn("rank floor((2i + 1) n / 64)", h)            # the quantile definition is in the header comment
        self.assertIn("static const struct iau2ts_lat_row iau2ts_lat_rows[IAU2TS_LAT_NROWS]", h)
        # rows ordered by (k, d); fields k, d, constant, capped, n, then q[4][32]
        rows = [x.strip() for x in h.splitlines() if x.strip().startswith("{.k = ")]
        self.assertEqual([x.split(",")[0:2] for x in rows],
                         [["{.k = 1", " .d = 0"], ["{.k = 1", " .d = 15"], ["{.k = 2", " .d = 15"], ["{.k = 16", " .d = 32.2"]])
        self.assertIn("{.k = 1, .d = 0, .constant = 1, .capped = 0, .n = 64, .q = {{" + ", ".join(["5"] * 32) + "}, {"
                      + ", ".join(["8"] * 32) + "}, {" + ", ".join(["6"] * 32) + "}, {" + ", ".join(["9"] * 32) + "}}},", h)
        # quantile parse: s1 of the loaded row is 10..109, entry i = value at rank (2i + 1) * 100 // 64
        q1 = ", ".join(str(10 + (2 * i + 1) * 100 // 64) for i in range(32))
        self.assertIn("{.k = 2, .d = 15, .constant = 0, .capped = 0, .n = 100, .q = {{" + q1 + "}, {", h)
        self.assertIn("{.k = 1, .d = 15, .constant = 1, .capped = 0,", h)    # spread exactly 2: constant
        self.assertIn("{.k = 16, .d = 32.2, .constant = 0, .capped = 1,", h)
        self.assertTrue(h.rstrip().endswith("#endif"))
        self.assertIn("LAT TABLE rows=4 constant=2 capped=1", r.stdout)
        self.assertIn("| 1 | 0 (depth 1) | - | 64 | 5 / 5 / 5 | 8 / 8 / 8 | 6 / 6 / 6 | 9 / 9 / 9 | 28 | yes |", r.stdout)

    def test_failed_point_writes_nothing(self):
        self.put("lat/bad.log", lat(3, 15, stages=LOADED, sb_errors=1))
        r = self.run_tab()
        self.assertEqual(r.returncode, 1)
        self.assertFalse(os.path.exists(self.h))
        self.put("lat/bad.log", lat(3, 15, stages=LOADED, lat_bad=2))   # unmatched port events: the matcher failed
        self.assertEqual(self.run_tab().returncode, 1)
        self.assertFalse(os.path.exists(self.h))

    def test_short_quantile_list_fails(self):
        self.put("lat/bad.log", lat(3, 15, stages=LOADED).replace("s2_q=8,", "s2_q="))
        self.assertEqual(self.run_tab().returncode, 1)

    def test_summarize_lat_section(self):
        r = subprocess.run([sys.executable, "-I", SUM, self.d], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("## LAT stage cycles under load", r.stdout)
        self.assertIn("| 300 | 0 | 16 | 32.2 | 515.2 | 150.0 | capped | 100 |", r.stdout)


if __name__ == "__main__":
    unittest.main()
