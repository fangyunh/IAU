import csv
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(ROOT, "scripts", "realcore", "summarize.py")
POINTS = ("point_id,tag,variant,mode,app_cpus,dev_cpus,qd,qpairs,bdev,lat_us,placement,compute,run_id,warmup,time\n"
          "p0,t,lean,0,0,4-5,128,1,null,1,same-socket,0,1,5,20\n"
          "p1,t,lean,0,0,4-5,128,1,null,1,same-socket,0,2,5,20\n"
          "p2,t,lean,0,0,4-5,128,1,null,1,same-socket,0,3,5,20\n"
          "p3,t,lean,4,0-1,4-7,128,1,null,1,same-socket,0,1,5,20\n"
          "p4,t,lean,4,0-1,4-7,128,1,null,1,same-socket,0,2,5,20\n")
LEDGER = ("point_id,status,iops,busy_max,p50_us,p99_us,mmio_per_io,run_dir,finished_at\n"
          "p0,ok,1000000,0.5,100,200,0.01,d,x\n"
          "p1,ok,1100000,0.6,100,200,0.01,d,x\n"
          "p2,ok,900000,0.4,100,200,0.01,d,x\n"
          "p3,ok,2500000,0.3,100,200,0.0,d,x\n"
          "p4,fail_rc1,,,,,,,x\n")


class SummarizeTest(unittest.TestCase):
    def test_cells(self):
        with tempfile.TemporaryDirectory() as tmp:
            open(os.path.join(tmp, "points.csv"), "w").write(POINTS)
            open(os.path.join(tmp, "ledger.csv"), "w").write(LEDGER)
            out = os.path.join(tmp, "cells.csv")
            r = subprocess.run([sys.executable, "-I", SCRIPT, tmp, "--out", out], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            rows = {(c["mode"], c["app_cpus"]): c for c in csv.DictReader(open(out))}
            b = rows[("0", "0")]
            self.assertEqual(int(b["n"]), 3)
            self.assertEqual(float(b["iops_med"]), 1000000.0)
            self.assertEqual(float(b["iops_q1"]), 950000.0)
            self.assertEqual(float(b["iops_q3"]), 1050000.0)
            self.assertEqual(float(b["busy_max"]), 0.6)
            self.assertAlmostEqual(float(b["ns_per_io"]), 1000.0)
            self.assertAlmostEqual(float(b["ns_per_io_corr"]), 1001.5)
            m = rows[("4", "0-1")]
            self.assertEqual(int(m["n"]), 1)
            self.assertEqual(int(m["app_cores"]), 2)
            self.assertAlmostEqual(float(m["ns_per_io"]), 800.0)
            self.assertIn("failed_points=1", r.stdout)

    def _run(self, points, ledger):
        with tempfile.TemporaryDirectory() as tmp:
            open(os.path.join(tmp, "points.csv"), "w").write(points)
            open(os.path.join(tmp, "ledger.csv"), "w").write(ledger)
            out = os.path.join(tmp, "cells.csv")
            r = subprocess.run([sys.executable, "-I", SCRIPT, tmp, "--out", out], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            return list(csv.DictReader(open(out)))

    def test_lat_splits_cells(self):
        hdr = ("point_id,tag,variant,mode,app_cpus,dev_cpus,qd,qpairs,bdev,lat_us,placement,compute,run_id,warmup,time,lat\n")
        pts = hdr + "".join("p%d,t,lean,0,0,4-5,128,1,null,1,same-socket,0,%d,5,20,%d\n" % (i, i, 1 if i < 3 else 0)
                            for i in range(5))
        led = ("point_id,status,iops,busy_max,p50_us,p99_us,mmio_per_io,run_dir,finished_at\n"
               + "".join("p%d,ok,%d,0.5,100,200,0.01,d,x\n" % (i, 1000000 + i) for i in range(5)))
        rows = {c["lat"]: c for c in self._run(pts, led)}
        self.assertEqual(set(rows), {"0", "1"})
        self.assertEqual(int(rows["1"]["n"]), 3)
        self.assertEqual(int(rows["0"]["n"]), 2)

    def test_missing_lat_column_defaults_to_one(self):
        rows = self._run(POINTS, LEDGER)
        self.assertTrue(rows)
        self.assertTrue(all(c["lat"] == "1" for c in rows))
        self.assertEqual(rows[-1]["lat"], "1")
        self.assertEqual(list(rows[0])[8:10], ["bdev", "lat"])


if __name__ == "__main__":
    unittest.main()
