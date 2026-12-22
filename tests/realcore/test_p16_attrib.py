"""P16: address shares of sampled misses (SYNTHETIC samples, not measurements)."""
import contextlib
import io
import os
import shutil
import stat
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "next"))
import p16_attrib as pa  # noqa: E402

LOG = ["junk", "P16_ADDR r_ring base=0x1000 bytes=256", "P16_ADDR chase base=0x8000 bytes=4096",
       "P16_ADDR r_ring base=0x2000 bytes=256"]
RET = "          mem_load_retired.%s_miss:upp:     %s               0"  # perf script -F event,addr,weight, as recorded
LAT = "cpu/mem-loads,ldlat=30,period=101/upp:     %s     %12d"
SCRIPT = [RET % ("l3", "1000"), RET % ("l3", "20ff"), RET % ("l3", "8040"), RET % ("l3", "f000"), RET % ("l2", "1010"),
          LAT % ("1000", 149), LAT % ("1000", 150), LAT % ("8040", 322), LAT % ("f000", 0)]


class Attrib(unittest.TestCase):
    def test_regions(self):
        self.assertEqual(pa.regions(LOG), [(0x1000, 0x1100, "r_ring"), (0x2000, 0x2100, "r_ring"), (0x8000, 0x9000, "chase")])

    def test_counts_and_shares(self):
        c = pa.count(SCRIPT, pa.regions(LOG))
        self.assertEqual(c["l3"], {"r_ring": 2, "chase": 1, "other": 1})
        self.assertEqual(c["l2"], {"r_ring": 1})
        self.assertEqual(pa.shares(c["l3"])["r_ring"], 0.5)
        self.assertAlmostEqual(pa.shares(c["l3"], exclude="chase")["r_ring"], 2 / 3)

    def test_latency_classes_from_the_weight(self):
        c = pa.count(SCRIPT, pa.regions(LOG))
        self.assertEqual(c["lat30"], {"r_ring": 2, "chase": 1, "other": 1})  # every latency sample, weight 0 too
        self.assertEqual(c["lat150"], {"r_ring": 1, "chase": 1})  # 150 is in, 149 is out

    def test_empty(self):
        self.assertEqual(pa.shares({}), {})


class Main(unittest.TestCase):
    """main() on a small campaign directory, with a stub perf that logs its arguments and prints SCRIPT."""

    def _camp(self, log):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d)
        logs = os.path.join(d, "run", "logs")
        os.makedirs(logs)
        with open(os.path.join(d, "points.csv"), "w") as f:
            f.write("point_id,arm,cell,run_id\npt7,IAUf,c1,3\n")
        with open(os.path.join(d, "ledger.csv"), "w") as f:
            f.write("point_id,status,run_dir\npt7,ok,%s\n" % os.path.join(d, "run"))
        with open(os.path.join(logs, "run_x_r3.log"), "w") as f:
            f.write("\n".join(log) + "\n")
        open(os.path.join(logs, "perfwin_x_r3.pebs.data"), "w").close()
        stub = os.path.join(d, "perfstub")
        with open(stub, "w") as f:
            f.write('#!/bin/sh\necho "$@" > %s/args\ncat <<"E"\n%s\nE\n' % (d, "\n".join(SCRIPT)))
        os.chmod(stub, os.stat(stub).st_mode | stat.S_IXUSR)
        old = pa.PERF
        pa.PERF = stub
        self.addCleanup(setattr, pa, "PERF", old)
        return d

    def _rows(self, log):
        d = self._camp(log)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            pa.main(d)
        self.assertIn("-F event,addr,weight", open(os.path.join(d, "args")).read())
        return out.getvalue().splitlines()

    def test_iau_log_writes_every_class(self):
        rows = self._rows(["P16_ADDR d_ring base=0x4000 bytes=64", "P16_ADDR r_ring base=0x1000 bytes=256"])
        self.assertEqual(rows[0], "arm,cell,event,region,samples,share,share_no_chase")
        self.assertEqual({r.split(",")[2] for r in rows[1:]}, {"l2", "l3", "lat30", "lat150"})
        self.assertIn("IAUf,c1,lat150,r_ring,1,0.5000,0.5000", rows)

    def test_native_log_passes(self):
        self.assertGreater(len(self._rows(["P16_ADDR sq base=0x1000 bytes=64", "P16_ADDR cq base=0x2000 bytes=64"])), 1)

    def test_log_without_queue_addresses_is_refused(self):
        for log in (["no addresses at all"], ["P16_ADDR chase base=0x8000 bytes=4096", "P16_ADDR req_pool base=0x1000 bytes=64"],
                    ["P16_ADDR d_ring base=0x1000 bytes=64"], ["P16_ADDR sq base=0x1000 bytes=64"],
                    ["P16_ADDR d_ring base=0x1000 bytes=64", "P16_ADDR cq base=0x2000 bytes=64"]):
            d = self._camp(log)
            out = io.StringIO()
            with self.assertRaises(SystemExit) as cm, contextlib.redirect_stdout(out):
                pa.main(d)
            self.assertIn("pt7", str(cm.exception.code), log)  # a message names the point: a non-zero exit, not rc 0
            self.assertNotIn("pt7", out.getvalue())
            self.assertFalse(os.path.exists(os.path.join(d, "args")), log)  # refused before perf script


if __name__ == "__main__":
    unittest.main()
