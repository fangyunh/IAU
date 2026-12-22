import csv
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(ROOT, "scripts", "realcore", "make_row.py")

PERF_LOG = """\
========================================================
                                                                           Latency(us)
Device Information                                                     :       IOPS      MiB/s    Average        min        max
VFIOUSER (/x/vfu0) NSID 1 from core  0:  500000.00    1953.12     255.00      10.00     900.00
VFIOUSER (/x/vfu0) NSID 1 from core  1:  480000.50    1875.00     260.00      11.00     950.00
========================================================
Total                                                                  :  980000.50    3828.12     257.50      10.00     950.00

Summary latency data for VFIOUSER (/x/vfu0) NSID 1 from core 0:
  1.00000% :    100.000us
 50.00000% :    250.000us
 99.00000% :    400.000us
 99.90000% :    500.000us
Summary latency data for VFIOUSER (/x/vfu0) NSID 1 from core 1:
 50.00000% :    270.000us
 99.00000% :    420.000us
 99.90000% :    480.000us
\tcompletion_calls:    1000
\tcompletions_per_poll_hist: 0:10 1:20
\tpcie_stats: polls=1000 completions=500000 sq_mmio=12500 cq_mmio=0
\tcompletion_calls:    2000
\tpcie_stats: polls=2000 completions=480000 sq_mmio=12000 cq_mmio=0
"""

CYCLE_CSV = """\
cid,qid,t_start,t_sqe_copy,t_doorbell,t_completion,t_end,t_poll_cycles,submit_ns,completion_ns,submit_preamble_ns,tracker_alloc_ns,addr_xlate_ns,cmd_construct_ns,fence_ns,doorbell_ns,cqe_detect_ns,tracker_lookup_ns,state_dealloc_ns,lib_preamble_ns,app_callback_ns
1,1,0,0,0,0,0,0,100,200,10,20,30,40,0,5,7,8,9,1,2
2,1,0,0,0,0,0,0,300,400,30,40,50,60,0,15,9,10,11,1,2
"""


class MakeRowTest(unittest.TestCase):
    def run_tool(self, tmp, with_cycle=True):
        log = os.path.join(tmp, "run.log")
        with open(log, "w") as fh:
            fh.write(PERF_LOG)
        args = [sys.executable, "-I", SCRIPT, "--perf-log", log,
                "--qd", "128", "--qpairs", "1", "--io-size", "4096", "--run-id", "2",
                "--duration", "10", "--trace", "/x/diskann_bigann_trace.bin",
                "--core-count", "2", "--core-mask", "0x3",
                "--out", os.path.join(tmp, "phase1_results.csv")]
        if with_cycle:
            cyc = os.path.join(tmp, "cycle.csv")
            with open(cyc, "w") as fh:
                fh.write(CYCLE_CSV)
            args += ["--cycle-csv", cyc]
        return subprocess.run(args, capture_output=True, text=True)

    def test_row_values(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = self.run_tool(tmp)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("iops=980000.5", r.stdout)
            with open(os.path.join(tmp, "phase1_results.csv"), newline="") as fh:
                rows = list(csv.DictReader(fh))
            self.assertEqual(len(rows), 1)
            row = rows[0]
            self.assertEqual(float(row["IOPS"]), 980000.5)
            self.assertEqual(float(row["p50_Latency"]), 260.0)
            self.assertEqual(float(row["p99_Latency"]), 420.0)
            self.assertEqual(float(row["p99.9_Latency"]), 500.0)
            self.assertEqual(int(row["Polls"]), 3000)
            self.assertEqual(int(row["Completions"]), 980000)
            self.assertAlmostEqual(float(row["MMIO_Writes_Per_IO"]), 24500 / 980000, places=8)
            self.assertEqual(float(row["Submit_Logic_ns"]), 200.0)
            self.assertEqual(float(row["Completion_Logic_ns"]), 300.0)
            self.assertEqual(row["Trace_Source"], "diskann_bigann_trace.bin")
            self.assertEqual(row["Core_Count"], "2")
            self.assertEqual(row["Completions_Per_Poll_Hist"], "0:10 1:20")

    def test_mmio_per_io_uses_pcie_stats_completions(self):
        # review V1-01: pcie_stats spans warmup + run, so divide by its own completions
        with tempfile.TemporaryDirectory() as tmp:
            log = os.path.join(tmp, "run.log")
            with open(log, "w") as fh:
                fh.write("Total : 40.00 1.0 100.0 1.0 200.0\n"
                         "\tpcie_stats: polls=5 completions=1000 sq_mmio=100 cq_mmio=25\n")
            r = subprocess.run([sys.executable, "-I", SCRIPT, "--perf-log", log,
                                "--qd", "1", "--qpairs", "1", "--io-size", "4096", "--run-id", "1",
                                "--duration", "20", "--trace", "t.bin", "--core-count", "1",
                                "--core-mask", "0x1", "--out", os.path.join(tmp, "o.csv")],
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("mmio_per_io=0.125", r.stdout)
            with open(os.path.join(tmp, "o.csv"), newline="") as fh:
                self.assertEqual(float(next(csv.DictReader(fh))["MMIO_Writes_Per_IO"]), 0.125)

    def test_header_written_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(self.run_tool(tmp).returncode, 0)
            self.assertEqual(self.run_tool(tmp, with_cycle=False).returncode, 0)
            with open(os.path.join(tmp, "phase1_results.csv")) as fh:
                lines = fh.read().splitlines()
            self.assertEqual(len(lines), 3)
            self.assertTrue(lines[0].startswith("QD,Qpairs,IO_Size,Run_ID,IOPS"))

    def test_missing_total_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = os.path.join(tmp, "run.log")
            with open(log, "w") as fh:
                fh.write("nothing here\n")
            r = subprocess.run([sys.executable, "-I", SCRIPT, "--perf-log", log,
                                "--qd", "1", "--qpairs", "1", "--io-size", "4096", "--run-id", "1",
                                "--duration", "1", "--trace", "t.bin", "--core-count", "1",
                                "--core-mask", "0x1", "--out", os.path.join(tmp, "o.csv")],
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 1)


if __name__ == "__main__":
    unittest.main()
