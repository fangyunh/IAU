import csv
import io
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(ROOT, "scripts", "realcore", "inv", "gen_inv_points.py")
ARMS = "arm_id,variant,tgt_variant,mode,env,trace\nA,inv-base,,0,SPDK_INV_SPIN_CYCLES=32,\nB,inv-base,lean,4,IAU_DEV_CHANNELS=32,none\n"
CELLS = ("cell_id,app_cpus,dev_cpus,qd,qpairs,controllers,compute,lat,placement,env\n"
         "c1,0,4,128,1,1,0,1,same-socket,IAU_DEV_CHANNELS=64\n"
         "c2,0,4+5,256,2,1,0,0,same-socket,\n")


def gen(arms=ARMS, cells=CELLS, *extra):
    with tempfile.TemporaryDirectory() as d:
        a, c = os.path.join(d, "a.csv"), os.path.join(d, "c.csv")
        open(a, "w").write(arms); open(c, "w").write(cells)
        return subprocess.run([sys.executable, "-I", SCRIPT, "--arms", a, "--cells", c, "--repeats", "3",
                               "--prefix", "t", *extra], capture_output=True, text=True)


class GenInvPointsTest(unittest.TestCase):
    def test_p16_knobs(self):
        ok = "arm_id,variant,tgt_variant,mode,env,trace\nA,inv-base,,%s,%s,\n"
        c6 = ("cell_id,app_cpus,dev_cpus,qd,qpairs,controllers,compute,lat,placement,env,engine_cpus\n"
              "c1,0,4,128,1,1,0,1,same-socket,,6+7\n")
        self.assertEqual(gen(ok % ("0", "SPDK_CHASE_KB=2048;SPDK_CHASE_PER_IO=4")).returncode, 0)
        self.assertEqual(gen(ok % ("6", "IAU_ENG_DESC_FLUSH=1;IAU_ENG_REC_FLUSH=1"), c6).returncode, 0)
        self.assertNotEqual(gen(ok % ("0", "IAU_ENG_REC_FLUSH=1")).returncode, 0)   # a flush knob on mode 0 would do nothing
        self.assertEqual(gen(ok % ("0", "IAU_DEV_CQE_FLUSH=1")).returncode, 0)

    def test_rows(self):
        r = gen()
        self.assertEqual(r.returncode, 0, r.stderr)
        rows = list(csv.DictReader(io.StringIO(r.stdout)))
        self.assertEqual(len(rows), 2 * 2 * 3)
        c1 = [x for x in rows if x["cell"] == "c1"]
        self.assertEqual([x["arm"] for x in c1], ["A", "B", "B", "A", "A", "B"])   # rotated per repeat
        a = [x for x in c1 if x["arm"] == "A"][0]
        self.assertEqual(a["env"], "IAU_DEV_CHANNELS=64;SPDK_INV_SPIN_CYCLES=32")
        self.assertEqual(a["tgt_variant"], "inv-base")
        b = [x for x in c1 if x["arm"] == "B"][0]
        self.assertEqual(b["env"], "IAU_DEV_CHANNELS=32")                          # arm overrides cell
        self.assertEqual((b["tgt_variant"], b["trace"], b["mode"]), ("lean", "none", "4"))
        self.assertEqual(a["tag"], "t_A_c1")
        self.assertEqual(len({x["point_id"] for x in rows}), 12)
        self.assertEqual({x["lat"] for x in rows if x["cell"] == "c2"}, {"0"})

    def test_bad_env(self):
        r = gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "PATH=/x"))
        self.assertNotEqual(r.returncode, 0)

    def test_perf_md_env_prefixes(self):
        ok = gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "SPDK_PERF_TRACE_FAST=1;SPDK_MD_TRACKERS=1"))
        self.assertEqual(ok.returncode, 0, ok.stderr)
        self.assertNotEqual(gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "FOO=1")).returncode, 0)

    def test_removed_perf_fault_knob(self):
        """P4.12b I1: SPDK_PERF_FAULT_RAW_INVAL_EVERY was removed from perf; the generator refuses it, other fault
        knobs still pass."""
        bad = gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "SPDK_PERF_FAULT=1;SPDK_PERF_FAULT_RAW_INVAL_EVERY=50"))
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn("RAW_INVAL_EVERY was removed", bad.stderr)
        ok = gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "SPDK_PERF_FAULT=1;SPDK_PERF_FAULT_ABORT_EVERY=97"))
        self.assertEqual(ok.returncode, 0, ok.stderr)

    def test_bad_mode(self):
        self.assertNotEqual(gen(ARMS.replace(",inv-base,,0,", ",inv-base,,3,")).returncode, 0)

    def test_comma_in_env(self):
        self.assertNotEqual(gen(ARMS.replace("IAU_DEV_CHANNELS=32", '"IAU_DEV_CHANNELS=3,2"')).returncode, 0)

    def test_comma_cpu_list(self):
        self.assertNotEqual(gen(cells=CELLS.replace("4+5", '"4,5"')).returncode, 0)

    def test_zero_repeats(self):
        with tempfile.TemporaryDirectory() as d:
            a, c = os.path.join(d, "a.csv"), os.path.join(d, "c.csv")
            with open(a, "w") as f: f.write(ARMS)
            with open(c, "w") as f: f.write(CELLS)
            r = subprocess.run([sys.executable, "-I", SCRIPT, "--arms", a, "--cells", c, "--repeats", "0",
                                "--prefix", "t"], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)

    def test_stride_rotation(self):
        arms = "arm_id,variant,tgt_variant,mode,env,trace\n" + "".join(
            "a%d,inv-base,,0,,\n" % i for i in range(12))
        r = gen(arms=arms)
        self.assertEqual(r.returncode, 0, r.stderr)
        rows = [x for x in csv.DictReader(io.StringIO(r.stdout)) if x["cell"] == "c1"]
        self.assertEqual([rows[i * 12]["arm"] for i in range(3)], ["a0", "a4", "a8"])

    def test_workload_defaults(self):
        r = gen()
        self.assertEqual(r.returncode, 0, r.stderr)
        rows = list(csv.DictReader(io.StringIO(r.stdout)))
        self.assertEqual({(x["workload"], x["rwmix"], x["io_size"]) for x in rows}, {("randread", "100", "4096")})

    def test_workload_columns(self):
        cells = ("cell_id,app_cpus,dev_cpus,qd,qpairs,controllers,compute,lat,placement,env,workload,rwmix,io_size\n"
                 "w,0,4,128,1,1,0,1,same-socket,,randrw,70,16384\n")
        arms = "arm_id,variant,tgt_variant,mode,env,trace\nA,nx-p1,,0,,none\n"
        r = gen(arms, cells)
        self.assertEqual(r.returncode, 0, r.stderr)
        row = list(csv.DictReader(io.StringIO(r.stdout)))[0]
        self.assertEqual((row["workload"], row["rwmix"], row["io_size"]), ("randrw", "70", "16384"))

    HDR = "cell_id,app_cpus,dev_cpus,qd,qpairs,controllers,compute,lat,placement,env,workload,rwmix,io_size\n"
    NONE_ARM = "arm_id,variant,tgt_variant,mode,env,trace\nA,nx-p1,,0,,none\n"
    TRACE_ARM = "arm_id,variant,tgt_variant,mode,env,trace\nA,nx-p1,,0,,\n"   # default trace = BigANN

    ENG_HDR = HDR.rstrip("\n") + ",engine_cpus\n"
    def test_expect_retries_key_accepted(self):
        r = gen(ARMS, CELLS.replace("IAU_DEV_CHANNELS=64", "SPDK_INV_EXPECT_RETRIES=1"))
        self.assertEqual(r.returncode, 0, r.stderr)
        c1 = [x for x in csv.DictReader(io.StringIO(r.stdout)) if x["cell"] == "c1" and x["arm"] == "A"]
        self.assertIn("SPDK_INV_EXPECT_RETRIES=1", c1[0]["env"].split(";"))

    ENG_ARM = "arm_id,variant,tgt_variant,mode,env,trace\nE,nx-p3a,,5,,none\n"
    ROW = "a,0,4+5,128,2,1,0,1,same-socket,,randread,100,4096,"

    def test_engine_cpus_column(self):
        r = gen(self.ENG_ARM, self.ENG_HDR + self.ROW + "6+7\n")
        self.assertEqual(r.returncode, 0, r.stderr)
        row = list(csv.DictReader(io.StringIO(r.stdout)))[0]
        self.assertEqual((row["mode"], row["engine_cpus"]), ("5", "6+7"))

    def test_engine_cpus_default_empty(self):
        r = gen()
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual({x["engine_cpus"] for x in csv.DictReader(io.StringIO(r.stdout))}, {""})

    def test_engine_mode_rules(self):
        for tail, msg in (("\n", "needs an engine_cpus"), ("5+6\n", "overlap"), ("0\n", "overlap"),
                          ("6x\n", "bad engine_cpus")):
            r = gen(self.ENG_ARM, self.ENG_HDR + self.ROW + tail)
            self.assertNotEqual(r.returncode, 0, tail)
            self.assertIn(msg, r.stderr, tail)

    def test_engine_cpus_with_mode0_arm(self):
        arms = "arm_id,variant,tgt_variant,mode,env,trace\nS,nx-p3a,,0,,none\n"
        r = gen(arms, self.ENG_HDR + self.ROW + "6+7\n")
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_arm_engine_cpus_overrides_cell(self):
        """Task 14d step 2: an optional arm engine_cpus column (2-role and 3-role arms interleaved in one cell); empty
        takes the cell's; the overlap rule applies to the arm's list; mode 0 arms keep the cell's (ignored there)."""
        arms = ("arm_id,variant,tgt_variant,mode,env,trace,engine_cpus\nS,nx-p3a,,0,,none,\nT2,nx-p3a,,7,,none,\n"
                "T3,nx-p3a,,7,,none,6+7+1\n")
        r = gen(arms, self.ENG_HDR + self.ROW + "6+7\n")
        self.assertEqual(r.returncode, 0, r.stderr)
        got = {x["arm"]: x["engine_cpus"] for x in csv.DictReader(io.StringIO(r.stdout))}
        self.assertEqual(got, {"S": "6+7", "T2": "6+7", "T3": "6+7+1"})
        r = gen(arms.replace("6+7+1", "6+7+4"), self.ENG_HDR + self.ROW + "6+7\n")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("overlap", r.stderr)

    TILE_ARM = "arm_id,variant,tgt_variant,mode,env,trace\nV,nx-p4a,,6,%s,none\n"

    def test_mode6_needs_engine_cpus(self):
        """IAU-next P4.6: mode 6 (target mode 5 + host SPDK_IAU_TILE=1) is accepted and, as mode 5, needs engine_cpus."""
        r = gen(self.TILE_ARM % "", self.ENG_HDR + self.ROW + "6+7\n")
        self.assertEqual(r.returncode, 0, r.stderr)
        row = list(csv.DictReader(io.StringIO(r.stdout)))[0]
        self.assertEqual((row["mode"], row["engine_cpus"]), ("6", "6+7"))
        r = gen(self.TILE_ARM % "", self.ENG_HDR + self.ROW + "\n")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("mode 6 (IAU tile host on the IAU engine) needs an engine_cpus", r.stderr)
        self.assertNotEqual(gen(ARMS.replace(",inv-base,,0,", ",inv-base,,7,")).returncode, 0)

    def test_tile_env_names(self):
        """The v6 host knobs are allowed by exact name, IAU_ENG_FAULT_* by prefix (IAU_DEV_FAULT_* stays allowed via
        IAU_DEV_); SPDK_IAU_TILE and SPDK_IAU_ENGINE are refused (the mode sets them), as is any other SPDK_IAU_ name."""
        for e in ("SPDK_IAU_GROUP=1", "SPDK_IAU_FAST=1", "SPDK_IAU_RINGS=2", "SPDK_IAU_RING_ENTRIES=4096",
                  "SPDK_IAU_DESC_STRIDE=48", "SPDK_IAU_RCONS=1", "IAU_ENG_FAULT_ERR_EVERY=100",
                  "IAU_ENG_FAULT_ERR_SC=4", "IAU_DEV_FAULT_ERR_EVERY_C0=50"):
            r = gen(self.TILE_ARM % e, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertEqual(r.returncode, 0, (e, r.stderr))
            self.assertIn(e, list(csv.DictReader(io.StringIO(r.stdout)))[0]["env"].split(";"))
        for e in ("SPDK_IAU_TILE=1", "SPDK_IAU_ENGINE=1"):
            r = gen(self.TILE_ARM % e, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertNotEqual(r.returncode, 0, e)
            self.assertIn("is set by the mode", r.stderr)
        for e in ("SPDK_IAU_RINGSX=2", "SPDK_IAU_OTHER=1", "IAU_ENG_X=1"):
            r = gen(self.TILE_ARM % e, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertNotEqual(r.returncode, 0, e)
            self.assertIn("bad env entry", r.stderr)

    def test_tile_group_arm(self):
        """P4.8b: a mode 6 group-ring arm (SPDK_IAU_GROUP=1 + perf's SPDK_PERF_WORKER_GROUP=1 + SPDK_IAU_RINGS=2) on a
        2 controllers x 2 qpairs cell generates, with the knobs in every point's env column (sorted, arm or cell
        env); the same knobs on a mode 5 arm are refused (SPDK_PERF_WORKER_GROUP alone is a perf knob of any mode)."""
        grp = "SPDK_IAU_GROUP=1;SPDK_PERF_WORKER_GROUP=1;SPDK_IAU_RINGS=2"
        row = "g,0,4+5,128,2,2,0,1,same-socket,%s,randread,100,4096,6+7\n"
        for arm_env, cell_env in ((grp, ""), ("SPDK_IAU_GROUP=1;SPDK_IAU_RINGS=2", "SPDK_PERF_WORKER_GROUP=1")):
            r = gen(self.TILE_ARM % arm_env, self.ENG_HDR + row % cell_env)
            self.assertEqual(r.returncode, 0, r.stderr)
            rows = list(csv.DictReader(io.StringIO(r.stdout)))
            self.assertEqual(len(rows), 3)
            self.assertEqual({(x["mode"], x["env"], x["controllers"], x["qpairs"], x["engine_cpus"]) for x in rows},
                             {("6", "SPDK_IAU_GROUP=1;SPDK_IAU_RINGS=2;SPDK_PERF_WORKER_GROUP=1", "2", "2", "6+7")})
        r = gen("arm_id,variant,tgt_variant,mode,env,trace\nX,nx-p4a,,5,%s,none\n" % grp, self.ENG_HDR + row % "")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("v6 knob SPDK_IAU_GROUP on a mode 5 point", r.stderr)
        r = gen("arm_id,variant,tgt_variant,mode,env,trace\nX,nx-p4a,,5,SPDK_PERF_WORKER_GROUP=1,none\n",
                self.ENG_HDR + row % "")
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_tile_db_batch_knob(self):
        """P4.8e: SPDK_IAU_DB_BATCH (the group pass's doorbell policy) is a mode 6 knob: kept in a mode 6 group arm's env
        column, refused on modes 0, 4 and 5 (TILE_ONLY, as check_l TILE_ONLY_KNOBS and lib.sh rc_export_inv_env)."""
        e = "SPDK_IAU_GROUP=1;SPDK_IAU_DB_BATCH=16;SPDK_PERF_WORKER_GROUP=1"
        r = gen(self.TILE_ARM % e, self.ENG_HDR + self.ROW + "6+7\n")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual({x["env"] for x in csv.DictReader(io.StringIO(r.stdout))},
                         {"SPDK_IAU_DB_BATCH=16;SPDK_IAU_GROUP=1;SPDK_PERF_WORKER_GROUP=1"})
        for mode in ("0", "4", "5"):
            arm = "arm_id,variant,tgt_variant,mode,env,trace\nX,nx-p4a,,%s,SPDK_IAU_DB_BATCH=16,none\n" % mode
            r = gen(arm, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertNotEqual(r.returncode, 0, mode)
            self.assertIn("v6 knob SPDK_IAU_DB_BATCH on a mode %s point" % mode, r.stderr)

    def test_tile_db_batch_needs_group(self):
        """P4.8e: a non-zero SPDK_IAU_DB_BATCH on a mode 6 arm without SPDK_IAU_GROUP=1 is refused (the host library
        would abort the point); 0 is allowed without the group (a no-op, decision m3); with the group from the arm or
        the cell env any value passes."""
        for e in ("SPDK_IAU_DB_BATCH=16", "SPDK_IAU_DB_BATCH=16;SPDK_IAU_GROUP=0", "SPDK_IAU_DB_BATCH=x"):
            r = gen(self.TILE_ARM % e, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertNotEqual(r.returncode, 0, e)
            self.assertIn("SPDK_IAU_DB_BATCH=%s needs SPDK_IAU_GROUP=1" % e.split(";")[0].split("=")[1], r.stderr)
            self.assertIn("only 0 is allowed without the group", r.stderr)
        for e in ("SPDK_IAU_DB_BATCH=0", "SPDK_IAU_DB_BATCH=00", "SPDK_IAU_DB_BATCH=16;SPDK_IAU_GROUP=1"):
            r = gen(self.TILE_ARM % e, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertEqual(r.returncode, 0, (e, r.stderr))
        r = gen(self.TILE_ARM % "SPDK_IAU_DB_BATCH=16",
                self.ENG_HDR + self.ROW.replace("same-socket,,", "same-socket,SPDK_IAU_GROUP=1,") + "6+7\n")
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_tile_knobs_only_on_mode6(self):
        """I1: the v6 host knobs are refused on modes 0/4/5 (a mistyped I1v6n48 mode must not run I1), from the arm
        env or the cell env; SPDK_IAU_S2 is a mode 0 knob only (refused on 4, 5 and 6)."""
        for mode in ("0", "4", "5"):
            for e in ("SPDK_IAU_GROUP=1", "SPDK_IAU_FAST=1", "SPDK_IAU_RINGS=2", "SPDK_IAU_RING_ENTRIES=4096",
                      "SPDK_IAU_DESC_STRIDE=48", "SPDK_IAU_RCONS=1"):
                arm = "arm_id,variant,tgt_variant,mode,env,trace\nX,nx-p4a,,%s,%s,none\n" % (mode, e)
                r = gen(arm, self.ENG_HDR + self.ROW + "6+7\n")
                self.assertNotEqual(r.returncode, 0, (mode, e))
                self.assertIn("v6 knob %s on a mode %s point" % (e.split("=")[0], mode), r.stderr)
        arm = "arm_id,variant,tgt_variant,mode,env,trace\nX,nx-p4a,,4,,none\n"
        r = gen(arm, self.ENG_HDR + self.ROW.replace("same-socket,,", "same-socket,SPDK_IAU_DESC_STRIDE=48,") + "6+7\n")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("v6 knob SPDK_IAU_DESC_STRIDE on a mode 4 point", r.stderr)
        for mode, ok in (("0", True), ("4", False), ("5", False), ("6", False)):
            arm = "arm_id,variant,tgt_variant,mode,env,trace\nX,nx-p4a,,%s,SPDK_IAU_S2=1,none\n" % mode
            r = gen(arm, self.ENG_HDR + self.ROW + "6+7\n")
            self.assertEqual(r.returncode == 0, ok, (mode, r.stderr))
            if not ok:
                self.assertIn("SPDK_IAU_S2 on a mode %s point (S2 is mode 0 only)" % mode, r.stderr)

    def test_workload_rejects_trace_and_bad_values(self):
        cases = ((self.TRACE_ARM, "randwrite,100,4096", "set trace=none"),
                 (self.TRACE_ARM, "randread,100,8192", "set trace=none"),
                 (self.NONE_ARM, "seqread,100,4096", "workload must be one of"),
                 (self.NONE_ARM, "randrw,101,4096", "rwmix must be an integer 0-100"),
                 (self.NONE_ARM, "randrw,abc,4096", "rwmix must be an integer 0-100"),
                 (self.NONE_ARM, "randread,50,4096", "rwmix must be 100 unless"),
                 (self.NONE_ARM, "randread,100,1000", "io_size must be a multiple of 512"),
                 (self.NONE_ARM, "randread,100,0", "io_size must be a multiple of 512"),
                 (self.NONE_ARM, "randread,100,1049088", "io_size must be a multiple of 512"))
        for arms, tail, msg in cases:
            r = gen(arms, self.HDR + "w,0,4,128,1,1,0,1,same-socket,," + tail + "\n")
            self.assertNotEqual(r.returncode, 0, tail)
            self.assertIn(msg, r.stderr, tail)

    def test_workload_boundaries_accepted(self):
        for tail in ("randrw,0,512", "randrw,100,1048576", "randwrite,100,4096"):
            r = gen(self.NONE_ARM, self.HDR + "w,0,4,128,1,1,0,1,same-socket,," + tail + "\n")
            self.assertEqual(r.returncode, 0, r.stderr)


    def test_mem_knobs(self):
        """CL5: the memory mode as an arm env entry: RC_HUGE 0|1 and RC_PERF_EXTRA empty|-g only."""
        ok = gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "SPDK_INV_SPIN_CYCLES=32;RC_HUGE=1;RC_PERF_EXTRA=-g"))
        self.assertEqual(ok.returncode, 0, ok.stderr)
        ok = gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", "SPDK_INV_SPIN_CYCLES=32;RC_PERF_EXTRA=-O 4096"))   # Task 16a: scattered buffers
        self.assertEqual(ok.returncode, 0, ok.stderr)
        for bad in ("RC_HUGE=2", "RC_PERF_EXTRA=-x", "RC_TGT_EXTRA=-g"):
            self.assertNotEqual(gen(ARMS.replace("SPDK_INV_SPIN_CYCLES=32", bad)).returncode, 0, bad)

if __name__ == "__main__":
    unittest.main()
