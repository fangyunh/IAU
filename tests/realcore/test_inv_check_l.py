import csv
import io
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "inv", "check_l.py")
PCOLS = "point_id,tag,variant,mode,app_cpus,dev_cpus,qd,qpairs,bdev,lat_us,placement,compute,run_id,warmup,time,lat,env,controllers,tgt_variant,trace,arm,cell,workload,rwmix,io_size,engine_cpus"
LCOLS = "point_id,status,iops,busy_max,p50_us,p99_us,mmio_per_io,run_dir,finished_at,cycles_per_io,ghz"

CLEAN = "Starting\nTotal   : 1000 IOPS\n"


def thin(q, n=2, destroy=None):
    s = ""
    for i in range(1, q + 1):
        s += "INV_THIN qid=%d path=I-thin cids=896\n" % i
    for i in range(1, (q if destroy is None else destroy) + 1):
        s += "INV_THIN qid=%d all 896 cids returned at destroy\n" % i
    return s


def rec(q, b=16, destroy=None, cids=896):
    s = ""
    for i in range(1, q + 1):
        s += "INV_REC qid=%d bytes=%d per_line=%d inv_flags=0x08\n" % (i, b, 64 // b)
    for i in range(1, (q if destroy is None else destroy) + 1):
        s += "INV_REC qid=%d all %d cids returned at destroy (bytes=%d cb_fn=0x55d0c0ffee00)\n" % (i, cids, b)
    return s


def tgt_rec(env, b):
    return "[notice] IAU mode=4\nINV_REC target: env=%s bytes=%d per_line=%d\n" % (env, b, 64 // b)


def fam_lines(fam, q, tail_c, tail_d, destroy=None):
    s = ""
    for i in range(1, q + 1):
        s += "%s qid=%d %s\n" % (fam, i, tail_c)
    for i in range(1, (q if destroy is None else destroy) + 1):
        s += "%s qid=%d all 896 cids returned at destroy (%s)\n" % (fam, i, tail_d)
    return s


def desc(q, b=40, destroy=None):
    return fam_lines("INV_DESC", q, "bytes=%d per_line=%d" % (b, 64 // b), "bytes=%d" % b, destroy)


def addr(q, m="va", destroy=None):
    return fam_lines("INV_ADDR", q, "mode=%s" % m, "mode=%s" % m, destroy)


def spin(q, ns, cy, db=100, destroy=None):
    return fam_lines("INV_DBSPIN", q, "ns=%d cycles=%d" % (ns, cy), "doorbells=%d" % db, destroy)


def r32x(flags):
    return rec(1, 32) + "INV_FLAGS qid=1 flags=0x%02x\n" % flags


def fixture_flags(env, mode):
    """Independent, fixture-only inv_flags (OR of the single-lever bits); the checker computes its own."""
    e = dict(kv.split("=", 1) for kv in env.split(";") if "=" in kv)
    f = 0
    if e.get("SPDK_INV_THIN") == "1":
        return 0x02 if mode == 0 else 0x06 if mode == 4 else 0
    if mode != 4:
        return 0
    f |= 0x01 if e.get("SPDK_INV_TRFREE") == "1" else 0
    f |= {"16": 0x08, "32": 0x20, "64": 0x10}.get(e.get("IAU_INV_REC_BYTES", ""), 0)
    f |= 0x40 if e.get("IAU_INV_DESC_BYTES") in ("32", "40", "64") else 0
    f |= 0x80 if e.get("SPDK_INV_ADDR") in ("va", "vtophys") else 0
    return f


def md_lines(n, forced=False, fast=880):
    """F3 construct evidence of the spdk/ host library: one line per Mode D IO qpair."""
    if forced:
        return "".join("MD_TRACKERS qid=%d\n" % i for i in range(1, n + 1))
    return "".join("MD_TRFREE qid=%d fast_cids=%d\n" % (i, fast) for i in range(1, n + 1))


def n_ctx_of(app_cpus, controllers):
    n = 0
    for part in app_cpus.replace("+", ",").split(","):
        a, _, b = part.partition("-")
        n += int(b) - int(a) + 1 if b else 1
    return max(1, n, controllers)


def pf(q, loop="tr"):
    return "".join("INV_PF qid=%d loop=%s\n" % (i, loop) for i in range(1, q + 1))


def opc(*qids):
    """P1.2 target OPC_STATS lines, one (reads, writes, other) tuple per I/O SQ."""
    return "".join("[notice] vfio_user.c:1: sq_opc_stats_dump: *NOTICE*: OPC_STATS qid=%d reads=%d writes=%d other=%d\n"
                   % ((i + 1,) + q) for i, q in enumerate(qids))


def iau_stats(*fetched):
    """Target IAU_STATS lines (Mode D), one fetched count per I/O SQ (qid 1..n)."""
    return "".join("IAU_STATS qid=%d fetched=%d emitted=%d flush_n=%d flush_t=0 credits_in_use=0\n" % (i + 1, f, f, f)
                   for i, f in enumerate(fetched))


def tgt_desc(env, b):
    return "INV_DESC target: env=%s bytes=%d per_line=%d\n" % (env, b, 64 // b)


def devmodel(n, model="sq", channels=32, tmax=250000, lmin=1000, fastpath=1, over=None):
    """P3 target DEV_MODEL lines, one per controller; over = {ctrlr: {"tmax": v, ...}}."""
    s = ""
    for k in range(n):
        o = (over or {}).get(k, {})
        s += ("[notice] vfio_user.c:1: fp_load_cfg: *NOTICE*: DEV_MODEL ctrlr=%d model=%s fastpath=%d channels=%d "
              "tmax=%d lmin_ns=%d svc_ticks=1 lmin_ticks=1 override=-\n"
              % (k, model, o.get("fastpath", fastpath), o.get("channels", channels), o.get("tmax", tmax),
                 o.get("lmin", lmin)))
    return s


def fpshare(rows):
    """P3.8 target FP_SHARE lines (ctrlr device model, one per bound IO SQ): rows of (ctrlr, qid, lcore, users)."""
    return "".join("[notice] vfio_user.c:1: fp_bind: *NOTICE*: FP_SHARE ctrlr=%d qid=%d lcore=%d users=%d\n" % r
                   for r in rows)


def engine_tgt(rows, bad=None, starts=((0, 6), (1, 7))):
    """P3 mode 5 target lines: rows of (ctrlr, qid, n IOs); bad = {(ctrlr, qid): {field: value}}."""
    s = "".join("IAU_ENGINE_START engine=%d lcore=%d want=%d\n" % (e, l, l) for e, l in starts)
    for i, (c, q, n) in enumerate(rows):
        s += "IAU_ENGINE_BIND ctrlr=%d qid=%d engine=%d lcore=%d nsid=1 credits=896 entries=1024\n" % (c, q, i % 2, 6 + i % 2)
    for i, (c, q, n) in enumerate(rows):
        kv = dict(desc_fetched=n, sqes_written=n, ssd_db_writes=max(1, n // 8), cqes_consumed=n,
                  cq_db_writes=max(1, n // 8), records_emitted=n, inflight=0, bad_cid=0, bad_db=0,
                  sq_full_stalls=0, slot_stalls=0, host_ssd_db=0, reissues=0, err_records=0, bad_sqhd=0)
        kv.update((bad or {}).get((c, q), {}))
        s += "IAU_ENGINE_STATS ctrlr=%d qid=%d engine=%d %s\n" % (c, q, i % 2, " ".join("%s=%d" % x for x in kv.items()))
    s += "".join("OPC_STATS qid=%d reads=%d writes=0 other=0 ctrlr=%d fp_done=%d\n" % (q, n, c, n) for c, q, n in rows)
    return s


def host_engine(n_qpairs, completions):
    """Host side of a mode 5 point: one MD_ENGINE line per IO qpair and one pcie_stats block."""
    return ("".join("MD_ENGINE qid=%d qcfg=0x0000000103800001 nsid=1 credits=896\n" % (i + 1) for i in range(n_qpairs))
            + "\tpcie_stats: polls=10 completions=%d sq_mmio=1 cq_mmio=0\n" % completions)


class T(unittest.TestCase):
    def setUp(self):
        self.td = tempfile.TemporaryDirectory()
        self.d = self.td.name
        self.rows = []
        self.led = []

    def tearDown(self):
        self.td.cleanup()

    def add(self, pid, log, mode=0, qpairs=1, env="", lat=1, qd=128, run_id=1, arm="a", cell="c",
            write_log=True, status="ok", tgt_log=None, app_cpus="0", auto_flags=True, auto_md=True,
            controllers=1, workload="", rwmix="", io_size="", cmd=None, engine_cpus="", tgt_variant="inv-base",
            bdev="fastpath", variant="inv-base"):
        if auto_flags and fixture_flags(env, mode):
            log += "".join("INV_FLAGS qid=%d flags=0x%02x\n" % (i, fixture_flags(env, mode))
                           for i in range(1, qpairs + 1))
        if auto_md and mode in (4, 5):  # F3: every mode-4 run prints one MD_ construct line per IO qpair
            log += md_lines(qpairs * n_ctx_of(app_cpus, controllers), forced="SPDK_MD_TRACKERS=1" in env.split(";"))
        rd = os.path.join(self.d, "run_" + pid)
        os.makedirs(os.path.join(rd, "logs"), exist_ok=True)
        stem = "s4096_q%d_r%d" % (qd, run_id) + ("" if str(lat) == "1" else "_nolat")
        if write_log:
            with open(os.path.join(rd, "logs", "run_%s.log" % stem), "w") as f:
                f.write(log)
        if cmd is None:
            wl, mx, sz = workload or "randread", rwmix or "100", io_size or "4096"
            cmd = "/x/spdk_nvme_perf -r trid -w %s -o %s %s-q %d -t 20\n" % (
                wl, sz, "-M %s " % mx if wl == "randrw" else "", qd)
        if cmd:
            with open(os.path.join(rd, "logs", "cmd_%s.txt" % stem), "w") as f:
                f.write(cmd)
        if tgt_log is not None:
            with open(os.path.join(rd, "logs", "nvmf_tgt_%s.log" % stem), "w") as f:
                f.write(tgt_log)
        if not any(r.startswith(pid + ",") for r in self.rows):
            self.rows.append("%s,t,%s,%d,%s,4,%d,%d,%s,1,same-socket,0,%d,5,20,%s,%s,%d,%s,,%s,%s,%s,%s,%s,%s"
                             % (pid, variant, mode, app_cpus, qd, qpairs, bdev, run_id, lat, env, controllers, tgt_variant, arm,
                                cell, workload, rwmix, io_size, engine_cpus))
        self.led.append("%s,%s,1,0.5,1,1,0.1,%s,x,1,1" % (pid, status, rd))

    def run_check(self, *args):
        with open(os.path.join(self.d, "points.csv"), "w") as f:
            f.write(PCOLS + "\n" + "\n".join(self.rows) + "\n")
        with open(os.path.join(self.d, "ledger.csv"), "w") as f:
            f.write(LCOLS + "\n" + "\n".join(self.led) + "\n")
        r = subprocess.run([sys.executable, SCRIPT, self.d] + list(args), capture_output=True, text=True)
        out = {x["point_id"]: x for x in csv.DictReader(io.StringIO(r.stdout))}
        return r, out

    def test_cases(self):
        self.add("p1", CLEAN)
        self.add("p2", thin(2), mode=0, qpairs=2, env="SPDK_INV_THIN=1")
        self.add("p3", thin(2, destroy=1), qpairs=2, env="SPDK_INV_THIN=1")
        self.add("p4", CLEAN + "I/O completed with error\n")
        self.add("p5", "", write_log=False)
        self.add("p6", CLEAN, mode=0, env="SPDK_INV_TRFREE=1")
        self.add("p7", CLEAN + thin(1))
        self.add("p9", CLEAN, lat=0)
        self.add("p10", thin(1), qpairs=1, env="SPDK_INV_THIN=1", mode=4, lat=0)
        self.add("p11", CLEAN, mode=4, env="SPDK_INV_TRFREE=1")
        self.add("p12", CLEAN + "nvme_pcie: cpl does not map to outstanding cmd\n")
        self.add("p13", CLEAN + "PERF_WATCHDOG timeout pid=1 after=90s\n")
        r, o = self.run_check()
        self.assertEqual(r.returncode, 1)
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["p12"], "FAIL")
        self.assertEqual(v["p13"], "FAIL")
        self.assertEqual(v["p1"], "ok")
        self.assertEqual(v["p2"], "ok")
        self.assertEqual(v["p3"], "FAIL")
        self.assertEqual(v["p4"], "FAIL")
        self.assertEqual(v["p5"], "FAIL")
        self.assertEqual(v["p6"], "ok")
        self.assertEqual(v["p7"], "FAIL")
        self.assertEqual(v["p9"], "ok")
        self.assertEqual(v["p10"], "ok")
        self.assertEqual(v["p11"], "FAIL")
        self.assertIn("CHECK_L ok=5 fail=7", r.stderr)

    def test_inv_rec(self):
        e16, e32 = "IAU_INV_REC_BYTES=16", "IAU_INV_REC_BYTES=32"
        self.add("r1", CLEAN + rec(2), mode=4, qpairs=2, env=e16, tgt_log=tgt_rec("16", 16))
        self.add("r2", CLEAN + rec(2, destroy=1), mode=4, qpairs=2, env=e16, tgt_log=tgt_rec("16", 16))
        self.add("r3", CLEAN + rec(1), mode=4, env=e16, tgt_log=tgt_rec("16", 32))
        self.add("r4", CLEAN + rec(1), mode=4, env=e16, tgt_log="[notice] IAU mode=4\n")
        self.add("r5", CLEAN + rec(1), mode=4, env=e16)
        self.add("r6", CLEAN, mode=0, env=e16, tgt_log=tgt_rec("16", 16))
        self.add("r7", CLEAN, mode=4)
        self.add("r8", CLEAN + rec(1), mode=4)
        self.add("r9", CLEAN + rec(1, b=32), mode=4, env=e32, tgt_log=tgt_rec("32", 32))
        self.add("r10", CLEAN + rec(1, b=64), mode=4, env="IAU_INV_REC_BYTES=64",
                 tgt_log=tgt_rec("16", 16))
        self.add("r11", CLEAN + rec(1, destroy=0) + "nvme_pcie_common.c: *ERROR*: [qid 1] INV_REC qid=1 "
                 "at destroy: 895 of 896 cids free, outstanding list not empty (lost IO), 0 extra "
                 "cids (bytes=16)\n", mode=4, env=e16, tgt_log=tgt_rec("16", 16))
        self.add("r12", CLEAN + rec(1), mode=0, env=e16, tgt_log=tgt_rec("16", 16))
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["r1"], "ok", o["r1"]["reason"])
        self.assertEqual(v["r2"], "FAIL")
        self.assertIn("INV_REC imbalance", o["r2"]["reason"])
        self.assertEqual(v["r3"], "FAIL")
        self.assertIn("size mismatch", o["r3"]["reason"])
        self.assertEqual(v["r4"], "FAIL")
        self.assertIn("target line missing", o["r4"]["reason"])
        self.assertEqual(v["r5"], "FAIL")
        self.assertIn("target log missing", o["r5"]["reason"])
        self.assertEqual(v["r6"], "ok", o["r6"]["reason"])
        self.assertEqual(v["r7"], "ok", o["r7"]["reason"])
        self.assertEqual(v["r8"], "FAIL")
        self.assertEqual(v["r9"], "ok", o["r9"]["reason"])
        self.assertEqual(v["r10"], "FAIL")
        self.assertIn("point env=64", o["r10"]["reason"])
        self.assertEqual(v["r11"], "FAIL")
        self.assertIn("lost io", o["r11"]["reason"])
        self.assertEqual(v["r12"], "FAIL")
        self.assertEqual(r.returncode, 1)
        self.assertIn("CHECK_L ok=4 fail=8", r.stderr)

    def test_inv_desc(self):
        e = "IAU_INV_DESC_BYTES=40"
        self.add("d1", CLEAN + desc(2), mode=4, qpairs=2, env=e, tgt_log=tgt_desc("40", 40))
        self.add("d2", CLEAN + desc(2, destroy=1), mode=4, qpairs=2, env=e, tgt_log=tgt_desc("40", 40))
        self.add("d3", CLEAN + desc(1), mode=4, env=e, tgt_log=tgt_desc("40", 64))
        self.add("d4", CLEAN + desc(1), mode=4, env=e, tgt_log="x\n")
        self.add("d5", CLEAN + desc(1), mode=4, env=e, tgt_log=tgt_desc("64", 40))
        self.add("d6", CLEAN + desc(1, b=64), mode=4, env="IAU_INV_DESC_BYTES=64", tgt_log=tgt_desc("64", 64))
        self.add("d7", CLEAN, mode=0, env=e, tgt_log=tgt_desc("40", 40))
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["d1"], "ok", o["d1"]["reason"])
        self.assertIn("INV_DESC imbalance", o["d2"]["reason"])
        self.assertIn("size mismatch", o["d3"]["reason"])
        self.assertIn("target line missing", o["d4"]["reason"])
        self.assertIn("point env=40", o["d5"]["reason"])
        self.assertEqual(v["d6"], "ok", o["d6"]["reason"])
        self.assertEqual(v["d7"], "ok", o["d7"]["reason"])
        self.assertEqual([v[k] for k in ("d2", "d3", "d4", "d5")], ["FAIL"] * 4)

    def test_inv_addr(self):
        self.add("a1", CLEAN + addr(2), mode=4, qpairs=2, env="SPDK_INV_ADDR=va")
        self.add("a2", CLEAN + addr(1, "vtophys"), mode=4, env="SPDK_INV_ADDR=vtophys")
        self.add("a3", CLEAN + addr(1, "va"), mode=4, env="SPDK_INV_ADDR=vtophys")
        self.add("a4", CLEAN + addr(1, destroy=0), mode=4, env="SPDK_INV_ADDR=va")
        self.add("a5", CLEAN, mode=0, env="SPDK_INV_ADDR=va")
        self.add("a6", CLEAN, mode=4, env="SPDK_INV_ADDR=bogus")
        self.add("a7", CLEAN, mode=4)
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["a1"], "ok", o["a1"]["reason"])
        self.assertEqual(v["a2"], "ok", o["a2"]["reason"])
        self.assertIn("mode mismatch", o["a3"]["reason"])
        self.assertIn("imbalance", o["a4"]["reason"])
        self.assertEqual(v["a5"], "ok")
        self.assertEqual(v["a6"], "ok")
        self.assertEqual(v["a7"], "ok")

    def test_inv_pf(self):
        ign = "INV_PF ignored: needs a 32 B lever completion loop (set IAU_INV_REC_BYTES=32 or SPDK_INV_TRFREE=1)\n"
        trf = fam_lines("INV_TRFREE", 1, "cids=896", "x")
        r32 = rec(2, 32, destroy=2)
        self.add("f1", CLEAN + r32 + pf(2), mode=4, qpairs=2, env="IAU_INV_REC_BYTES=32;SPDK_INV_PF=1",
                 tgt_log=tgt_rec("32", 32))
        self.add("f2", CLEAN + trf + pf(1, "trfree"), mode=4, env="SPDK_INV_TRFREE=1;SPDK_INV_PF=1")
        self.add("f3", CLEAN + r32, mode=4, qpairs=2, env="IAU_INV_REC_BYTES=32;SPDK_INV_PF=1",
                 tgt_log=tgt_rec("32", 32))
        self.add("f4", CLEAN + trf + pf(1, "tr"), mode=4, env="SPDK_INV_TRFREE=1;SPDK_INV_PF=1")
        self.add("f5", CLEAN + pf(1), mode=4, env="SPDK_INV_PF=1")
        self.add("f6", CLEAN + ign, mode=4, env="SPDK_INV_PF=1")
        self.add("f7", CLEAN + pf(1), mode=4)
        self.add("f8", CLEAN + pf(1), mode=0, env="SPDK_INV_PF=1")
        self.add("f9", CLEAN + rec(1, 32) + pf(1), mode=4, env="IAU_INV_REC_BYTES=32",
                 tgt_log=tgt_rec("32", 32))
        self.add("f10", CLEAN + desc(1, 40) + pf(1), mode=4, env="IAU_INV_DESC_BYTES=40;SPDK_INV_PF=1",
                 tgt_log=tgt_desc("40", 40))
        self.add("f11", CLEAN + desc(1, 40) + addr(1) + pf(1), mode=4,
                 env="IAU_INV_DESC_BYTES=40;SPDK_INV_ADDR=va;SPDK_INV_PF=1", tgt_log=tgt_desc("40", 40))
        self.add("f12", CLEAN + trf + rec(1, 64) + ign, mode=4,
                 env="SPDK_INV_TRFREE=1;IAU_INV_REC_BYTES=64;SPDK_INV_PF=1", tgt_log=tgt_rec("64", 64))
        self.add("f13", CLEAN + thin(1) + ign, mode=4, env="SPDK_INV_THIN=1;SPDK_INV_PF=1")
        self.add("f14", CLEAN + desc(1, 40) + pf(1), mode=4, env="IAU_INV_DESC_BYTES=abc;SPDK_INV_PF=1",
                 tgt_log=tgt_desc("abc", 40))
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        for k in ("f1", "f2", "f6", "f10", "f11", "f12", "f13"):
            self.assertEqual(v[k], "ok", (k, o[k]["reason"]))
        self.assertIn("INV_PF construct lines 0, expected 2", o["f3"]["reason"])
        self.assertIn("INV_PF loop mismatch host=tr expected trfree", o["f4"]["reason"])
        self.assertIn("INV_PF construct lines 1, expected 0", o["f5"]["reason"])
        self.assertEqual(o["f7"]["reason"], "INV_PF construct lines 1, expected 0")
        self.assertEqual(o["f8"]["reason"], "INV_PF construct lines 1, expected 0")
        self.assertEqual(o["f9"]["reason"], "INV_PF construct lines 1, expected 0")
        self.assertEqual(v["f14"], "FAIL")
        self.assertIn("INV_PF construct lines 1, expected 0", o["f14"]["reason"])

    def test_inv_flags_guard(self):
        def add(*a, **k):
            self.add(*a, auto_flags=False, **k)

        def fl(f, q=1):
            return "".join("INV_FLAGS qid=%d flags=0x%02x\n" % (i, f) for i in range(1, q + 1))
        trf = fam_lines("INV_TRFREE", 1, "cids=896", "x")
        bad = [  # stray bit, expected 0
            ("b1", "", 4), ("b2", "IAU_INV_DESC_BYTES=;SPDK_INV_PF=", 4), ("b3", "SPDK_INV_PF=1", 4),
            ("b4", "SPDK_INV_TRFREE=0", 4), ("b5", "SPDK_INV_DB_SPIN_NS=50", 4),
            ("b6", "SPDK_INV_TRACE_FAST=1", 4), ("b7", "SPDK_INV_FLOOR=1", 4)]
        for pid, env, mode in bad:
            add(pid, CLEAN + fl(0x40) + (spin(1, 50, 0) if "SPIN" in env else ""), mode=mode, env=env,
                     app_cpus="0+1" if "TRACE" in env else "0")
        add("b8", CLEAN + r32x(0x60), mode=4, env="IAU_INV_REC_BYTES=32", tgt_log=tgt_rec("32", 32))
        add("b9", CLEAN, mode=4, env="IAU_INV_REC_BYTES=32", tgt_log=tgt_rec("32", 32))
        add("b10", CLEAN + rec(1, 32) + fl(0x20, 1) + fl(0x20, 1).replace("qid=1", "qid=2"), mode=4,
                 env="IAU_INV_REC_BYTES=32", tgt_log=tgt_rec("32", 32))
        add("ok1", CLEAN + rec(1, 32) + fl(0x20), mode=4, env="IAU_INV_REC_BYTES=32", tgt_log=tgt_rec("32", 32))
        add("ok2", CLEAN + desc(1, 40) + fl(0x40), mode=4, env="IAU_INV_DESC_BYTES=40", tgt_log=tgt_desc("40", 40))
        add("ok3", CLEAN + desc(1, 40) + addr(1) + fl(0xc0), mode=4,
                 env="IAU_INV_DESC_BYTES=40;SPDK_INV_ADDR=va", tgt_log=tgt_desc("40", 40))
        add("ok4", CLEAN + trf + fl(0x01), mode=4, env="SPDK_INV_TRFREE=1")
        add("ok5", CLEAN + thin(1) + fl(0x06), mode=4, env="SPDK_INV_THIN=1")
        add("ok6", CLEAN + thin(1) + fl(0x02), mode=0, env="SPDK_INV_THIN=1")
        add("ok7", CLEAN + trf + pf(1, "trfree") + fl(0x01), mode=4, env="SPDK_INV_TRFREE=1;SPDK_INV_PF=1")
        add("ok8", CLEAN, mode=4)
        add("ok9", CLEAN + fam_lines("INV_TRFREE", 2, "cids=896", "x") + fl(0x01, 2), mode=4, qpairs=2,
            env="SPDK_INV_TRFREE=1")
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        for pid, _, _ in bad:
            self.assertIn("unexpected lever bits", o[pid]["reason"], pid)
        self.assertIn("INV_FLAGS 0x60 != expected 0x20", o["b8"]["reason"])
        self.assertIn("INV_FLAGS lines 0, expected 1", o["b9"]["reason"])
        self.assertIn("INV_FLAGS lines 2, expected 1", o["b10"]["reason"])
        for k in ("ok1", "ok2", "ok3", "ok4", "ok5", "ok6", "ok7", "ok8", "ok9"):
            self.assertEqual(v[k], "ok", (k, o[k]["reason"]))

    def test_inv_gring(self):
        e = "SPDK_INV_TRFREE=1;IAU_INV_GLOBAL_RING=1"

        def host(q, ring=0x7f0000200000, ents=4096, joins=None, consumed=1000, free=True, members=0, mode=1,
                 jring=None):
            s = "INV_GRING ring=0x%x iova=0x%x entries=%d mode=%d\n" % (ring, ring, ents, mode)
            s += fam_lines("INV_TRFREE", q, "cids=896", "x")
            for i in range(1, (q if joins is None else joins) + 1):
                s += "INV_GRING qid=%d joined entries=%d ring=0x%x cap=49 group_cap=%d\n" % (
                    i, ents, ring if jring is None else jring, 49 * i)
            if free:
                s += "INV_GRING ring=0x%x consumed=%d members=%d at destroy\n" % (ring, consumed, members)
            return s

        def tgt(iova=0x7f0000200000, ents=4096, emitted=(600, 400)):
            s = "[notice] IAU mode=4\nINV_GRING target: iova=0x%x entries=%d\n" % (iova, ents)
            for i, n in enumerate(emitted):
                s += ("[x] vfio_user.c:1801:sq_iau_detach: *NOTICE*: IAU_STATS qid=%d fetched=%d emitted=%d "
                      "flush_n=1 flush_t=2 flush_idle=0 credits_in_use=0\n" % (i + 1, n, n))
            return s

        self.add("g1", CLEAN + host(2), mode=4, qpairs=2, env=e, tgt_log=tgt())
        self.add("g2", CLEAN + host(2, joins=1), mode=4, qpairs=2, env=e, tgt_log=tgt())
        self.add("g3", CLEAN + host(1), mode=4, env=e, tgt_log="[notice] IAU mode=4\n")
        self.add("g4", CLEAN + host(1), mode=4, env=e, tgt_log=tgt(iova=0x7f0000400000))
        self.add("g5", CLEAN + host(1), mode=4, env=e, tgt_log=tgt(ents=2048))
        self.add("g6", CLEAN + host(1, consumed=0), mode=4, env=e, tgt_log=tgt())
        self.add("g7", CLEAN + host(1, free=False), mode=4, env=e, tgt_log=tgt())
        self.add("g8", CLEAN, mode=0, env=e)
        self.add("g9", CLEAN + host(1), mode=4, env="SPDK_INV_TRFREE=1", tgt_log=tgt())
        self.add("g10", CLEAN + host(1, ents=8192), mode=4, env=e + ";IAU_INV_GLOBAL_RING_ENTRIES=8192",
                 tgt_log=tgt(ents=8192))
        self.add("g11", CLEAN + host(1), mode=4, env=e)
        self.add("g12", CLEAN + host(1, members=1), mode=4, env=e, tgt_log=tgt())
        self.add("g13", CLEAN + host(1) + host(1, ring=0x7f0000400000) + "INV_FLAGS qid=1 flags=0x01\n" * 2,
                 mode=4, env=e, tgt_log=tgt() + tgt(iova=0x7f0000400000, emitted=(1000,)), auto_flags=False,
                 controllers=2)  # 2 controllers x 1 qpair
        self.add("g14", CLEAN + host(2), mode=4, qpairs=2, env=e, tgt_log=tgt(), app_cpus="0-1")
        e2 = "SPDK_INV_TRFREE=1;IAU_INV_GLOBAL_RING=2"
        self.add("g15", CLEAN + host(2, mode=2), mode=4, qpairs=2, env=e2, tgt_log=tgt())
        self.add("g16", CLEAN + host(2, mode=1), mode=4, qpairs=2, env=e2, tgt_log=tgt())
        self.add("g17", CLEAN + host(2, consumed=999), mode=4, qpairs=2, env=e, tgt_log=tgt())
        self.add("g18", CLEAN + host(2), mode=4, qpairs=2, env=e, tgt_log=tgt(emitted=()))
        self.add("g19", CLEAN + host(2, jring=0x7f0000600000), mode=4, qpairs=2, env=e, tgt_log=tgt())
        self.add("g20", CLEAN + fam_lines("INV_TRFREE", 2, "cids=896", "x"), mode=4, qpairs=2, env=e,
                 tgt_log="[notice] IAU mode=4\n")  # N4: env set, no INV_GRING line on either side
        self.add("g21", CLEAN + host(1).replace(" mode=1", ""), mode=4, env=e, tgt_log=tgt(emitted=(1000,)))
        self.add("g22", CLEAN + host(1), mode=4, env="SPDK_INV_TRFREE=1;IAU_INV_GLOBAL_RING=3",
                 tgt_log=tgt(emitted=(1000,)))
        # N1: 2 app cores x 2 controllers = max(2, 2) = 2 ns_ctx (perf default association), one ring each
        self.add("g23", CLEAN + host(1) + host(1, ring=0x7f0000400000) + "INV_FLAGS qid=1 flags=0x01\n" * 2,
                 mode=4, env=e, tgt_log=tgt() + tgt(iova=0x7f0000400000, emitted=(1000,)), auto_flags=False,
                 app_cpus="0-1", controllers=2)
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        for k in ("g1", "g8", "g10", "g13", "g15", "g23"):
            self.assertEqual(v[k], "ok", (k, o[k]["reason"]))
        self.assertIn("INV_GRING ring mode 1, expected 2", o["g16"]["reason"])
        self.assertIn("INV_GRING host consumed 999 != target emitted 1000", o["g17"]["reason"])
        self.assertIn("INV_GRING target IAU_STATS lines missing", o["g18"]["reason"])
        self.assertIn("join line with a ring that has no creation line", o["g19"]["reason"])
        self.assertEqual(v["g20"], "FAIL")
        self.assertIn("INV_GRING construct lines 0, expected 2", o["g20"]["reason"])
        self.assertIn("INV_GRING ring lines 0, expected 1", o["g20"]["reason"])
        self.assertIn("INV_GRING target line missing", o["g20"]["reason"])
        self.assertIn("INV_GRING ring mode none, expected 1", o["g21"]["reason"])
        self.assertIn("present but not expected", o["g22"]["reason"])
        self.assertIn("INV_GRING construct lines 1, expected 2", o["g2"]["reason"])
        self.assertIn("INV_GRING target line missing", o["g3"]["reason"])
        self.assertIn("INV_GRING target iovas", o["g4"]["reason"])
        self.assertIn("INV_GRING entries 2048,4096, expected 4096", o["g5"]["reason"])
        self.assertIn("consumed=0", o["g6"]["reason"])
        self.assertIn("INV_GRING destroy lines 0 for 1 rings", o["g7"]["reason"])
        self.assertIn("INV_GRING construct lines 1, expected 0", o["g9"]["reason"])
        self.assertIn("present but not expected", o["g9"]["reason"])
        self.assertIn("INV_GRING target log missing", o["g11"]["reason"])
        self.assertIn("members left", o["g12"]["reason"])
        self.assertIn("INV_GRING ring lines 1, expected 2", o["g14"]["reason"])
        self.assertIn("INV_GRING construct lines 2, expected 4", o["g14"]["reason"])

    def test_inv_dbspin(self):
        self.add("s1", CLEAN + spin(2, 50, 0, db=100), mode=0, qpairs=2, env="SPDK_INV_DB_SPIN_NS=50")
        self.add("s2", CLEAN + spin(1, 0, 200, db=7), mode=4, env="SPDK_INV_DB_SPIN_CYCLES=200")
        self.add("s3", CLEAN + spin(1, 60, 0), env="SPDK_INV_DB_SPIN_NS=50")
        self.add("s4", CLEAN + spin(1, 50, 0, destroy=0), env="SPDK_INV_DB_SPIN_NS=50")
        self.add("s5", CLEAN + spin(1, 50, 0), env="SPDK_INV_DB_SPIN_NS=0")
        self.add("s6", CLEAN, env="SPDK_INV_DB_SPIN_NS=0")
        self.add("s7", CLEAN, env="SPDK_INV_DB_SPIN_NS=abc")
        self.add("s8", CLEAN, env="SPDK_INV_DB_SPIN_NS=50")
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["s1"], "ok", o["s1"]["reason"])
        self.assertEqual(o["s1"]["doorbells"], "200")
        self.assertEqual(v["s2"], "ok", o["s2"]["reason"])
        self.assertEqual(o["s2"]["doorbells"], "7")
        self.assertIn("value mismatch", o["s3"]["reason"])
        self.assertIn("imbalance", o["s4"]["reason"])
        self.assertEqual(v["s5"], "FAIL")
        self.assertEqual(v["s6"], "ok")
        self.assertEqual(o["s6"]["doorbells"], "")
        self.assertEqual(v["s7"], "ok")
        self.assertIn("expected 1", o["s8"]["reason"])

    def test_md_dbcost(self):
        """P11 review fix M2: one MD_DBCOST line carrying both knobs iff either is > 0; none when both are off."""
        line = "MD_DBCOST ssd_ns=%d iau_ns=%d ticks=%d iau_ticks=%d\n"
        self.add("d1", CLEAN + line % (250, 0, 525, 0), env="SPDK_DB_COST_NS=250")
        self.add("d2", CLEAN + line % (250, 250, 525, 525), mode=4, env="SPDK_DB_COST_NS=250;SPDK_DB_COST_IAU_NS=250")
        self.add("d3", CLEAN, env="SPDK_DB_COST_NS=0")
        self.add("d4", CLEAN + line % (250, 0, 525, 0))                       # the lever switched itself on
        self.add("d5", CLEAN, env="SPDK_DB_COST_NS=250")                      # the knob without its line
        self.add("d6", CLEAN + line % (100, 0, 210, 0), env="SPDK_DB_COST_NS=250")
        r, o = self.run_check()
        for k in ("d1", "d2", "d3"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("MD_DBCOST lines 1 without", o["d4"]["reason"])
        self.assertIn("MD_DBCOST lines 0, expected 1", o["d5"]["reason"])
        self.assertIn("env ssd_ns=250 iau_ns=0", o["d6"]["reason"])

    def test_md_sqcopy(self):
        """E1: one MD_SQCOPY line with the mode iff SPDK_SQ_COPY is p8 / nt4 / p4; none when unset or nt."""
        self.add("q1", CLEAN + "MD_SQCOPY mode=p8\n", env="SPDK_SQ_COPY=p8")
        self.add("q2", CLEAN, env="SPDK_SQ_COPY=nt")
        self.add("q3", CLEAN + "MD_SQCOPY mode=p4\n")                         # switched itself on
        self.add("q4", CLEAN, env="SPDK_SQ_COPY=nt4")                         # the knob without its line
        self.add("q5", CLEAN + "MD_SQCOPY mode=p4\n", env="SPDK_SQ_COPY=p8")  # wrong mode
        r, o = self.run_check()
        for k in ("q1", "q2"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        for k in ("q3", "q4", "q5"):
            self.assertIn("MD_SQCOPY lines", o[k]["reason"])

    def test_inv_idle(self):
        st = "[1] IAU_STATS qid=%d fetched=1 flush_n=2 flush_t=3 flush_idle=%d\n"
        self.add("i1", CLEAN, mode=4, env="IAU_INV_IDLE_FLUSH=1",
                 tgt_log="INV_IDLE target: env=1 enabled=1\n" + st % (1, 4) + st % (2, 5))
        self.add("i2", CLEAN, mode=4, env="IAU_INV_IDLE_FLUSH=0",
                 tgt_log="INV_IDLE target: env=0 enabled=0\n" + st % (1, 0))
        self.add("i3", CLEAN, mode=4, env="IAU_INV_IDLE_FLUSH=1", tgt_log="nothing\n")
        self.add("i4", CLEAN, mode=4, env="IAU_INV_IDLE_FLUSH=1", tgt_log="INV_IDLE target: env=1 enabled=0\n")
        self.add("i5", CLEAN, mode=4, env="IAU_INV_IDLE_FLUSH=1", tgt_log="INV_IDLE target: env=2 enabled=1\n")
        self.add("i6", CLEAN, mode=4, tgt_log="INV_IDLE target: env=1 enabled=1\n")
        self.add("i7", CLEAN, mode=4, tgt_log="IAU_STATS qid=1 fetched=1\n")
        self.add("i8", CLEAN, mode=4, env="IAU_INV_IDLE_FLUSH=1")
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["i1"], "ok", o["i1"]["reason"])
        self.assertEqual(o["i1"]["flush_idle"], "9")
        self.assertEqual(v["i2"], "ok", o["i2"]["reason"])
        self.assertEqual(o["i2"]["flush_idle"], "0")
        self.assertIn("missing", o["i3"]["reason"])
        self.assertIn("enabled=0", o["i4"]["reason"])
        self.assertIn("point env=1", o["i5"]["reason"])
        self.assertIn("env unset", o["i6"]["reason"])
        self.assertEqual(v["i7"], "ok")
        self.assertEqual(o["i7"]["flush_idle"], "")
        self.assertEqual(v["i8"], "FAIL")

    def test_trace_fast(self):
        tf = lambda n, c=1000: "INV_TRACE_FAST entries=%d\n" % c * n
        e = "SPDK_INV_TRACE_FAST=1"
        self.add("t1", CLEAN + tf(1), env=e)
        self.add("t2", CLEAN + tf(3), env=e, app_cpus="0-1+4")
        self.add("t3", CLEAN + tf(2), env=e, app_cpus="0-1+4")
        self.add("t4", CLEAN + tf(1) + tf(1, 999), env=e, app_cpus="0+1")
        self.add("t5", CLEAN, env=e)
        self.add("t6", CLEAN + tf(1))
        self.add("t7", CLEAN, app_cpus="0-3")
        r, o = self.run_check()
        v = {k: x["verdict"] for k, x in o.items()}
        self.assertEqual(v["t1"], "ok", o["t1"]["reason"])
        self.assertEqual(v["t2"], "ok", o["t2"]["reason"])
        self.assertIn("lines 2, expected 3", o["t3"]["reason"])
        self.assertIn("entries differ", o["t4"]["reason"])
        self.assertIn("lines 0, expected 1", o["t5"]["reason"])
        self.assertIn("lines 1, expected 0", o["t6"]["reason"])
        self.assertEqual(v["t7"], "ok")

    def test_multicore_and_interleave(self):
        def trf(n, destroy=None, glue=False):
            # n qpairs total, qids 1..n unique (multi-core single controller)
            t = "".join("INV_TRFREE qid=%d cids=896\n" % i for i in range(1, n + 1))
            for i in range(1, (n if destroy is None else destroy) + 1):
                line = "INV_TRFREE qid=%d all 896 cids returned at destroy\n" % i
                t += ("\tcompute_stats: compute_" + line) if glue and i == 2 else line
            return t + "".join("INV_FLAGS qid=%d flags=0x01\n" % i for i in range(1, n + 1))
        e = "SPDK_INV_TRFREE=1"
        self.add("m1", CLEAN + trf(8), mode=4, qpairs=2, env=e, auto_flags=False, app_cpus="0-3")
        self.add("m2", CLEAN + trf(8, destroy=7), mode=4, qpairs=2, env=e, auto_flags=False, app_cpus="0-1+8-9")
        self.add("m3", CLEAN + trf(2, glue=True), mode=4, qpairs=2, env=e, auto_flags=False)
        self.add("m4", CLEAN + trf(2), mode=4, qpairs=2, env=e, auto_flags=False, app_cpus="0-1")  # too few for 2 cores
        # 2 controllers x 1 qpair, qids collide across controllers
        two = "INV_TRFREE qid=1 cids=896\n" * 2 + "INV_TRFREE qid=1 all 896 cids returned at destroy\n" * 2 + "INV_FLAGS qid=1 flags=0x01\n" * 2
        self.add("m5", CLEAN + two, mode=4, qpairs=1, env=e, auto_flags=False, controllers=2)
        self.add("m6", CLEAN + "INV_TRFREE qid=1 cids=896\nINV_TRFREE qid=1 all 896 cids returned at destroy\nINV_FLAGS qid=1 flags=0x01\n"
                 + "nvme: *ERROR*: [qid 1] INV_TRFREE qid=1 at destroy: 1 of 2 cids free (lost IO)\n", mode=4, env=e, auto_flags=False)
        r, o = self.run_check()
        for k in ("m1", "m3", "m5"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("destroy-ok lines 7, expected 8", o["m2"]["reason"])
        self.assertEqual(o["m4"]["verdict"], "FAIL")
        self.assertEqual(o["m6"]["verdict"], "FAIL")
        self.assertNotIn("construct", o["m6"]["reason"])

    def test_ns_ctx_count(self):
        """perf default association: n_ctx = max(app cores, controllers) ns_ctx (one poll group each)."""
        def trf(n):
            return ("INV_TRFREE qid=1 cids=896\n" * n + "INV_TRFREE qid=1 all 896 cids returned at destroy\n" * n
                    + "INV_FLAGS qid=1 flags=0x01\n" * n)
        e = "SPDK_INV_TRFREE=1"
        self.add("c1", CLEAN + trf(2), mode=4, env=e, auto_flags=False, app_cpus="0-1", controllers=2)  # 2 cores x 2 ctrls -> 2
        self.add("c2", CLEAN + trf(4), mode=4, env=e, auto_flags=False, app_cpus="0-1", controllers=2)  # 4 lines: too many
        self.add("c3", CLEAN + trf(4), mode=4, env=e, auto_flags=False, app_cpus="0-1", controllers=4)  # 2 cores x 4 ctrls -> 4
        self.add("c4", CLEAN + trf(4), mode=4, env=e, auto_flags=False, app_cpus="0-3", controllers=2)  # 4 cores x 2 ctrls -> 4
        tf = "INV_TRACE_FAST entries=1000\n"
        self.add("c5", CLEAN + tf * 2, env="SPDK_INV_TRACE_FAST=1", controllers=2)  # 1 core x 2 ctrls -> 2
        r, o = self.run_check()
        for k in ("c1", "c3", "c4", "c5"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("INV_TRFREE destroy-ok lines 4, expected 2", o["c2"]["reason"])

    def test_retry_counted_once(self):
        self.add("p1", CLEAN, status="fail_rc1")
        self.add("p1", CLEAN)
        r, o = self.run_check()
        self.assertEqual(r.returncode, 0)
        self.assertEqual(len(o), 1)
        self.assertIn("CHECK_L ok=1 fail=0", r.stderr)

    def test_retry_last_ok_wins(self):
        self.add("p1", CLEAN + "lost IO\n")
        self.add("p1", CLEAN)
        # second ok row has its own run_dir (same name -> overwrite); use distinct dir
        r, o = self.run_check()
        self.assertEqual(o["p1"]["verdict"], "ok")

    def test_imbalance_per_qid_and_keywords(self):
        log = CLEAN + "INV_THIN qid=1 path=B-thin cids=8\nINV_THIN qid=2 path=B-thin cids=8\n" \
            "INV_THIN qid=1 all 8 cids returned at destroy\nINV_THIN qid=1 all 8 cids returned at destroy\n"
        self.add("p1", log, qpairs=2, env="SPDK_INV_THIN=1")
        self.add("p2", CLEAN + "Extra CIDs seen\n")
        self.add("p3", CLEAN + "INV_NEW qid=1 x\n")
        r, o = self.run_check()
        self.assertEqual(o["p1"]["verdict"], "FAIL")
        self.assertEqual(o["p2"]["verdict"], "FAIL")
        self.assertEqual(o["p3"]["verdict"], "FAIL")

    def test_md_trfree_default_mode4(self):
        """F3: present MD_ lines on mode 4 without SPDK_MD_TRACKERS=1 must be one MD_TRFREE per IO qpair; no MD_
        line at all is a pre-F3 build and ok without --expect-md."""
        add = lambda *a, **k: self.add(*a, auto_md=False, **k)
        add("d1", CLEAN + md_lines(2), mode=4, qpairs=2)
        add("d2", CLEAN + md_lines(2), mode=4, qpairs=2, env="SPDK_MD_TRACKERS=0")  # only "1" forces trackers
        add("d3", CLEAN, mode=4, qpairs=2)                                         # absent, no flag: ok
        add("d4", CLEAN + md_lines(1), mode=4, qpairs=2)
        add("d5", CLEAN + md_lines(2, forced=True), mode=4, qpairs=2)              # wrong family, no flag
        r, o = self.run_check()
        self.assertEqual(o["d1"]["verdict"], "ok", o["d1"]["reason"])
        self.assertEqual(o["d2"]["verdict"], "ok", o["d2"]["reason"])
        self.assertEqual(o["d3"]["verdict"], "ok", o["d3"]["reason"])
        self.assertEqual(o["d4"]["reason"], "MD_TRFREE construct lines 1, expected 2")
        self.assertIn("MD_TRFREE construct lines 0, expected 2", o["d5"]["reason"])
        self.assertIn("MD_TRACKERS construct lines 2, expected 0", o["d5"]["reason"])
        self.assertIn("CHECK_L ok=3 fail=2", r.stderr)

    def test_md_expect_md_flag(self):
        """F3: --expect-md (post-F3 campaigns) turns a missing MD_ line on a mode 4 point into a FAIL."""
        add = lambda *a, **k: self.add(*a, auto_md=False, **k)
        add("e1", CLEAN + md_lines(2), mode=4, qpairs=2)
        add("e2", CLEAN, mode=4, qpairs=2)
        add("e3", CLEAN, mode=4, env="SPDK_MD_TRACKERS=1")
        add("e4", CLEAN, mode=0, qpairs=2)                                         # mode 0 never expects one
        add("e5", CLEAN + md_lines(1, forced=True), mode=4, env="SPDK_MD_TRACKERS=1")
        r, o = self.run_check("--expect-md")
        self.assertEqual(o["e1"]["verdict"], "ok", o["e1"]["reason"])
        self.assertEqual(o["e2"]["reason"], "MD_TRFREE construct lines 0, expected 2")
        self.assertEqual(o["e3"]["reason"], "MD_TRACKERS construct lines 0, expected 1")
        self.assertEqual(o["e4"]["verdict"], "ok", o["e4"]["reason"])
        self.assertEqual(o["e5"]["verdict"], "ok", o["e5"]["reason"])
        r2, o2 = self.run_check()                                                  # same points, no flag
        self.assertEqual([o2[k]["verdict"] for k in ("e1", "e2", "e3", "e4", "e5")], ["ok"] * 5)

    def test_md_trackers_forced_mode4(self):
        """F3: mode 4 with SPDK_MD_TRACKERS=1: present MD_ lines must be MD_TRACKERS, one per IO qpair."""
        add = lambda *a, **k: self.add(*a, auto_md=False, **k)
        e = "SPDK_MD_TRACKERS=1"
        add("f1", CLEAN + md_lines(2, forced=True), mode=4, qpairs=2, env=e)
        add("f2", CLEAN + md_lines(1, forced=True), mode=4, env=e + ";IAU_CQ_BATCH_N=8")
        add("f3", CLEAN + md_lines(2), mode=4, qpairs=2, env=e)
        add("f4", CLEAN + md_lines(2, forced=True) + md_lines(1), mode=4, qpairs=2, env=e)
        add("f5", CLEAN, mode=4, qpairs=2, env=e)                                  # absent, no flag: ok
        r, o = self.run_check()
        self.assertEqual(o["f1"]["verdict"], "ok", o["f1"]["reason"])
        self.assertEqual(o["f2"]["verdict"], "ok", o["f2"]["reason"])
        self.assertEqual(o["f3"]["reason"], "MD_TRFREE construct lines 2, expected 0; "
                                            "MD_TRACKERS construct lines 0, expected 2")
        self.assertEqual(o["f4"]["reason"], "MD_TRFREE construct lines 1, expected 0")
        self.assertEqual(o["f5"]["verdict"], "ok", o["f5"]["reason"])

    def test_md_mode0_prints_neither(self):
        """F3: a mode 0 (baseline) run prints neither MD_ line, whatever the env says."""
        add = lambda *a, **k: self.add(*a, auto_md=False, **k)
        add("z1", CLEAN, mode=0, qpairs=2)
        add("z2", CLEAN, mode=0, env="SPDK_MD_TRACKERS=1")
        add("z3", CLEAN + md_lines(1), mode=0)
        add("z4", CLEAN + md_lines(1, forced=True), mode=0, env="SPDK_MD_TRACKERS=1")
        r, o = self.run_check()
        self.assertEqual(o["z1"]["verdict"], "ok", o["z1"]["reason"])
        self.assertEqual(o["z2"]["verdict"], "ok", o["z2"]["reason"])
        self.assertEqual(o["z3"]["reason"], "MD_TRFREE construct lines 1, expected 0")
        self.assertEqual(o["z4"]["reason"], "MD_TRACKERS construct lines 1, expected 0")

    def test_md_count_per_ctx_and_glued(self):
        """F3: qpairs * n_ctx lines (perf default association), tokens found mid-line, no INV_FLAGS needed."""
        add = lambda *a, **k: self.add(*a, auto_md=False, **k)
        four = md_lines(4).replace("MD_TRFREE qid=3", "\tcompute_stats: compute_MD_TRFREE qid=3")
        add("n1", CLEAN + four, mode=4, qpairs=2, app_cpus="0-1")                   # 2 qpairs x 2 cores
        add("n2", CLEAN + md_lines(2), mode=4, qpairs=2, app_cpus="0-1")            # one core's worth only
        add("n3", CLEAN + md_lines(2), mode=4, controllers=2)                       # 1 qpair x 2 controllers
        add("n4", CLEAN + md_lines(1) * 3, mode=4, controllers=2)                   # one line too many
        add("n5", CLEAN + md_lines(1) + rec(1, 32), mode=4, env="IAU_INV_REC_BYTES=32",
            tgt_log=tgt_rec("32", 32))                                               # coexists with an INV_ lever
        r, o = self.run_check()
        self.assertEqual(o["n1"]["verdict"], "ok", o["n1"]["reason"])
        self.assertEqual(o["n2"]["reason"], "MD_TRFREE construct lines 2, expected 4")
        self.assertEqual(o["n3"]["verdict"], "ok", o["n3"]["reason"])
        self.assertEqual(o["n4"]["reason"], "MD_TRFREE construct lines 3, expected 2")
        self.assertEqual(o["n5"]["verdict"], "ok", o["n5"]["reason"])
        for k in ("n1", "n2", "n3", "n4"):
            self.assertNotIn("INV_FLAGS", o[k]["reason"])

    def test_cmd_argv_matches_point(self):
        self.add("m1", CLEAN, workload="randrw", rwmix="70", io_size="16384", tgt_log=opc((70, 30, 0)))
        self.add("m2", CLEAN, workload="randwrite", io_size="8192",
                 cmd="/x/spdk_nvme_perf -w randread -o 8192 -q 128\n")
        self.add("m3", CLEAN, workload="randrw", rwmix="70",
                 cmd="/x/spdk_nvme_perf -w randrw -o 4096 -M 50 -q 128\n")
        self.add("m4", CLEAN, cmd="/x/spdk_nvme_perf -w randread -o 4096 -q 128\n")
        self.add("m5", CLEAN, cmd="")
        self.add("m6", CLEAN, cmd="/usr/lib/linux-tools-5.15.0-198/perf stat -e cycles -x ';' -o /x/logs/perfstat_s.txt -- "
                                  "/b/spdk_nvme_perf -r 'trtype:VFIOUSER traddr:/v' -w randread -o 4096 -q 128 -t 20\n")
        self.add("m7", CLEAN, cmd="/x/other -w randread -o 4096\n")
        r, o = self.run_check()
        self.assertEqual(o["m1"]["verdict"], "ok", o["m1"]["reason"])
        self.assertEqual(o["m4"]["verdict"], "ok", o["m4"]["reason"])
        self.assertEqual(o["m2"]["verdict"], "FAIL")
        self.assertIn("cmd argv mismatch: -w", o["m2"]["reason"])
        self.assertEqual(o["m3"]["verdict"], "FAIL")
        self.assertIn("-M", o["m3"]["reason"])
        self.assertEqual(o["m5"]["verdict"], "FAIL")
        self.assertIn("cmd file missing", o["m5"]["reason"])
        self.assertEqual(o["m6"]["verdict"], "ok", o["m6"]["reason"])
        self.assertEqual(o["m7"]["verdict"], "FAIL")
        self.assertIn("no spdk_nvme_perf", o["m7"]["reason"])

    def test_opc_mix(self):
        """P1.2: the target OPC_STATS counts (summed over qids) must match the point's workload column."""
        self.add("o1", CLEAN, workload="randrw", rwmix="70", tgt_log=opc((350, 150, 0), (350, 150, 2)))
        self.add("o2", CLEAN, workload="randrw", rwmix="70", tgt_log=opc((650, 350, 0)))          # off by 5 points
        self.add("o3", CLEAN, workload="randread", rwmix="100", tgt_log=opc((999, 1, 0)))        # randread with a write
        self.add("o4", CLEAN)                                                                    # old format: no column, no log
        self.add("o5", CLEAN, workload="randread", tgt_log="[notice] IAU mode=0\n")             # counters missing
        self.add("o6", CLEAN, workload="randwrite", tgt_log=opc((1, 999, 0)))                    # randwrite with a read
        self.add("o7", CLEAN, workload="randwrite", tgt_log=opc((0, 500, 0), (0, 500, 0)))
        self.add("o8", CLEAN, workload="randrw", rwmix="70", tgt_log=opc((709, 291, 0)))         # 70.9 %, inside 1.0
        self.add("o9", CLEAN, workload="randrw", rwmix="70", tgt_log=opc((715, 285, 0)))         # 71.5 %, outside
        self.add("o10", CLEAN, workload="randread")                                              # no target log at all
        self.add("o11", CLEAN, workload="randrw", rwmix="70", tgt_log=opc((0, 0, 5)))
        self.add("o12", CLEAN, workload="randread", tgt_log=opc((10, 0, 3), (12, 0, 0)))         # other does not fail
        r, o = self.run_check()
        self.assertEqual(o["o1"]["verdict"], "ok", o["o1"]["reason"])
        self.assertEqual(o["o1"]["read_pct"], "70.00")
        self.assertEqual(o["o2"]["verdict"], "FAIL")
        self.assertIn("OPC_STATS read 65.00% vs rwmix 70", o["o2"]["reason"])
        self.assertEqual(o["o3"]["reason"], "OPC_STATS randread with writes=1")
        self.assertEqual(o["o4"]["verdict"], "ok", o["o4"]["reason"])
        self.assertEqual(o["o4"]["read_pct"], "")
        self.assertIn("OPC_STATS line missing", o["o5"]["reason"])
        self.assertEqual(o["o6"]["reason"], "OPC_STATS randwrite with reads=1")
        self.assertEqual(o["o7"]["verdict"], "ok", o["o7"]["reason"])
        self.assertEqual(o["o7"]["read_pct"], "0.00")
        self.assertEqual(o["o8"]["verdict"], "ok", o["o8"]["reason"])
        self.assertEqual(o["o9"]["verdict"], "FAIL")
        self.assertIn("OPC_STATS read 71.50%", o["o9"]["reason"])
        self.assertIn("OPC_STATS target log missing", o["o10"]["reason"])
        self.assertEqual(o["o11"]["reason"], "OPC_STATS reads+writes=0")
        self.assertEqual(o["o12"]["verdict"], "ok", o["o12"]["reason"])
        self.assertEqual(o["o12"]["read_pct"], "100.00")
        self.assertIn("CHECK_L ok=5 fail=7", r.stderr)

    def test_opc_fetched_and_rwmix(self):
        """P1.2 hardening: mode 4 needs per-qid OPC_STATS sums == IAU_STATS fetched; a malformed rwmix is a FAIL reason."""
        both = lambda *q: iau_stats(*(r + w + o for r, w, o in q)) + opc(*q)
        self.add("f1", CLEAN, mode=4, qpairs=2, workload="randread", tgt_log=both((500, 0, 0), (499, 0, 1)))
        self.add("f2", CLEAN, mode=4, qpairs=2, workload="randread",
                 tgt_log=iau_stats(500, 501) + opc((500, 0, 0), (500, 0, 0)))                # qid 2 off by one
        self.add("f3", CLEAN, mode=4, qpairs=2, workload="randread", tgt_log=opc((500, 0, 0), (500, 0, 0)))  # no IAU_STATS
        self.add("f4", CLEAN, mode=4, workload="randread", tgt_log=iau_stats(500, 7) + opc((500, 0, 0)))  # extra qid
        self.add("f5", CLEAN, mode=0, qpairs=2, workload="randread", tgt_log=opc((500, 0, 0), (500, 0, 0)))  # mode 0
        self.add("f6", CLEAN, mode=4, controllers=2, workload="randread",                   # qid 1 on two controllers
                 tgt_log=both((300, 0, 0)) + both((200, 0, 0)))
        self.add("f7", CLEAN, mode=4, workload="randrw", rwmix="70", tgt_log=both((700, 300, 0)))
        self.add("f8", CLEAN, workload="randrw", rwmix="abc", tgt_log=opc((700, 300, 0)))
        self.add("f9", CLEAN, workload="randrw", rwmix="nan", tgt_log=opc((700, 300, 0)))
        self.add("f10", CLEAN, workload="randrw", rwmix="170", tgt_log=opc((700, 300, 0)))
        self.add("f11", CLEAN)                                                              # old format, still ok
        r, o = self.run_check()
        self.assertEqual(o["f1"]["verdict"], "ok", o["f1"]["reason"])
        self.assertEqual(o["f2"]["reason"], "opc/fetched mismatch qid=2(opc=500 fetched=501)")
        self.assertEqual(o["f3"]["reason"], "opc/fetched mismatch qid=1(opc=500 fetched=none),"
                                            "qid=2(opc=500 fetched=none)")
        self.assertEqual(o["f4"]["reason"], "opc/fetched mismatch qid=2(opc=none fetched=7)")
        self.assertEqual(o["f5"]["verdict"], "ok", o["f5"]["reason"])
        self.assertEqual(o["f6"]["verdict"], "ok", o["f6"]["reason"])
        self.assertEqual(o["f7"]["verdict"], "ok", o["f7"]["reason"])
        self.assertEqual(o["f7"]["read_pct"], "70.00")
        for k in ("f8", "f9", "f10"):
            self.assertEqual(o[k]["verdict"], "FAIL")
            self.assertIn("rwmix not a number in [0, 100]", o[k]["reason"])
        self.assertEqual(o["f11"]["verdict"], "ok", o["f11"]["reason"])
        self.assertNotIn("Traceback", r.stderr)
        self.assertIn("CHECK_L ok=5 fail=6", r.stderr)

    def test_nx_engine(self):
        """P3 NX_ENGINE (mode 5): per IO qpair one MD_ENGINE, IAU_ENGINE_BIND and IAU_ENGINE_STATS line; per queue
        fetched == SQEs == CQEs == records with no stray or in-flight state; SSD counts == engine counts; host
        completions == records; engine threads on the point's engine_cpus; none of it on other modes."""
        rows = [(0, 1, 500), (0, 2, 500)]
        ok_t = devmodel(1) + engine_tgt(rows)
        add = lambda pid, log, tgt: self.add(pid, CLEAN + log, mode=5, qpairs=2, tgt_log=tgt, engine_cpus="6+7")
        add("e1", host_engine(2, 1000), ok_t)
        add("e2", host_engine(2, 999), ok_t)
        add("e3", host_engine(2, 1000), devmodel(1) + engine_tgt(rows, {(0, 2): {"bad_cid": 1}}))
        add("e4", host_engine(2, 1000), devmodel(1) + engine_tgt(rows, {(0, 1): {"records_emitted": 499}}))
        add("e5", host_engine(1, 1000), ok_t)
        add("e6", host_engine(2, 1000), ok_t + "IAU_STATS qid=1 fetched=1 emitted=1 flush_n=1 flush_t=0 credits_in_use=0\n")
        add("e7", host_engine(2, 1000), devmodel(1) + engine_tgt(rows, starts=((0, 6), (1, 5))))
        add("e8", host_engine(2, 1000), devmodel(1) + engine_tgt(rows, {(0, 1): {"host_ssd_db": 1}}))
        add("e9", host_engine(2, 1000), ok_t.replace("fp_done=500", "fp_done=499", 1))
        add("e10", host_engine(2, 1000), engine_tgt(rows))                                    # no DEV_MODEL on mode 5
        self.add("e11", CLEAN + host_engine(2, 1000), mode=4, qpairs=2, tgt_log=ok_t)
        r, o = self.run_check()
        self.assertEqual(o["e1"]["verdict"], "ok", o["e1"]["reason"])
        self.assertIn("NX_ENGINE host consumed 999 != target emitted 1000", o["e2"]["reason"])
        self.assertIn("NX_ENGINE ctrlr=0 qid=2 bad_cid=1", o["e3"]["reason"])
        self.assertIn("fetched/sqes/cqes/records 500/500/500/499", o["e4"]["reason"])
        self.assertIn("NX_ENGINE MD_ENGINE lines 1, expected 2", o["e5"]["reason"])
        self.assertIn("legacy IAU_STATS", o["e6"]["reason"])
        self.assertIn("NX_ENGINE engine threads", o["e7"]["reason"])
        self.assertIn("host_ssd_db=1", o["e8"]["reason"])
        self.assertIn("SSD posted 499 != engine cqes 500", o["e9"]["reason"])
        self.assertIn("DEV_MODEL lines 0, expected 1", o["e10"]["reason"])
        self.assertIn("on a mode 4 point", o["e11"]["reason"])

    def test_nx_engine_retry(self):
        """A P2.1 retry is just another descriptor fetch: 503/503/503/503 balances with reissues=0. Error records
        are allowed only with SPDK_INV_EXPECT_RETRIES=1, and then they must occur."""
        rows = [(0, 1, 500)]
        fix = lambda d: engine_tgt(rows, {(0, 1): d}).replace("reads=500", "reads=503").replace("fp_done=500", "fp_done=503")
        full = {"desc_fetched": 503, "sqes_written": 503, "cqes_consumed": 503, "records_emitted": 503, "err_records": 3}
        add = lambda pid, d, env="SPDK_INV_EXPECT_RETRIES=1": self.add(
            pid, CLEAN + host_engine(1, 503), mode=5, tgt_log=devmodel(1) + fix(d), engine_cpus="6+7", env=env)
        add("t1", full)
        add("t2", full, env="")
        add("t3", dict(full, err_records=0))
        add("t4", dict(full, bad_sqhd=1))
        add("t5", dict(full, reissues=3))
        r, o = self.run_check()
        self.assertEqual(o["t1"]["verdict"], "ok", o["t1"]["reason"])
        self.assertEqual(o["t1"]["err_records"], "3")
        self.assertIn("err_records=3 without SPDK_INV_EXPECT_RETRIES=1", o["t2"]["reason"])
        self.assertIn("err_records total 0 (retry path did not run)", o["t3"]["reason"])
        self.assertIn("bad_sqhd=1", o["t4"]["reason"])
        self.assertIn("engine reports re-issues it cannot know", o["t5"]["reason"])

    def test_nx_engine_strict(self):
        """Reviewer relations: each broken counter, coverage, engine thread and retry rule FAILs on its own."""
        rows = [(0, 1, 500), (0, 2, 500)]
        base = devmodel(1)
        add = lambda pid, tgt, host=None, env="", cpus="6+7", **kw: self.add(
            pid, CLEAN + (host or host_engine(2, 1000)), mode=5, qpairs=2, tgt_log=tgt, engine_cpus=cpus, env=env, **kw)
        bad = lambda d, **kw: base + engine_tgt(rows, d, **kw)
        add("s0", base + engine_tgt(rows))
        add("s1", bad({(0, 1): {"sqes_written": 499}}))
        add("s2", bad({(0, 1): {"cqes_consumed": 499}}))
        add("s3", base + engine_tgt(rows).replace(" cq_db_writes=62", "", 1))                 # missing key
        add("s4", bad({(0, 1): {"inflight": 1}}))
        add("s5", bad({(0, 1): {"bad_db": 1}}))
        add("s6", bad({(0, 1): {"ssd_db_writes": 0}}))
        add("s7", bad({(0, 1): {"cq_db_writes": 0}}))
        add("s8", base + "\n".join(x for x in engine_tgt(rows).splitlines() if not x.startswith("OPC_STATS qid=2")) + "\n")
        add("s9", base + engine_tgt(rows), host=host_engine(2, 1000).replace("credits=896", "credits=895", 1))
        add("s10", base + "\n".join(x for x in engine_tgt(rows).splitlines() if "IAU_ENGINE_STATS" not in x) + "\n")
        add("s11", base + engine_tgt(rows), cpus="")
        add("s12", base + "\n".join(x for x in engine_tgt(rows).splitlines() if "IAU_ENGINE_START" not in x) + "\n", cpus="")
        dup = engine_tgt(rows).splitlines()
        stats_idx = [i for i, x in enumerate(dup) if x.startswith("IAU_ENGINE_STATS")]
        dup[stats_idx[1]] = dup[stats_idx[0]]                                                  # qid 1 twice, qid 2 missing
        add("s13", base + "\n".join(dup) + "\n")
        zero = [(0, 1, 0), (0, 2, 0)]
        add("s14", base + engine_tgt(zero), host=host_engine(2, 0))
        add("s15", base + engine_tgt(rows).replace("lcore=6 nsid", "lcore=5 nsid", 1))        # BIND lcore not a START
        add("s16", bad({(0, 1): {"bad_sqhd": 1}}))
        add("s17", bad({(0, 1): {"err_records": 2}}))
        add("s18", base + engine_tgt(rows).replace(" err_records=0", "", 1))                   # missing required key
        self.add("g1", CLEAN, mode=4, env="IAU_INV_GLOBAL_RING=1;SPDK_INV_TRFREE=1;SPDK_PERF_WORKER_GROUP=1")
        r, o = self.run_check()
        self.assertEqual(o["s0"]["verdict"], "ok", o["s0"]["reason"])
        for k, frag in (("s1", "fetched/sqes/cqes/records 500/499/500/500"), ("s2", "500/500/499/500"),
                        ("s3", "missing cq_db_writes"), ("s4", "inflight=1"), ("s5", "bad_db=1"),
                        ("s6", "IOs without SSD doorbell writes"), ("s7", "IOs without SSD doorbell writes"),
                        ("s8", "has no OPC_STATS line"), ("s9", "host credits"),
                        ("s10", "IAU_ENGINE_STATS lines 0, expected 2"), ("s11", "empty engine_cpus"),
                        ("s12", "no IAU_ENGINE_START"), ("s13", "STATS (ctrlr,qid) set: duplicate [('0', '1')] missing [('0', '2')]"),
                        ("s14", "zero-IO"), ("s15", "BIND ctrlr=0 qid=1 engine=0 lcore=5"),
                        ("s16", "bad_sqhd=1"), ("s17", "err_records=2 without SPDK_INV_EXPECT_RETRIES=1"),
                        ("s18", "missing err_records"),
                        ("g1", "not supported")):
            self.assertEqual(o[k]["verdict"], "FAIL", k)
            self.assertIn(frag, o[k]["reason"], k)
        self.assertEqual((o["s0"]["err_records"], o["s0"]["bad_sqhd"]), ("0", "0"))

    def test_nx_devmodel_indices(self):
        self.add("i1", CLEAN, controllers=2, tgt_log=devmodel(2).replace("ctrlr=1", "ctrlr=0", 1))
        r, o = self.run_check("--p3-tgt", "inv-base")
        self.assertIn("ctrlr indices [0, 0], expected 0..1", o["i1"]["reason"])

    def test_nx_devmodel(self):
        """P3 NX_DEVMODEL: present DEV_MODEL lines are one per controller with the env's model and settings,
        per-controller overrides first; --p3-tgt makes them mandatory for the listed target variants."""
        self.add("v1", CLEAN, tgt_log=devmodel(1))
        self.add("v2", CLEAN, env="IAU_DEV_MODEL=ctrlr;IAU_DEV_TMAX=500000",
                 tgt_log=devmodel(1, model="ctrlr", tmax=500000) + fpshare([(0, 1, 4, 1)]))
        self.add("v3", CLEAN, env="IAU_DEV_MODEL=ctrlr", tgt_log=devmodel(1))
        self.add("v4", CLEAN, controllers=2, env="IAU_DEV_TMAX=125000;IAU_DEV_TMAX_C1=62500",
                 tgt_log=devmodel(2, tmax=125000, over={1: {"tmax": 62500}}))
        self.add("v5", CLEAN, controllers=2, env="IAU_DEV_TMAX=125000;IAU_DEV_TMAX_C1=62500", tgt_log=devmodel(2, tmax=125000))
        self.add("v6", CLEAN, controllers=2, tgt_log=devmodel(1))
        self.add("v7", CLEAN, tgt_log="[notice] IAU mode=0\n")
        self.add("v8", CLEAN, tgt_log="[notice] IAU mode=0\n", tgt_variant="nx-p3a")
        r, o = self.run_check("--p3-tgt", "nx-p3a")
        for k in ("v1", "v2", "v4", "v7"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("DEV_MODEL ctrlr=0 model=sq, expected ctrlr", o["v3"]["reason"])
        self.assertIn("DEV_MODEL ctrlr=1 tmax=125000, expected 62500", o["v5"]["reason"])
        self.assertIn("DEV_MODEL lines 1, expected 2", o["v6"]["reason"])
        self.assertIn("DEV_MODEL lines 0, expected 1", o["v8"]["reason"])

    def test_fp_share(self):
        """P3.8 FP_SHARE (IAU_DEV_MODEL=ctrlr): one line per IO qpair covering each controller's qids 1..n, all qids
        of a controller on one lcore, users 1..n per controller; any FP_SHARE line without the ctrlr model FAILs."""
        e = "IAU_DEV_MODEL=ctrlr"
        two = [(0, 1, 4, 1), (0, 2, 4, 2), (1, 1, 5, 1), (1, 2, 5, 2)]
        d2 = devmodel(2, model="ctrlr")
        self.add("f1", CLEAN, env=e, controllers=2, tgt_log=d2 + fpshare([(0, 1, 4, 1), (1, 1, 5, 1)]))
        self.add("f2", CLEAN, env=e, controllers=2, qpairs=2, tgt_log=d2 + fpshare(two))
        self.add("f3", CLEAN, env=e, controllers=2, qpairs=2, tgt_log=d2 + fpshare(two[:1] + [(0, 2, 5, 2)] + two[2:]))
        self.add("f4", CLEAN, env=e, controllers=2, qpairs=2, tgt_log=d2 + fpshare(two[:1] + [(0, 2, 4, 1)] + two[2:]))
        self.add("f5", CLEAN, env=e, controllers=2, qpairs=2, tgt_log=d2 + fpshare(two[:3]))
        self.add("f6", CLEAN, controllers=2, tgt_log=devmodel(2) + fpshare([(0, 1, 4, 1), (1, 1, 5, 1)]))
        self.add("f7", CLEAN, env=e, controllers=2, tgt_log=d2)
        self.add("f8", CLEAN, env=e)
        self.add("f9", CLEAN, env=e, controllers=2, qpairs=2, tgt_log=d2 + fpshare(two[:1] + [(0, 1, 4, 2)] + two[2:]))
        self.add("f10", CLEAN, env=e, app_cpus="0-1", tgt_log=devmodel(1, model="ctrlr") + fpshare([(0, 1, 4, 1), (0, 2, 4, 2)]))
        self.add("f11", CLEAN, controllers=2, tgt_log=devmodel(2))
        r, o = self.run_check()
        for k in ("f1", "f2", "f10", "f11"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        for k in ("f3", "f4", "f5", "f6", "f7", "f8", "f9"):
            self.assertEqual(o[k]["verdict"], "FAIL", k)
        self.assertIn("FP_SHARE ctrlr=0 qids on lcores [4, 5], expected one lcore", o["f3"]["reason"])
        self.assertIn("FP_SHARE ctrlr=0 users [1, 1], expected 1..2", o["f4"]["reason"])
        self.assertIn("FP_SHARE lines 3, expected 4", o["f5"]["reason"])
        self.assertIn("missing [(1, 2)]", o["f5"]["reason"])
        self.assertIn("FP_SHARE lines without IAU_DEV_MODEL=ctrlr", o["f6"]["reason"])
        self.assertIn("FP_SHARE lines 0, expected 2", o["f7"]["reason"])
        self.assertIn("FP_SHARE target log missing", o["f8"]["reason"])
        self.assertIn("duplicate [(0, 1)] missing [(0, 2)]", o["f9"]["reason"])

    def test_fp_share_fastpath_off(self):
        """FP_SHARE is printed only where the controller's fast path is on (sq_fp_bind() needs the SQ's fp):
        no lines are expected for a controller whose fast path is off (bdev null|delay, or IAU_DEV_FASTPATH_C<k>=0),
        and a line from such a controller FAILs."""
        e = "IAU_DEV_MODEL=ctrlr"
        self.add("o1", CLEAN, env=e, bdev="null", tgt_log=devmodel(1, model="ctrlr", fastpath=0))
        self.add("o2", CLEAN, env=e, bdev="null", tgt_log=devmodel(1, model="ctrlr", fastpath=0) + fpshare([(0, 1, 4, 1)]))
        self.add("o3", CLEAN, env=e + ";IAU_DEV_FASTPATH_C1=0", controllers=2,
                 tgt_log=devmodel(2, model="ctrlr", over={1: {"fastpath": 0}}) + fpshare([(0, 1, 4, 1)]))
        self.add("o4", CLEAN, env=e + ";IAU_DEV_FASTPATH_C1=0", controllers=2,
                 tgt_log=devmodel(2, model="ctrlr", over={1: {"fastpath": 0}}) + fpshare([(0, 1, 4, 1), (1, 1, 5, 1)]))
        r, o = self.run_check()
        for k in ("o1", "o3"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("FP_SHARE lines 1, expected 0", o["o2"]["reason"])
        self.assertIn("unexpected [(1, 1)]", o["o4"]["reason"])

    def test_nx_devmodel_bdev(self):
        """The expected DEV_MODEL fastpath follows the point's bdev (fastpath -> 1; null|delay -> 0, the value
        start_target.sh gives the target) unless the point env sets IAU_DEV_FASTPATH (or _C<k>) explicitly."""
        self.add("b1", CLEAN, bdev="null", tgt_log=devmodel(1, fastpath=0))
        self.add("b2", CLEAN, bdev="null", tgt_log=devmodel(1))
        self.add("b3", CLEAN, bdev="fastpath", tgt_log=devmodel(1, fastpath=0))
        self.add("b4", CLEAN, bdev="delay", tgt_log=devmodel(1, fastpath=0))
        self.add("b5", CLEAN, bdev="null", env="IAU_DEV_FASTPATH=1", tgt_log=devmodel(1))
        self.add("b6", CLEAN, bdev="null", env="IAU_DEV_FASTPATH_C1=1", controllers=2,
                 tgt_log=devmodel(2, fastpath=0, over={1: {"fastpath": 1}}))
        self.add("b7", CLEAN, bdev="", tgt_log=devmodel(1))
        self.add("b8", CLEAN, bdev="fastpath", env="IAU_DEV_FASTPATH=0", tgt_log=devmodel(1))
        r, o = self.run_check("--p3-tgt", "inv-base")
        for k in ("b1", "b4", "b5", "b6", "b7"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("DEV_MODEL ctrlr=0 fastpath=1, expected 0", o["b2"]["reason"])
        self.assertIn("DEV_MODEL ctrlr=0 fastpath=0, expected 1", o["b3"]["reason"])
        self.assertIn("DEV_MODEL ctrlr=0 fastpath=1, expected 0", o["b8"]["reason"])

    def test_worker_group(self):
        """P3: SPDK_PERF_WORKER_GROUP=1 gives one PERF_WORKER_GROUP end line and one pcie_stats block per worker,
        covering every ns_ctx and qpair; without it no such line and, when pcie_stats lines exist, one per ns_ctx."""
        st = lambda n: "\tpcie_stats: polls=1 completions=10 sq_mmio=1 cq_mmio=0\n" * n
        wg = lambda lc, n, q: "PERF_WORKER_GROUP lcore=%d ns_ctx=%d qpairs=%d\n" % (lc, n, q)
        e = "SPDK_PERF_WORKER_GROUP=1"
        self.add("w1", CLEAN + wg(0, 4, 4) + st(1), env=e, controllers=4)
        self.add("w2", CLEAN + wg(0, 4, 4) + st(4), env=e, controllers=4)
        self.add("w3", CLEAN + st(1), env=e, controllers=4)
        self.add("w4", CLEAN + wg(0, 2, 2) + wg(1, 2, 2) + st(2), env=e, controllers=4, app_cpus="0-1")
        self.add("w5", CLEAN + wg(0, 3, 3) + st(1), env=e, controllers=4)
        self.add("w6", CLEAN + st(4), controllers=4)
        self.add("w7", CLEAN + wg(0, 4, 4) + st(1), controllers=4)
        self.add("w8", CLEAN + st(1), controllers=4)
        self.add("w9", CLEAN + wg(0, 1, 2) + st(1), env=e, qpairs=2)
        r, o = self.run_check()
        for k in ("w1", "w4", "w6", "w9"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("pcie_stats blocks 4, expected 1", o["w2"]["reason"])
        self.assertIn("PERF_WORKER_GROUP lines 0, expected 1", o["w3"]["reason"])
        self.assertIn("PERF_WORKER_GROUP ns_ctx 3, expected 4", o["w5"]["reason"])
        self.assertIn("PERF_WORKER_GROUP lines without SPDK_PERF_WORKER_GROUP=1", o["w7"]["reason"])
        self.assertIn("pcie_stats blocks 1, expected 4", o["w8"]["reason"])

    def test_stderr_cut_rejoined(self):
        """CL4: a stdout line cut at a buffer flush with unbuffered stderr lines inside it (head glued to the first
        stderr line, more stderr lines, then the tail) is rejoined; the stderr lines stay; an uncut log is unchanged."""
        st = "\tpcie_stats: polls=1 completions=10 sq_mmio=1 cq_mmio=0\n"
        wg = lambda lc: "PERF_WORKER_GROUP lcore=%d ns_ctx=2 qpairs=2\n" % lc
        idle = "".join("PERF_IDLE_TIME lcore=%d idle_tsc=5 window_tsc=100 idle_time_frac=0.0500\n" % lc for lc in (0, 1))
        cut = "\tpcie_" + idle + "stats: polls=1 completions=10 sq_mmio=1 cq_mmio=0\n"
        e = "SPDK_PERF_WORKER_GROUP=1"
        self.add("c1", CLEAN + wg(0) + st + wg(1) + cut, env=e, controllers=4, app_cpus="0-1")
        self.add("c2", CLEAN + wg(0) + st + wg(1) + "\tpcie_" + idle, env=e, controllers=4, app_cpus="0-1")
        r, o = self.run_check()
        self.assertEqual(o["c1"]["verdict"], "ok", o["c1"]["reason"])
        self.assertIn("pcie_stats blocks 1, expected 2", o["c2"]["reason"])   # no tail: nothing to rejoin

    def test_worker_group_destroy_failed(self):
        """P3.11: perf's "PERF_WORKER_GROUP lcore=N group destroy failed: rc" (a qpair left in the worker's group
        at cleanup) FAILs the point, with or without SPDK_PERF_WORKER_GROUP=1; the group=created/enabled lines don't."""
        st = "\tpcie_stats: polls=1 completions=10 sq_mmio=1 cq_mmio=0\n"
        wg = "PERF_WORKER_GROUP lcore=0 ns_ctx=1 qpairs=1\n"
        bad = "PERF_WORKER_GROUP lcore=0 group destroy failed: -16\n"
        ok_lines = "PERF_WORKER_GROUP enabled\nPERF_WORKER_GROUP lcore=0 group=created\n"
        e = "SPDK_PERF_WORKER_GROUP=1"
        self.add("d1", CLEAN + ok_lines + wg + st, env=e)
        self.add("d2", CLEAN + ok_lines + wg + st + bad, env=e)
        self.add("d3", CLEAN + st + "xxPERF_WORKER_GROUP lcore=3 group destroy failed: -16\n")
        r, o = self.run_check()
        self.assertEqual(o["d1"]["verdict"], "ok", o["d1"]["reason"])
        for k in ("d2", "d3"):
            self.assertEqual(o[k]["verdict"], "FAIL", k)
            self.assertIn("PERF_WORKER_GROUP group destroy failed", o[k]["reason"])
        self.assertIn("lcore=0", o["d2"]["reason"])
        self.assertIn("lcore=3", o["d3"]["reason"])

    def test_engine_timeouts(self):
        """P3.9: IAU_ENGINE_DETACH_TIMEOUT, IAU_ENGINE_BIND_TIMEOUT and the transport-destroy "still bound" error in
        the target log FAIL a point in any mode; a clean target log or none does not."""
        det = "[error] vfio_user.c:1: f: *ERROR*: IAU_ENGINE_DETACH_TIMEOUT ctrlr=0 qid=1 engine=0: the engine thread did not\n"
        bnd = "[error] vfio_user.c:1: f: *ERROR*: IAU_ENGINE_BIND_TIMEOUT ctrlr=0 qid=1 engine=0: no answer in 1 s\n"
        stl = "[error] vfio_user.c:1: f: *ERROR*: IAU engine 0: 2 queues still bound at transport destroy; the engine is left running\n"
        self.add("e1", CLEAN, tgt_log="nothing special\n")
        self.add("e2", CLEAN)
        self.add("e3", CLEAN, tgt_log=det)
        self.add("e4", CLEAN, tgt_log=bnd, mode=4)
        self.add("e5", CLEAN, tgt_log=stl)
        self.add("e6", CLEAN, tgt_log=det + det + bnd)
        r, o = self.run_check()
        for k in ("e1", "e2"):
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        self.assertIn("IAU_ENGINE_DETACH_TIMEOUT", o["e3"]["reason"])
        self.assertIn("IAU_ENGINE_BIND_TIMEOUT", o["e4"]["reason"])
        self.assertIn("still bound at transport destroy", o["e5"]["reason"])
        self.assertIn("IAU_ENGINE_DETACH_TIMEOUT in target log (x2)", o["e6"]["reason"])
        self.assertIn("IAU_ENGINE_BIND_TIMEOUT", o["e6"]["reason"])
        for k in ("e3", "e4", "e5", "e6"):
            self.assertEqual(o[k]["verdict"], "FAIL", k)

    def test_relative_run_dir_reported(self):
        self.add("p1", CLEAN)
        self.led[0] = self.led[0].replace(self.d, "rel")
        r, o = self.run_check()
        self.assertEqual(o["p1"]["verdict"], "FAIL")
        self.assertIn("run_dir", o["p1"]["reason"])


if __name__ == "__main__":
    unittest.main()
