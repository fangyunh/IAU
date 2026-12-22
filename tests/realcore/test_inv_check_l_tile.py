"""IAU-next P4.6: check_l NX_TILE (mode 6 = target IAU_UNCORE_MODE=5 + host SPDK_IAU_TILE=1), host_idle_frac (A16), the
key-list drift test against the C X lists and the evidence-format pins.

Every log in this file is a SYNTHETIC test input with made-up numbers, not a measurement. Its line formats are the
C ones: host spdk/lib/nvme/nvme_iau.c (fprintf to stderr, NVME_QPAIR_ERRLOG), target spdk/lib/nvmf/vfio_user.c and
vfio_user_iau_tile.{c,h} (SPDK_NOTICELOG / SPDK_ERRLOG). The key lists below are the fixtures' own copies (not
check_l's), so a key renamed in check_l alone fails the clean fixture.
"""
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "inv"))
import check_l  # noqa: E402
import test_inv_check_l as base  # noqa: E402  (the check_l fixture harness: T.add / T.run_check)

SPDK = os.path.join(ROOT, "spdk")
HOST_QSTATS = ("sub_fast", "sub_req", "sub_raw", "declined", "err", "retries", "reissues", "releases", "aborted",
               "timeouts", "ctrl", "detached", "rejoins")
ENG_MSTATS = ("io_fetched", "raw_fetched", "reissues", "releases", "aborts", "flushes", "sqes_written", "ssd_db_writes",
              "cqes_consumed", "cq_db_writes", "rec_cpl", "rec_err_parked", "rec_err_final", "rec_timeout",
              "rec_abort_req", "rec_sqdel", "rec_ack", "rec_detached", "rec_inval", "marked", "bad_cid", "bad_sqhd",
              "bad_ctrl", "injected", "dropped_busy", "parked_dropped", "credit_stalls", "sq_full_stalls",
              "fuse_waits", "peak_inflight")
ENG_RSTATS = ("desc_fetched", "d_slots", "records_emitted", "bad_db", "bad_route", "bad_kind", "orphan_io",
              "orphan_ack", "stale_gen", "raw_waits", "r_overflow", "peak_slots")
NOTICE = "[2026-10-17 12:00:00.000001] vfio_user.c:2921:iau_engine6_x: *NOTICE*: "
ERROR = "[2026-10-17 12:00:00.000001] vfio_user.c:3292:sq_eng6_attach: *ERROR*: "
HERR = "[2026-10-17 12:00:00.000001] nvme_iau.c:1186:nvme_iau_ctrlr_connect_qpair: *ERROR*: [ctrlr,1,ENABLED] "
DROP = object()   # an override value that removes the key from its line
# the member counters of the engine's records (one per eng6_emit site) and the ring's memberless ones: the
# fixtures' default records_emitted / host records follow them, so a fixture stays consistent under overrides
REC_MEMBER = ("rec_cpl", "rec_err_parked", "rec_err_final", "rec_timeout", "rec_abort_req", "rec_sqdel", "rec_ack",
              "rec_detached", "rec_inval")
REC_RING = ("orphan_io", "orphan_ack")
CQE_REC = ("rec_err_parked", "rec_err_final", "rec_abort_req")   # with rec_cpl: the records member_cq() emits per CQE


def kv(pairs, over):
    d = dict(pairs)
    d.update(over or {})
    return "".join(" %s=%s" % (k, v) for k, v in d.items() if v is not DROP)


def tile_logs(rows, eng=None, ring=None, hst=None, end=None, qp=None, bind=None, ops=None, grp=None, rng=None,
            starts=((0, 6), (1, 7)), controllers=1, n_ctx=1, peak=True, opc=None, stride=64, polls=1000, idle=10,
            sq_mmio=0):
    """A synthetic clean mode 6 point. rows: (ctrlr, qid, n IOs) per IO qpair; qpair i has its private group gid i
    (route 0, ring 0) on engine starts[i % len(starts)]. Overrides {i: {key: value}} per line kind (DROP removes a
    key): qp IAU_TILE_QPAIR, hst IAU_TILE_STATS, end IAU_TILE_GROUP_END, grp IAU_TILE_GROUP, bind IAU_ENGINE6_BIND,
    rng IAU_ENGINE6_RING, eng IAU_ENGINE6_STATS, ring IAU_ENGINE6_RING_END, opc OPC_STATS; ops {key: value} for the
    one IAU_TILE_OPS line. records_emitted and the host's records= default to the record counters (REC_MEMBER of the
    member + REC_RING of the ring), so overriding a counter keeps the record identity and the three-way equality.
    polls / idle / sq_mmio: each perf PCIE transport block's counters. Returns (host log, target log)."""
    pick = lambda d, i: (d or {}).get(i, {})
    host = "IAU_TILE_OPS" + kv((("tile", 1), ("stride", stride), ("rcons", 0), ("rings", 1), ("ring_entries", 16384)),
                             ops) + "\n"
    tgt = base.devmodel(controllers) + NOTICE + "IAU mode=5 batch_n=1 batch_t_ticks=0\n"
    tgt += "".join(NOTICE + "IAU_ENGINE_START engine=%d lcore=%d want=%d\n" % (e, l, l) for e, l in starts)
    for i, (c, q, n) in enumerate(rows):
        e, l = starts[i % len(starts)]
        host += "IAU_TILE_GROUP" + kv((("gid", i), ("k", 1), ("entries", 2752), ("stride", stride), ("private", 1)),
                                    pick(grp, i)) + "\n"
        host += "IAU_TILE_QPAIR" + kv((("qid", q), ("gid", i), ("route", 0), ("ring", 0), ("gen", 1), ("credits", 896),
                                     ("nsid", 1), ("fast", 0), ("tmo_us", 0), ("private", 1)), pick(qp, i)) + "\n"
        tgt += NOTICE + "IAU_ENGINE6_RING" + kv((("gid", i), ("ring", 0), ("nk", 1), ("engine", e), ("lcore", l),
                                                 ("d_entries", 2752), ("r_entries", 2752), ("stride", stride)),
                                                pick(rng, i)) + "\n"
        tgt += NOTICE + "IAU_ENGINE6_BIND" + kv((("ctrlr", c), ("qid", q), ("gid", i), ("route", 0), ("ring", 0),
                                                 ("gen", 1), ("engine", e), ("lcore", l), ("nsid", 1),
                                                 ("credits", 896), ("entries", 1024), ("timeout_us", 0)),
                                                pick(bind, i)) + "\n"
    total = sum(n for _, _, n in rows)
    for _ in range(n_ctx):
        host += ("PCIE transport:\n\tpolls:               %d\n\tidle_polls:          %d\n\tcompletions:         %d\n"
                 "\tpcie_stats: polls=%d completions=%d sq_mmio=%d cq_mmio=0\n" % (polls, idle, total, polls, total,
                                                                                    sq_mmio))
    num = lambda d, k: d.get(k) if isinstance(d.get(k), int) else 0
    for i, (c, q, n) in enumerate(rows):
        e, _ = starts[i % len(starts)]
        st = dict((k, 0) for k in ENG_MSTATS)
        st.update(io_fetched=n, flushes=1, sqes_written=n, ssd_db_writes=max(1, n // 8), cqes_consumed=n,
                  cq_db_writes=max(1, n // 8), rec_cpl=n, rec_detached=1, peak_inflight=min(n, 128))
        if "rec_cpl" not in pick(eng, i):
            # member_cq(): one record per consumed CQE (rec_cpl, rec_err_parked, rec_err_final or rec_abort_req), so
            # an error override keeps cqes_consumed == the CQE records (the three-way's SSD leg, P4.8b)
            so = dict(st, **pick(eng, i))
            st["rec_cpl"] = num(so, "cqes_consumed") - sum(num(so, k) for k in CQE_REC)
        tgt += NOTICE + "IAU_ENGINE6_STATS ctrlr=%d qid=%d gid=%d route=0 ring=0 engine=%d" % (c, q, i, e) + kv(
            list(st.items()) + [("inflight", 0), ("parked", 0), ("state", "gone"), ("host_ssd_db", 0)],
            pick(eng, i)) + "\n"
        so, ro = dict(st, **pick(eng, i)), pick(ring, i)
        rec = sum(num(so, k) for k in REC_MEMBER) + sum(num(ro, k) for k in REC_RING)
        rs = dict((k, 0) for k in ENG_RSTATS)
        rs.update(desc_fetched=n + 1, d_slots=n + 1, records_emitted=rec, peak_slots=min(n, 128))
        tgt += NOTICE + "IAU_ENGINE6_RING_END gid=%d ring=0 engine=%d" % (i, e) + kv(
            list(rs.items()) + [("members", 0), ("in_use", 0), ("reserved", 1)], pick(ring, i)) + "\n"
        tgt += NOTICE + "OPC_STATS" + kv((("qid", q), ("reads", n), ("writes", 0), ("other", 0), ("ctrlr", c),
                                          ("fp_done", n)), pick(opc, i)) + "\n"
        hs = dict((k, 0) for k in HOST_QSTATS)
        hs.update(sub_req=n, detached=1)
        host += "IAU_TILE_STATS gid=%d route=0 qid=%d gen=1" % (i, q) + kv(
            list(hs.items()) + [("lost", 0), ("pend_left", 0)], pick(hst, i)) + "\n"
        hrec = ro["records_emitted"] if isinstance(ro.get("records_emitted"), int) else rec
        host += "IAU_TILE_GROUP_END gid=%d" % i + kv((("records", hrec), ("stray", 0), ("polls", 1000),
                                                    ("doorbells", max(1, n // 8)), ("kept", 0)), pick(end, i)) + "\n"
    if peak:
        tgt += "".join(NOTICE + "IAU_ENGINE6_PEAK engine=%d peak_slots=%d\n" % (e, 100 + e) for e, _ in starts)
    return host, tgt


ROWS = [(0, 1, 500), (0, 2, 500)]


def drop_lines(text, needle, count=1):
    out, n = [], 0
    for x in text.splitlines():
        if needle in x and n < count:
            n += 1
            continue
        out.append(x)
    return "\n".join(out) + "\n"


class TileHarness(unittest.TestCase):
    setUp = base.T.setUp
    tearDown = base.T.tearDown
    add = base.T.add
    run_check = base.T.run_check

    def tile(self, pid, rows=ROWS, env="", host=None, tgt=None, cpus="6+7", controllers=1, app_cpus="0", bdev="fastpath",
           mode=6, **over):
        h, t = tile_logs(rows, controllers=controllers, n_ctx=max(controllers, check_l.cpu_count(app_cpus)), **over)
        qpairs = len(rows) // max(controllers, check_l.cpu_count(app_cpus))
        self.add(pid, base.CLEAN + (h if host is None else host(h)), mode=mode, qpairs=qpairs, env=env,
                 tgt_log=t if tgt is None else tgt(t), engine_cpus=cpus, controllers=controllers, app_cpus=app_cpus,
                 bdev=bdev)


class NxTileTest(TileHarness):
    def check(self, cases, ok=()):
        """cases: {pid: reason fragment}; every pid FAILs with its fragment; pids in ok pass."""
        r, o = self.run_check()
        for k in ok:
            self.assertEqual(o[k]["verdict"], "ok", (k, o[k]["reason"]))
        for k, frag in cases.items():
            self.assertEqual(o[k]["verdict"], "FAIL", k)
            self.assertIn(frag, o[k]["reason"], k)
        return o

    def test_clean_points(self):
        """Clean mode 6 points pass: 1 controller x 2 qpairs, 2 controllers x 2 qpairs (qids repeat), 2 app cores,
        DESC_STRIDE=48, no PEAK line, a FLUSH fetched after the detach (flushes 0 + bad_route 1), informational
        raw_waits / peak_slots, expected errors (SPDK_INV_EXPECT_RETRIES=1, or a fault knob with its evidence), other
        opcodes (posted = fp_done + other), bdev null (no fast path: the SSD-posted rule is off)."""
        self.tile("v0")
        self.tile("v1", rows=[(0, 1, 300), (0, 2, 300), (1, 1, 300), (1, 2, 300)], controllers=2)
        self.tile("v2", rows=[(0, 1, 300), (0, 2, 300)], app_cpus="0+1")
        self.tile("v3", env="SPDK_IAU_DESC_STRIDE=48", stride=48)
        self.tile("v4", peak=False)
        self.tile("v5", eng={0: {"flushes": 0}}, ring={0: {"bad_route": 1, "raw_waits": 7, "peak_slots": 999}})
        err = {"io_fetched": 500, "reissues": 3, "sqes_written": 503, "cqes_consumed": 503, "rec_err_parked": 3}
        herr = {"err": 3, "retries": 3, "reissues": 3}
        self.tile("v6", env="SPDK_INV_EXPECT_RETRIES=1", eng={0: err}, hst={0: herr},
                opc={0: {"reads": 503, "fp_done": 503}})
        self.tile("v7", env="IAU_ENG_FAULT_ERR_EVERY=100", eng={0: dict(err, injected=3)}, hst={0: herr},
                opc={0: {"reads": 503, "fp_done": 503}},
                tgt=lambda t: t + NOTICE + "IAU_ENG6_FAULT every=100 status=0x0004\n")
        self.tile("v8", env="IAU_DEV_FAULT_ERR_EVERY=100", eng={1: {"rec_err_final": 1}},
                tgt=lambda t: t + NOTICE + "DEV_FAULT ctrlr=0 every=100 status=0x0004\n"
                + NOTICE + "DEV_FAULT_STATS ctrlr=0 qid=2 every=100 marked=5 posted=5\n")
        self.tile("v9", opc={0: {"reads": 497, "other": 3, "fp_done": 497}})
        self.tile("v10", bdev="null", opc={0: {"fp_done": 0}, 1: {"fp_done": 0}},
                tgt=lambda t: t.replace(" fastpath=1 ", " fastpath=0 "))
        o = self.check({}, ok=["v%d" % i for i in range(11)])
        self.assertEqual((o["v0"]["tile_records"], o["v0"]["host_idle_frac"], o["v0"]["peak_slots"]),
                         ("1002", "0.0100", "101"))
        self.assertEqual(o["v4"]["peak_slots"], "")
        self.assertEqual(o["v1"]["tile_records"], "1204")

    def test_cross_mode(self):
        """Any IAU_TILE_ / IAU_ENGINE6_ line on a non-6 mode FAILs (as NX_ENGINE: "<names> lines on a mode M point"); a
        P3 MD_ENGINE line on mode 6 FAILs; a host-library IAU_TILE_ line in the TARGET log (the target saw
        SPDK_IAU_*) FAILs in any mode."""
        h, t = tile_logs(ROWS)
        self.add("x1", base.CLEAN + "IAU_TILE_QPAIR qid=1 gid=0 route=0 ring=0 gen=1 credits=896 nsid=1 fast=0 tmo_us=0 "
                 "private=1\n", mode=0)
        p3 = base.devmodel(1) + base.engine_tgt([(0, 1, 500), (0, 2, 500)])
        self.add("x2", base.CLEAN + base.host_engine(2, 1000), mode=5, qpairs=2, engine_cpus="6+7",
                 tgt_log=p3 + NOTICE + "IAU_ENGINE6_PEAK engine=0 peak_slots=1\n")
        self.add("x2ok", base.CLEAN + base.host_engine(2, 1000), mode=5, qpairs=2, engine_cpus="6+7", tgt_log=p3)
        self.tile("x3", host=lambda h: h + "MD_ENGINE qid=1 qcfg=0x0000000103800001 nsid=1 credits=896\n")
        self.add("x4", base.CLEAN, mode=0, tgt_log="[x] nvme_iau.c:141: IAU_TILE_OPS tile=1 stride=64 rcons=0 rings=1 "
                 "ring_entries=16384\n")
        self.tile("x5", tgt=lambda t: t + "IAU_TILE_CONFIG_ERROR SPDK_IAU_GROUP=1: group rings are not built yet (P4.8)\n")
        self.add("x6", base.CLEAN + h, mode=4, qpairs=2, tgt_log=t)
        self.check({"x1": "IAU_TILE_QPAIR lines on a mode 0 point",
                    "x2": "IAU_ENGINE6_PEAK lines on a mode 5 point",
                    "x3": "MD_ENGINE lines on a mode 6 point",
                    "x4": "NX_TILE host-library IAU_TILE_OPS lines in the target log",
                    "x5": "NX_TILE host-library IAU_TILE_CONFIG_ERROR lines in the target log",
                    "x6": "on a mode 4 point"}, ok=["x2ok"])

    def test_target_log_missing(self):
        h, _ = tile_logs(ROWS)
        self.add("t1", base.CLEAN + h, mode=6, qpairs=2, engine_cpus="6+7")
        self.check({"t1": "NX_TILE target log missing"})

    def test_ops_line(self):
        """One IAU_TILE_OPS line (the lever's evidence) whose values are the env's (C defaults when unset)."""
        self.tile("o1", host=lambda h: drop_lines(h, "IAU_TILE_OPS"))
        self.tile("o2", env="SPDK_IAU_DESC_STRIDE=48")
        self.tile("o3", ops={"rcons": 1})
        self.tile("o4", env="SPDK_IAU_RCONS=1;SPDK_IAU_RINGS=2;SPDK_IAU_RING_ENTRIES=4096",
                ops={"rcons": 1, "rings": 2, "ring_entries": 4096})
        self.tile("o5", host=lambda h: h + h.splitlines()[0] + "\n")
        self.check({"o1": "NX_TILE IAU_TILE_OPS lines 0, expected 1", "o2": "NX_TILE IAU_TILE_OPS stride=64, expected 48",
                    "o3": "NX_TILE IAU_TILE_OPS rcons=1, expected 0", "o5": "NX_TILE IAU_TILE_OPS lines 2, expected 1"},
                   ok=["o4"])

    def test_bad_lines(self):
        """Each refusal / loss line FAILs: host IAU_TILE_LOST, _RESET_REFUSED, _JOIN_REFUSED, _REFUSED, _CONFIG_ERROR;
        target IAU_ENGINE6_REFUSED, IAU_ENGINE6_BIND_TIMEOUT and the two v6 leak lines at transport destroy."""
        hb = {"b1": "IAU_TILE_LOST qid=1 n=3 reason=drain\n",
              "b2": HERR + "IAU_TILE_RESET_REFUSED qid=1 state=lost (terminal)\n",
              "b3": HERR + "IAU_TILE_JOIN_REFUSED qid=1 credits=896 entries=2752\n",
              "b4": HERR + "IAU_TILE_REFUSED qid=1: shadow doorbells (the host would skip doorbell writes)\n",
              "b5": "IAU_TILE_CONFIG_ERROR SPDK_IAU_DESC_STRIDE=40 is not 64 or 48\n"}
        tb = {"b6": ERROR + "IAU_ENGINE6_REFUSED ctrlr=0 qid=1 gid=0 route=0 rc=-28\n",
              "b7": ERROR + "IAU_ENGINE6_BIND_TIMEOUT ctrlr=0 qid=1 gid=0 route=0: no answer in 1 s\n",
              "b8": ERROR + "IAU tile ring gid=0 ring=0: 1 members still bound at transport destroy; dropping it "
                            "(IAU_ENGINE6_STATS follow)\n",
              "b9": ERROR + "IAU engine 0 stopped with 1 IAU tile rings in its list\n"}
        for pid, line in hb.items():
            self.tile(pid, host=lambda h, line=line: h + line)
        for pid, line in tb.items():
            self.tile(pid, tgt=lambda t, line=line: t + line)
        self.check({"b1": "NX_TILE IAU_TILE_LOST in host log (x1)", "b2": "NX_TILE IAU_TILE_RESET_REFUSED in host log",
                    "b3": "NX_TILE IAU_TILE_JOIN_REFUSED in host log", "b4": "NX_TILE IAU_TILE_REFUSED in host log",
                    "b5": "NX_TILE IAU_TILE_CONFIG_ERROR in host log", "b6": "NX_TILE IAU_ENGINE6_REFUSED in target log",
                    "b7": "NX_TILE IAU_ENGINE6_BIND_TIMEOUT in target log",
                    "b8": "NX_TILE v6 rings still bound at transport destroy in target log",
                    "b9": "NX_TILE engine stopped with v6 rings in target log"})

    def test_line_counts(self):
        """One IAU_TILE_QPAIR / IAU_TILE_STATS / IAU_TILE_GROUP_END per host IO qpair, one IAU_ENGINE6_BIND / _STATS per
        member, IAU_TILE_GROUP once per QPAIR gid, IAU_ENGINE6_RING and RING_END paired."""
        self.tile("c1", host=lambda h: drop_lines(h, "IAU_TILE_QPAIR"))
        self.tile("c2", host=lambda h: drop_lines(h, "IAU_TILE_STATS"))
        self.tile("c3", host=lambda h: drop_lines(h, "IAU_TILE_GROUP_END"))
        self.tile("c4", tgt=lambda t: drop_lines(t, "IAU_ENGINE6_BIND"))
        self.tile("c5", tgt=lambda t: drop_lines(t, "IAU_ENGINE6_STATS"))
        self.tile("c6", tgt=lambda t: drop_lines(t, "IAU_ENGINE6_RING_END"))
        self.tile("c7", host=lambda h: drop_lines(h, "IAU_TILE_GROUP gid"))
        self.check({"c1": "NX_TILE IAU_TILE_QPAIR lines 1, expected 2", "c2": "NX_TILE IAU_TILE_STATS lines 1, expected 2",
                    "c3": "NX_TILE IAU_TILE_GROUP_END lines 1, expected 2",
                    "c4": "NX_TILE IAU_ENGINE6_BIND lines 1, expected 2",
                    "c5": "NX_TILE IAU_ENGINE6_STATS lines 1, expected 2",
                    "c6": "NX_TILE IAU_ENGINE6_RING (gid,ring) [('0', '0'), ('1', '0')] != IAU_ENGINE6_RING_END (gid,ring) [('1', '0')]",
                    "c7": "NX_TILE IAU_TILE_GROUP gids"})

    def test_coverage(self):
        """Member sets: engine (ctrlr,qid) = the IO-qpair set; host (gid,route) = engine member set; host STATS =
        host QPAIR set; engine STATS = BIND set; host QPAIR fields = BIND fields; host rings = engine rings;
        fast= / private= / ring index follow the env."""
        self.tile("k1", bind={1: {"qid": 1}})
        self.tile("k2", tgt=lambda t: t.replace("IAU_ENGINE6_STATS ctrlr=0 qid=2", "IAU_ENGINE6_STATS ctrlr=0 qid=3"))
        self.tile("k3", qp={1: {"gid": 5}}, hst={}, host=lambda h: h.replace("IAU_TILE_GROUP gid=1 ", "IAU_TILE_GROUP gid=5 "))
        self.tile("k4", qp={1: {"credits": 895}})
        self.tile("k5", tgt=lambda t: t.replace("IAU_ENGINE6_STATS ctrlr=0 qid=2 gid=1", "IAU_ENGINE6_STATS ctrlr=0 qid=2 gid=7"))
        self.tile("k6", host=lambda h: h.replace("IAU_TILE_STATS gid=1 route=0 qid=2", "IAU_TILE_STATS gid=1 route=0 qid=9"))
        self.tile("k7", rng={1: {"gid": 8}}, tgt=lambda t: t.replace("IAU_ENGINE6_RING_END gid=1 ", "IAU_ENGINE6_RING_END gid=8 "))
        self.tile("k8", qp={0: {"fast": 1}})
        self.tile("k9", qp={0: {"private": 0}})
        self.tile("k10", qp={0: {"ring": 1}})
        self.tile("k11", grp={0: {"stride": 48}})
        self.check({"k1": "NX_TILE IAU_ENGINE6_BIND (ctrlr,qid) set: duplicate [('0', '1')] missing [('0', '2')]",
                    "k2": "NX_TILE IAU_ENGINE6_STATS (ctrlr,qid) set",
                    "k3": "NX_TILE host (gid,route) [('0', '0'), ('5', '0')] != engine member (gid,route)",
                    "k4": "NX_TILE host QPAIR != engine BIND (qid,ring,gen,credits,nsid) at (gid,route) [('1', '0')]",
                    "k5": "NX_TILE IAU_ENGINE6_STATS (ctrlr,qid,gid,route) != IAU_ENGINE6_BIND:",
                    "k6": "NX_TILE IAU_TILE_STATS (gid,route,qid) != IAU_TILE_QPAIR:",
                    "k7": "NX_TILE engine rings (gid,ring)",
                    "k8": "NX_TILE IAU_TILE_QPAIR fast=1, expected 0",
                    "k9": "NX_TILE private=0, expected 1",
                    "k10": "NX_TILE IAU_TILE_QPAIR ring index 1 >= K=1",
                    "k11": "NX_TILE group/ring stride 48, expected 64"})

    def test_engine_threads(self):
        """Engine threads as NX_ENGINE: engine_cpus non-empty, IAU_ENGINE_START lines on exactly engine_cpus, every
        RING / BIND on a started engine thread, STATS engine = BIND engine, BIND engine = its ring's engine."""
        self.tile("h1", cpus="")
        self.tile("h2", tgt=lambda t: "\n".join(x for x in t.splitlines() if "IAU_ENGINE_START" not in x) + "\n")
        self.tile("h3", starts=((0, 6), (1, 8)))
        self.tile("h4", bind={0: {"lcore": 5}})
        self.tile("h5", rng={0: {"lcore": 5}})
        self.tile("h6", tgt=lambda t: t.replace("IAU_ENGINE6_STATS ctrlr=0 qid=1 gid=0 route=0 ring=0 engine=0",
                                                      "IAU_ENGINE6_STATS ctrlr=0 qid=1 gid=0 route=0 ring=0 engine=1"))
        self.tile("h7", bind={0: {"engine": 1, "lcore": 7}})
        self.check({"h1": "NX_TILE mode 6 point has empty engine_cpus", "h2": "NX_TILE no IAU_ENGINE_START line",
                    "h3": "NX_TILE engine threads on lcores [6, 8], expected [6, 7]",
                    "h4": "NX_TILE IAU_ENGINE6_BIND ctrlr=0 qid=1 engine=0 lcore=5 not a started engine thread",
                    "h5": "NX_TILE IAU_ENGINE6_RING gid=0 ring=0 engine=0 lcore=5 not a started engine thread",
                    "h6": "NX_TILE ctrlr=0 qid=1 STATS engine=1 != BIND engine=0",
                    "h7": "NX_TILE IAU_ENGINE6_BIND ctrlr=0 qid=1 engine=1 is not its ring's engine 0"})

    def test_engine_stats(self):
        """Per member (rev 2 + corrections): every required key present; io_fetched+raw_fetched+reissues ==
        sqes_written == cqes_consumed+dropped_busy; inflight, parked, bad_cid, bad_sqhd, bad_ctrl, host_ssd_db,
        parked_dropped, rec_inval 0; rec_detached 1; rec_err_* only with expected errors (and > 0 with
        SPDK_INV_EXPECT_RETRIES=1); non-fault: rec_timeout, rec_sqdel, rec_ack, rec_abort_req, dropped_busy,
        credit_stalls, sq_full_stalls 0; state=gone; SSD doorbells; SSD fetched/posted == engine sqes/cqes."""
        e = lambda pid, d, **k: self.tile(pid, eng={0: d}, **k)
        e("s1", {"credit_stalls": DROP})
        e("s1b", {"state": DROP})
        e("s2", {"io_fetched": 499})
        e("s3", {"cqes_consumed": 499}, opc={0: {"fp_done": 499}})
        cases = {"s1": "NX_TILE ctrlr=0 qid=1 IAU_ENGINE6_STATS missing credit_stalls",
                 "s1b": "NX_TILE ctrlr=0 qid=1 IAU_ENGINE6_STATS missing state",
                 "s2": "NX_TILE ctrlr=0 qid=1 io_fetched+raw_fetched+reissues 499 != sqes_written 500",
                 "s3": "NX_TILE ctrlr=0 qid=1 sqes_written 500 != cqes_consumed+dropped_busy 499"}
        for i, z in enumerate(("inflight", "parked", "bad_cid", "bad_sqhd", "bad_ctrl", "host_ssd_db", "parked_dropped",
                               "rec_inval")):
            e("z%d" % i, {z: 1})
            cases["z%d" % i] = "NX_TILE ctrlr=0 qid=1 %s=1" % z
        e("s4", {"rec_detached": 0})
        e("s5", {"rec_err_parked": 2})
        e("s6", {"rec_err_final": 1})
        e("s7", {}, env="SPDK_INV_EXPECT_RETRIES=1")
        cases.update({"s4": "NX_TILE ctrlr=0 qid=1 rec_detached=0, expected 1",
                      "s5": "NX_TILE ctrlr=0 qid=1 rec_err_parked+rec_err_final=2 without expected errors",
                      "s6": "NX_TILE ctrlr=0 qid=1 rec_err_parked+rec_err_final=1 without expected errors",
                      "s7": "NX_TILE SPDK_INV_EXPECT_RETRIES=1 but rec_err_parked+rec_err_final total 0"})
        for i, z in enumerate(("rec_timeout", "rec_sqdel", "rec_ack", "rec_abort_req", "credit_stalls",
                               "sq_full_stalls")):
            e("n%d" % i, {z: 1})
            cases["n%d" % i] = "NX_TILE ctrlr=0 qid=1 %s=1 on a non-fault point" % z
        e("n6", {"dropped_busy": 1, "cqes_consumed": 499}, opc={0: {"fp_done": 499}})
        cases["n6"] = "NX_TILE ctrlr=0 qid=1 dropped_busy=1 on a non-fault point"
        e("s8", {"state": "stopped"})
        e("s9", {"ssd_db_writes": 0})
        e("s10", {}, opc={0: {"reads": 499}})
        e("s11", {}, opc={0: {"fp_done": 499}})
        e("s12", {}, tgt=lambda t: drop_lines(t, "OPC_STATS qid=1"))
        e("s13", {}, tgt=lambda t: t + "IAU_STATS qid=1 fetched=1 emitted=1 flush_n=1 flush_t=0 credits_in_use=0\n")
        cases.update({"s8": "NX_TILE ctrlr=0 qid=1 state=stopped, expected gone",
                      "s9": "NX_TILE ctrlr=0 qid=1 IOs without SSD doorbell writes",
                      "s10": "NX_TILE ctrlr=0 qid=1 SSD fetched 499 != engine sqes_written 500",
                      "s11": "NX_TILE ctrlr=0 qid=1 SSD posted 499 != engine cqes_consumed 500",
                      "s12": "NX_TILE ctrlr=0 qid=1 has no OPC_STATS line with ctrlr= and fp_done=",
                      "s13": "NX_TILE legacy IAU_STATS lines on a mode 6 point"})
        self.check(cases)

    def test_ring_end(self):
        """RING_END: every key present; bad_db, bad_kind, r_overflow always 0 (fault points too: PerfFaultP412Test);
        orphan_io, orphan_ack, stale_gen 0 on non-fault points; raw_waits / peak_slots informational (clean test)."""
        cases = {}
        self.tile("r1", ring={0: {"r_overflow": DROP}})
        cases["r1"] = "NX_TILE gid=0 ring=0 IAU_ENGINE6_RING_END missing r_overflow"
        for i, z in enumerate(("bad_db", "bad_kind", "r_overflow")):
            self.tile("ra%d" % i, ring={0: {z: 1}})
            cases["ra%d" % i] = "NX_TILE gid=0 ring=0 %s=1" % z
        for i, z in enumerate(("orphan_io", "orphan_ack", "stale_gen")):
            self.tile("rn%d" % i, ring={0: {z: 1}})
            cases["rn%d" % i] = "NX_TILE gid=0 ring=0 %s=1 on a non-fault point" % z
        self.check(cases)

    def test_host_stats(self):
        """Host STATS: the NVME_IAU_QSTATS keys + lost + pend_left present; lost 0, pend_left 0, detached 1 (one
        R_DETACHED per route), err / retries only with expected errors; GROUP_END keys present and stray 0."""
        h = lambda pid, d, **k: self.tile(pid, hst={1: d}, **k)
        h("q1", {"pend_left": DROP})
        h("q1b", {"rejoins": DROP})
        h("q2", {"lost": 1})
        h("q3", {"pend_left": 2})
        h("q4", {"detached": 0})
        h("q5", {"err": 1})
        h("q6", {"retries": 1})
        self.tile("g1", end={1: {"stray": DROP}})
        self.tile("g2", end={1: {"stray": 1}})
        self.check({"q1": "NX_TILE qid=2 gid=1 route=0 IAU_TILE_STATS missing pend_left",
                    "q1b": "NX_TILE qid=2 gid=1 route=0 IAU_TILE_STATS missing rejoins",
                    "q2": "NX_TILE qid=2 gid=1 route=0 lost=1", "q3": "NX_TILE qid=2 gid=1 route=0 pend_left=2",
                    "q4": "NX_TILE qid=2 gid=1 route=0 detached=0, expected 1",
                    "q5": "NX_TILE qid=2 gid=1 route=0 err=1 retries=0 without expected errors",
                    "q6": "NX_TILE qid=2 gid=1 route=0 err=0 retries=1 without expected errors",
                    "g1": "NX_TILE gid=1 IAU_TILE_GROUP_END missing stray", "g2": "NX_TILE gid=1 stray=1"})

    def test_three_way_records(self):
        """Exactly once, host == engine: the host records (per gid, its last GROUP_END) == the sum of RING_END
        records_emitted, and > 0."""
        self.tile("w1", end={0: {"records": 500}})
        self.tile("w2", ring={0: {"records_emitted": 502}}, end={0: {"records": 501}})
        self.tile("w3", rows=[(0, 1, 0), (0, 2, 0)], end={0: {"records": 0}, 1: {"records": 0}},
                ring={0: {"records_emitted": 0}, 1: {"records_emitted": 0}})
        self.tile("w4", end={0: {"records": 0}, 1: {"records": 0}})                  # host 0, engine N
        self.tile("w5", ring={0: {"records_emitted": 0}, 1: {"records_emitted": 0}}, end={0: {"records": 501}, 1: {"records": 501}})
        self.check({"w1": "NX_TILE host records 1001 != engine records_emitted 1002",
                    "w2": "NX_TILE host records 1002 != engine records_emitted 1003",
                    "w3": "NX_TILE zero records (zero-IO point)",
                    "w4": "NX_TILE host records 0 != engine records_emitted 1002",
                    "w5": "NX_TILE host records 1002 != engine records_emitted 0"})

    def test_fault_knob_evidence(self):
        """A fault knob's evidence line without ITS env (the knob on silently) FAILs; the other knob's env does not
        cover it."""
        eng = lambda t: t + NOTICE + "IAU_ENG6_FAULT every=100 status=0x0004\n"
        dev = lambda t: t + NOTICE + "DEV_FAULT ctrlr=0 every=100 status=0x0004\n"
        self.tile("f1", tgt=eng)
        self.tile("f2", tgt=dev)
        self.tile("f3", tgt=lambda t: t + NOTICE + "DEV_FAULT_STATS ctrlr=0 qid=1 every=100 marked=0 posted=0\n")
        self.tile("f4", tgt=eng, env="IAU_DEV_FAULT_ERR_EVERY=100")
        self.tile("f5", tgt=dev, env="IAU_ENG_FAULT_ERR_EVERY=100")
        self.check({"f1": "NX_TILE fault knob line IAU_ENG6_FAULT without an IAU_ENG_FAULT_* env",
                    "f2": "NX_TILE fault knob line DEV_FAULT without an IAU_DEV_FAULT_* env",
                    "f3": "NX_TILE fault knob line DEV_FAULT_STATS without an IAU_DEV_FAULT_* env",
                    "f4": "NX_TILE fault knob line IAU_ENG6_FAULT without an IAU_ENG_FAULT_* env",
                    "f5": "NX_TILE fault knob line DEV_FAULT without an IAU_DEV_FAULT_* env"})

    def test_tile_knob_modes(self):
        """I1: a v6 host knob (SPDK_IAU_GROUP/_FAST/_RINGS/_RING_ENTRIES/_DESC_STRIDE/_RCONS) on a non-6 point, or
        SPDK_IAU_S2 on any mode but 0, FAILs: a mistyped I1v6n48 mode must not run I1 and pass."""
        self.add("m4_stride48", base.CLEAN, mode=4, env="SPDK_IAU_DESC_STRIDE=48")
        self.add("m0_rcons", base.CLEAN, env="SPDK_IAU_RCONS=1")
        self.add("m5_group", base.CLEAN + base.host_engine(2, 1000), mode=5, qpairs=2, engine_cpus="6+7",
                 env="SPDK_IAU_GROUP=1", tgt_log=base.devmodel(1) + base.engine_tgt([(0, 1, 500), (0, 2, 500)]))
        self.add("m0_s2", base.CLEAN, env="SPDK_IAU_S2=1")
        self.add("m4_s2", base.CLEAN, mode=4, env="SPDK_IAU_S2=1")
        self.tile("m6_s2", env="SPDK_IAU_S2=1")
        self.add("m0_rings_fast", base.CLEAN, env="SPDK_IAU_RINGS=2;SPDK_IAU_FAST=1;SPDK_IAU_RING_ENTRIES=4096")
        o = self.check({"m4_stride48": "NX_TILE v6 knob on a mode 4 point: SPDK_IAU_DESC_STRIDE",
                        "m0_rcons": "NX_TILE v6 knob on a mode 0 point: SPDK_IAU_RCONS",
                        "m5_group": "NX_TILE v6 knob on a mode 5 point: SPDK_IAU_GROUP",
                        "m4_s2": "NX_TILE v6 knob on a mode 4 point: SPDK_IAU_S2",
                        "m6_s2": "NX_TILE v6 knob on a mode 6 point: SPDK_IAU_S2",
                        "m0_rings_fast": "NX_TILE v6 knob on a mode 0 point: SPDK_IAU_FAST,SPDK_IAU_RINGS,"
                                         "SPDK_IAU_RING_ENTRIES",
                        # P4.12: SPDK_IAU_S2 belongs on mode 0, but its evidence is NX_S2's (no IAU_S2_OPS: FAIL there)
                        "m0_s2": "NX_S2 IAU_S2_OPS lines 0, expected 1"})
        self.assertNotIn("v6 knob", o["m0_s2"]["reason"])

    def test_knob_evidence(self):
        """I2: errors are allowed by a fault knob only with its evidence. IAU_ENG_FAULT_ERR_EVERY: exactly one
        IAU_ENG6_FAULT line with that every=, sum injected > 0 and sum rec_err_* > 0. IAU_DEV_FAULT_ERR_EVERY[_C<k>]:
        a DEV_FAULT ctrlr=k line (every= the effective value) for every controller it applies to and none other, sum
        DEV_FAULT_STATS marked > 0. Any other IAU_* key allows nothing."""
        err = {"io_fetched": 500, "reissues": 3, "sqes_written": 503, "cqes_consumed": 503, "rec_err_parked": 3,
               "injected": 3}
        herr = {"err": 3, "retries": 3, "reissues": 3}
        opc = {0: {"reads": 503, "fp_done": 503}}
        line = lambda every: (lambda t: t + NOTICE + "IAU_ENG6_FAULT every=%d status=0x0004\n" % every)
        e = lambda pid, env="IAU_ENG_FAULT_ERR_EVERY=100", d=err, **k: self.tile(pid, env=env, eng={0: d}, hst={0: herr},
                                                                                 opc=opc, **k)
        e("e_ok", tgt=line(100))
        e("e_noline")
        e("e_two", tgt=lambda t: line(100)(line(100)(t)))
        e("e_every", tgt=line(50))
        e("e_noinj", d=dict(err, injected=0), tgt=line(100))
        self.tile("e_noerr", env="IAU_ENG_FAULT_ERR_EVERY=100", eng={0: {"injected": 3}}, tgt=line(100))
        e("knob_off", env="IAU_ENG_FAULT_ERR_EVERY=0")
        e("e_sc_only", env="IAU_ENG_FAULT_ERR_SC=4")
        e("chan", env="IAU_DEV_CHANNELS=64")
        dl = lambda c, every=100: NOTICE + "DEV_FAULT ctrlr=%d every=%d status=0x0004\n" % (c, every)
        ds = lambda c, marked=5: NOTICE + "DEV_FAULT_STATS ctrlr=%d qid=1 every=100 marked=%d posted=%d\n" % (c, marked, marked)
        d = lambda pid, env="IAU_DEV_FAULT_ERR_EVERY=100", lines="", **k: self.tile(
            pid, env=env, eng={0: {"rec_err_final": 1}}, tgt=lambda t: t + lines, **k)
        d("d_ok", lines=dl(0) + ds(0))
        d("d_noline", lines=ds(0))
        d("d_every", lines=dl(0, 10) + ds(0))
        d("d_nomark", lines=dl(0) + ds(0, 0))
        rows2 = [(0, 1, 300), (0, 2, 300), (1, 1, 300), (1, 2, 300)]
        d("d_c1_ok", env="IAU_DEV_FAULT_ERR_EVERY_C1=50", lines=dl(1, 50) + ds(1), rows=rows2, controllers=2)
        d("d_c1_extra", env="IAU_DEV_FAULT_ERR_EVERY_C1=50", lines=dl(0, 50) + dl(1, 50) + ds(1), rows=rows2, controllers=2)
        d("d_c1_miss", env="IAU_DEV_FAULT_ERR_EVERY_C1=50", lines=dl(0, 50) + ds(0), rows=rows2, controllers=2)
        d("d_over", env="IAU_DEV_FAULT_ERR_EVERY=100;IAU_DEV_FAULT_ERR_EVERY_C1=0", lines=dl(0) + ds(0), rows=rows2,
          controllers=2)
        d("d_off", env="IAU_DEV_FAULT_ERR_EVERY=0")
        self.check({"e_noline": "NX_TILE IAU_ENG_FAULT_ERR_EVERY=100: IAU_ENG6_FAULT lines with every=100: 0, expected 1",
                    "e_two": "NX_TILE IAU_ENG_FAULT_ERR_EVERY=100: IAU_ENG6_FAULT lines with every=100: 2, expected 1",
                    "e_every": "NX_TILE IAU_ENG_FAULT_ERR_EVERY=100: IAU_ENG6_FAULT lines with every=100: 0, expected 1",
                    "e_noinj": "NX_TILE IAU_ENG_FAULT_ERR_EVERY=100 but injected total 0",
                    "e_noerr": "NX_TILE IAU_ENG_FAULT_ERR_EVERY=100 but rec_err_parked+rec_err_final total 0",
                    "knob_off": "NX_TILE ctrlr=0 qid=1 rec_err_parked+rec_err_final=3 without expected errors",
                    "e_sc_only": "NX_TILE ctrlr=0 qid=1 rec_err_parked+rec_err_final=3 without expected errors",
                    "chan": "NX_TILE ctrlr=0 qid=1 rec_err_parked+rec_err_final=3 without expected errors",
                    "d_noline": "NX_TILE IAU_DEV_FAULT_ERR_EVERY: DEV_FAULT (ctrlr,every) [] != expected [(0, 100)]",
                    "d_every": "NX_TILE IAU_DEV_FAULT_ERR_EVERY: DEV_FAULT (ctrlr,every) [(0, 10)] != expected [(0, 100)]",
                    "d_nomark": "NX_TILE IAU_DEV_FAULT_ERR_EVERY but DEV_FAULT_STATS marked total 0",
                    "d_c1_extra": "NX_TILE IAU_DEV_FAULT_ERR_EVERY: DEV_FAULT (ctrlr,every) [(0, 50), (1, 50)] != expected [(1, 50)]",
                    "d_c1_miss": "NX_TILE IAU_DEV_FAULT_ERR_EVERY: DEV_FAULT (ctrlr,every) [(0, 50)] != expected [(1, 50)]",
                    "d_off": "NX_TILE IAU_DEV_FAULT_ERR_EVERY but DEV_FAULT_STATS marked total 0"},
                   ok=["e_ok", "d_ok", "d_c1_ok", "d_over"])
        o = self.run_check()[1]
        self.assertIn("without expected errors", o["knob_off"]["reason"])
        self.assertIn("IAU_ENG6_FAULT lines with every=0: 0, expected 1", o["knob_off"]["reason"])
        self.assertIn("without expected errors", o["d_noline"]["reason"])

    def test_perf_fault_needs_evidence(self):
        """I2 (since P4.12, which made PERF_FAULT_CONFIG the evidence): SPDK_PERF_FAULT=1 without perf's fault evidence
        line FAILs (any mode) instead of turning tripwires off; SPDK_PERF_FAULT=0 is no fault point (its tripwires
        FAIL)."""
        self.tile("pf6", env="SPDK_PERF_FAULT=1")
        self.add("pf0", base.CLEAN, env="SPDK_PERF_FAULT=1")
        self.tile("pf_zero", env="SPDK_PERF_FAULT=0", eng={0: {"rec_timeout": 1}})
        self.tile("pf_zero_ring", env="SPDK_PERF_FAULT=0", ring={0: {"orphan_io": 1}})
        self.add("pf_zero_ok", base.CLEAN, env="SPDK_PERF_FAULT=0")
        self.check({"pf6": "SPDK_PERF_FAULT=1 without perf's fault evidence line",
                    "pf0": "SPDK_PERF_FAULT=1 without perf's fault evidence line",
                    "pf_zero": "NX_TILE ctrlr=0 qid=1 rec_timeout=1 on a non-fault point",
                    "pf_zero_ring": "NX_TILE gid=0 ring=0 orphan_io=1 on a non-fault point"}, ok=["pf_zero_ok"])

    def test_boundaries(self):
        """M1: the direction of every count / equality rule is pinned (both sides of each comparison FAIL)."""
        dup = lambda needle: (lambda x: x + next(l for l in x.splitlines() if needle in l) + "\n")
        self.tile("b_det2", hst={0: {"detached": 2}})
        self.tile("b_rdet2", eng={0: {"rec_detached": 2}})
        self.tile("b_flushed", eng={0: {"state": "flushed"}})
        self.tile("b_other_post", opc={0: {"reads": 497, "other": 3, "fp_done": 500}})
        self.tile("b_other_fetch", opc={0: {"reads": 500, "other": 3, "fp_done": 497}})
        self.tile("b_dup_end", host=dup("IAU_TILE_GROUP_END gid=0"))
        self.tile("b_stray_first", host=lambda h: h.replace(
            "IAU_TILE_GROUP_END gid=0 ", "IAU_TILE_GROUP_END gid=0 records=300 stray=1 polls=1 doorbells=1 kept=0\n"
            "IAU_TILE_GROUP_END gid=0 "))
        self.tile("b_one_thread", tgt=lambda t: drop_lines(t, "IAU_ENGINE_START engine=1"))
        self.tile("b_many_qpair", host=dup("IAU_TILE_QPAIR qid=1"))
        self.tile("b_many_hstats", host=dup("IAU_TILE_STATS gid=0"))
        self.tile("b_many_bind", tgt=dup("IAU_ENGINE6_BIND ctrlr=0 qid=1"))
        self.tile("b_many_estats", tgt=dup("IAU_ENGINE6_STATS ctrlr=0 qid=1"))
        self.tile("b_end_noring", tgt=lambda t: drop_lines(t, "IAU_ENGINE6_RING gid=0"))
        extra = lambda kind: (lambda t: t + next(l for l in t.splitlines() if "IAU_ENGINE6_%s ctrlr=0 qid=2" % kind in l)
                              .replace("qid=2 gid=1", "qid=3 gid=9") + "\n")
        self.tile("b_eng_member", tgt=lambda t: extra("STATS")(extra("BIND")(t)))
        self.tile("b_eng_stats_only", tgt=extra("STATS"))
        self.tile("b_zero_qpair", host=lambda h: "\n".join(l for l in h.splitlines() if "IAU_TILE_QPAIR" not in l) + "\n")
        self.check({"b_det2": "NX_TILE qid=1 gid=0 route=0 detached=2, expected 1",
                    "b_rdet2": "NX_TILE ctrlr=0 qid=1 rec_detached=2, expected 1",
                    "b_flushed": "NX_TILE ctrlr=0 qid=1 state=flushed, expected gone",
                    "b_other_post": "NX_TILE ctrlr=0 qid=1 SSD posted 503 != engine cqes_consumed 500",
                    "b_other_fetch": "NX_TILE ctrlr=0 qid=1 SSD fetched 503 != engine sqes_written 500",
                    "b_dup_end": "NX_TILE IAU_TILE_GROUP_END lines 3, expected 2",
                    "b_stray_first": "NX_TILE gid=0 stray=1",
                    "b_one_thread": "NX_TILE engine threads on lcores [6], expected [6, 7]",
                    "b_many_qpair": "NX_TILE IAU_TILE_QPAIR lines 3, expected 2",
                    "b_many_hstats": "NX_TILE IAU_TILE_STATS lines 3, expected 2",
                    "b_many_bind": "NX_TILE IAU_ENGINE6_BIND lines 3, expected 2",
                    "b_many_estats": "NX_TILE IAU_ENGINE6_STATS lines 3, expected 2",
                    "b_end_noring": "NX_TILE IAU_ENGINE6_RING (gid,ring) [('1', '0')] != IAU_ENGINE6_RING_END (gid,ring) [('0', '0'), ('1', '0')]",
                    "b_eng_member": "NX_TILE host (gid,route) [('0', '0'), ('1', '0')] != engine member (gid,route) [('0', '0'), ('1', '0'), ('9', '0')]",
                    "b_eng_stats_only": "NX_TILE IAU_ENGINE6_STATS (ctrlr,qid,gid,route) != IAU_ENGINE6_BIND:",
                    "b_zero_qpair": "NX_TILE IAU_TILE_QPAIR lines 0, expected 2"})

    def test_teardown_tripwires(self):
        """M2 (non-fault points): every FLUSH / REISSUE / RELEASE the host wrote fetched once (P4.8b I2: flushes +
        releases + reissues + bad_route == BIND + host dispositions, exact); RING_END
        members == in_use == 0; host aborted / timeouts / ctrl 0; no ring drop, failed remap or failed Delete I/O CQ;
        the record identity records_emitted == member record counters + orphan_io + orphan_ack (exact while
        stale_gen == 0)."""
        self.tile("t_flush0", eng={0: {"flushes": 0}})
        self.tile("t_flush2", ring={0: {"bad_route": 1}})
        self.tile("t_members", ring={0: {"members": 1}})
        self.tile("t_inuse", ring={0: {"in_use": 2}})
        for z in ("aborted", "timeouts", "ctrl"):
            self.tile("t_h_" + z, hst={0: {z: 1}})
        self.tile("t_drop", tgt=lambda t: t + NOTICE + "IAU tile ring gid=0 ring=0: region removed; dropping the ring "
                "(1 members, emit=false)\n")
        self.tile("t_remap", tgt=lambda t: t + ERROR + "IAU tile ring gid=0 ring=0: remap to ctrlr=0 qid=1 failed (-14)\n")
        self.tile("t_delcq", host=lambda h: h + HERR + "IAU tile: Delete I/O CQ failed (-5)\n")
        self.tile("t_ident", ring={0: {"records_emitted": 502}}, end={0: {"records": 502}})
        self.tile("t_ident_lo", ring={0: {"records_emitted": 500}}, end={0: {"records": 500}})
        # host dispositions written (4 PARKED records: 3 REISSUE, 1 RELEASE, fetched by the live member) and the FLUSH
        # fetched after the detach (bad_route 1): exact, P4.8b I2
        err = {"io_fetched": 500, "reissues": 3, "sqes_written": 503, "cqes_consumed": 503, "rec_err_parked": 4,
               "releases": 1, "flushes": 0}
        herr = {"err": 4, "retries": 3, "reissues": 3, "releases": 1}
        self.tile("t_disp_ok", env="SPDK_INV_EXPECT_RETRIES=1", eng={0: err}, ring={0: {"bad_route": 1}}, hst={0: herr},
                opc={0: {"reads": 503, "fp_done": 503}})
        self.tile("t_disp_none", env="SPDK_INV_EXPECT_RETRIES=1", eng={0: dict(err, releases=0)}, hst={0: herr},
                opc={0: {"reads": 503, "fp_done": 503}})
        self.check({"t_flush0": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 0 != BIND 1 + host dispositions 0",
                    "t_flush2": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 2 != BIND 1 + host dispositions 0",
                    "t_members": "NX_TILE gid=0 ring=0 members=1 on a non-fault point",
                    "t_inuse": "NX_TILE gid=0 ring=0 in_use=2 on a non-fault point",
                    "t_h_aborted": "NX_TILE qid=1 gid=0 route=0 aborted=1 on a non-fault point",
                    "t_h_timeouts": "NX_TILE qid=1 gid=0 route=0 timeouts=1 on a non-fault point",
                    "t_h_ctrl": "NX_TILE qid=1 gid=0 route=0 ctrl=1 on a non-fault point",
                    "t_drop": "NX_TILE v6 ring dropped in target log (x1)",
                    "t_remap": "NX_TILE v6 ring remap failed in target log (x1)",
                    "t_delcq": "NX_TILE host Delete I/O CQ failed in host log (x1)",
                    "t_ident": "NX_TILE gid=0 ring=0 records_emitted 502 != member records + orphans 501",
                    "t_ident_lo": "NX_TILE gid=0 ring=0 records_emitted 500 != member records + orphans 501",
                    "t_disp_none": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 3 != BIND 1 + host "
                                   "dispositions 4"}, ok=["t_disp_ok"])

    def test_peak_lines(self):
        """M7: at most one IAU_ENGINE6_PEAK line per engine (printed once, at the engine's stop)."""
        self.tile("p_dup", tgt=lambda t: t + NOTICE + "IAU_ENGINE6_PEAK engine=0 peak_slots=7\n")
        self.check({"p_dup": "NX_TILE IAU_ENGINE6_PEAK lines for engine 0: 2 (at most one)"})

    def test_posted_fastpath_gate(self):
        """M3: fp_done is 0 without the fast path (bdev null|delay): the SSD-posted rule is off there, in NX_TILE and in
        the P3 NX_ENGINE; with the fast path it holds (a fast-path point with fp_done short FAILs)."""
        rows = [(0, 1, 500), (0, 2, 500)]
        p3 = base.engine_tgt(rows).replace("fp_done=500", "fp_done=0")
        self.add("g_p3_null", base.CLEAN + base.host_engine(2, 1000), mode=5, qpairs=2, engine_cpus="6+7", bdev="null",
                 tgt_log=base.devmodel(1, fastpath=0) + p3)
        self.add("g_p3_fast", base.CLEAN + base.host_engine(2, 1000), mode=5, qpairs=2, engine_cpus="6+7",
                 tgt_log=base.devmodel(1) + p3)
        self.tile("g_tile_fast", opc={0: {"fp_done": 0}})
        self.check({"g_p3_fast": "NX_ENGINE ctrlr=0 qid=1 SSD posted 0 != engine cqes 500",
                    "g_tile_fast": "NX_TILE ctrlr=0 qid=1 SSD posted 0 != engine cqes_consumed 500"}, ok=["g_p3_null"])

    def test_qpairs_over_controllers(self):
        """3 app cores x 1 qpair over 2 controllers: 3 IO qpairs cannot split evenly, the (ctrlr,qid) sets are undefined."""
        self.tile("u1", rows=[(0, 1, 100), (1, 1, 100), (0, 2, 100)], controllers=2, app_cpus="0-2")
        self.check({"u1": "NX_TILE IO qpairs 3 not divisible over 2 controllers"})

    def test_devmodel_required_on_mode6(self):
        self.tile("d1", tgt=lambda t: "\n".join(x for x in t.splitlines() if "DEV_MODEL" not in x) + "\n")
        self.check({"d1": "DEV_MODEL lines 0, expected 1"})


class PerfFaultP412Test(unittest.TestCase):
    """The P4.12 path, in process: P4.12 sets check_l.TILE_PERF_FAULT_EVIDENCE to perf's fault evidence line; a fault
    point is then SPDK_PERF_FAULT=1 AND that line, and only a fault point relaxes the fault-only tripwires (the
    every-point ones, bad_db / bad_kind / r_overflow, stay). The evidence line here is a stand-in."""
    EVID = "PERF_FAULT_P412_STANDIN aborts=1 timeouts=1"

    def setUp(self):
        self.saved = check_l.TILE_PERF_FAULT_EVIDENCE
        check_l.TILE_PERF_FAULT_EVIDENCE = re.compile(r"PERF_FAULT_P412_STANDIN\b")

    def tearDown(self):
        check_l.TILE_PERF_FAULT_EVIDENCE = self.saved

    def reasons(self, env, evidence=True, rows=ROWS, **over):
        h, t = tile_logs(rows, **over)
        hl = [x.strip() for x in (base.CLEAN + h).splitlines()] + ([self.EVID] if evidence else [])
        return check_l.check_tile(hl, 6, [x.strip() for x in t.splitlines()], "tgt.log", len(rows), "6+7", 1, env, {})

    FAULT = dict(eng={0: {"rec_timeout": 1, "rec_sqdel": 2, "rec_ack": 1, "rec_abort_req": 1, "dropped_busy": 2,
                          "cqes_consumed": 498, "credit_stalls": 1, "sq_full_stalls": 1, "flushes": 0}},
                 ring={0: {"orphan_io": 1, "orphan_ack": 1, "members": 1, "in_use": 1}},
                 hst={0: {"aborted": 3, "timeouts": 1, "ctrl": 1}}, opc={0: {"fp_done": 498}})

    def test_fault_point_relaxes(self):
        self.assertEqual(self.reasons({"SPDK_PERF_FAULT": "1"}, **self.FAULT), [])

    def test_fault_point_teardown_lines(self):
        """A fault point (a region removal, a disconnect) may drop a ring, fail a remap or a host Delete I/O CQ."""
        h, t = tile_logs(ROWS)
        hl = [x.strip() for x in (base.CLEAN + h).splitlines()] + [self.EVID, HERR + "IAU tile: Delete I/O CQ failed (-5)"]
        tl = [x.strip() for x in t.splitlines()] + [
            NOTICE + "IAU tile ring gid=0 ring=0: region removed; dropping the ring (1 members, emit=false)",
            ERROR + "IAU tile ring gid=1 ring=0: remap to ctrlr=0 qid=2 failed (-14)"]
        self.assertEqual(check_l.check_tile(hl, 6, tl, "tgt.log", 2, "6+7", 1, {"SPDK_PERF_FAULT": "1"}, {}), [])
        r = check_l.check_tile(hl[:-2] + hl[-1:], 6, tl, "tgt.log", 2, "6+7", 1, {}, {})
        self.assertIn("NX_TILE v6 ring dropped in target log (x1)", r)
        self.assertIn("NX_TILE v6 ring remap failed in target log (x1)", r)
        self.assertIn("NX_TILE host Delete I/O CQ failed in host log (x1)", r)

    def test_fault_needs_env_and_evidence(self):
        r = self.reasons({"SPDK_PERF_FAULT": "1"}, evidence=False, **self.FAULT)
        self.assertIn("NX_TILE SPDK_PERF_FAULT=1 without perf's fault evidence line", r)
        self.assertIn("NX_TILE ctrlr=0 qid=1 rec_timeout=1 on a non-fault point", r)
        r = self.reasons({}, **self.FAULT)
        self.assertIn("NX_TILE perf fault evidence line without SPDK_PERF_FAULT=1", r)
        self.assertIn("NX_TILE ctrlr=0 qid=1 rec_timeout=1 on a non-fault point", r)
        r = self.reasons({"SPDK_PERF_FAULT": "0"}, **self.FAULT)
        self.assertIn("NX_TILE gid=0 ring=0 orphan_io=1 on a non-fault point", r)

    def test_every_point_tripwires_on_fault_points(self):
        for z in ("bad_db", "bad_kind", "r_overflow"):
            r = self.reasons({"SPDK_PERF_FAULT": "1"}, ring={0: {z: 1}})
            self.assertIn("NX_TILE gid=0 ring=0 %s=1" % z, r)

    def test_record_identity_counts_orphans_and_stale(self):
        """records_emitted = member record counters + orphan_io + orphan_ack, exactly while stale_gen == 0; a stale
        incarnation's IO / RAW / ABORT_* gets a record counted in stale_gen only, so with stale_gen > 0 the excess is
        0..stale_gen (stale REISSUE / RELEASE / FLUSH count stale_gen with no record)."""
        f = {"SPDK_PERF_FAULT": "1"}
        self.assertEqual(self.reasons(f, ring={0: {"orphan_io": 2, "orphan_ack": 1}}), [])
        self.assertEqual(self.reasons(f, ring={0: {"stale_gen": 3, "records_emitted": 503}}, end={0: {"records": 503}}), [])
        self.assertEqual(self.reasons(f, ring={0: {"stale_gen": 3, "records_emitted": 501}}, end={0: {"records": 501}}), [])
        r = self.reasons(f, ring={0: {"stale_gen": 3, "records_emitted": 505}}, end={0: {"records": 505}})
        self.assertIn("NX_TILE gid=0 ring=0 records_emitted 505 - member records + orphans 501 not in 0..stale_gen 3", r)
        r = self.reasons(f, ring={0: {"stale_gen": 3, "records_emitted": 500}}, end={0: {"records": 500}})
        self.assertIn("NX_TILE gid=0 ring=0 records_emitted 500 - member records + orphans 501 not in 0..stale_gen 3", r)

    def test_default_is_before_p412(self):
        check_l.TILE_PERF_FAULT_EVIDENCE = None
        r = self.reasons({"SPDK_PERF_FAULT": "1"}, **self.FAULT)
        self.assertIn("NX_TILE SPDK_PERF_FAULT before P4.12 (nothing reads it yet)", r)
        self.assertIn("NX_TILE ctrlr=0 qid=1 rec_timeout=1 on a non-fault point", r)


class TileRecordsTest(unittest.TestCase):
    def test_group_end_cumulative(self):
        """A group's records= is cumulative and printed at every member's leave (a shared group, P4.8): the last
        (largest) per gid counts, not the sum of its lines; the engine side sums RING_END lines (one per ring
        incarnation)."""
        h = ["IAU_TILE_GROUP_END gid=0 records=300 stray=0 polls=1 doorbells=1 kept=0",
             "IAU_TILE_GROUP_END gid=0 records=600 stray=0 polls=2 doorbells=2 kept=0",
             "xIAU_TILE_GROUP_END gid=1 records=10 stray=0 polls=1 doorbells=1 kept=0"]
        t = [NOTICE + "IAU_ENGINE6_RING_END gid=0 ring=0 engine=0 records_emitted=250 bad_db=0",
             NOTICE + "IAU_ENGINE6_RING_END gid=0 ring=1 engine=1 records_emitted=350 bad_db=0",
             NOTICE + "IAU_ENGINE6_RING_END gid=1 ring=0 engine=0 records_emitted=10"]
        self.assertEqual(check_l.tile_records(h, t), (610, 610))


class HostIdleTest(TileHarness):
    """A16: perf's idle_polls / polls over its PCIE transport blocks, printed for every point (host_idle_frac)."""

    def test_function(self):
        blk = lambda p, i: ["PCIE transport:", "polls:               %d" % p, "idle_polls:          %d" % i]
        self.assertAlmostEqual(check_l.host_idle_frac(blk(1000, 10) + blk(1000, 30)), 0.02)
        self.assertIsNone(check_l.host_idle_frac(["Total : 1 IOPS"]))
        self.assertIsNone(check_l.host_idle_frac(blk(0, 0)))
        self.assertAlmostEqual(check_l.host_idle_frac(blk(400, 400)), 1.0)

    def test_column_every_mode(self):
        blk = "PCIE transport:\n\tpolls:               2000\n\tidle_polls:          100\n"
        self.add("i0", base.CLEAN + blk)
        self.add("i4", base.CLEAN + blk + "\tpcie_stats: polls=2000 completions=10 sq_mmio=1 cq_mmio=0\n", mode=4)
        self.add("in", base.CLEAN)
        r, o = self.run_check()
        self.assertEqual((o["i0"]["host_idle_frac"], o["i4"]["host_idle_frac"], o["in"]["host_idle_frac"]),
                         ("0.0500", "0.0500", ""))
        self.assertEqual(o["i0"]["verdict"], "ok", o["i0"]["reason"])
        header = r.stdout.splitlines()[0].split(",")
        self.assertEqual(header[11:16], ["tile_records", "host_idle_frac", "peak_slots", "group_idle_frac",
                                         "db_per_busy_poll"])
        self.assertEqual(header[16:], ["idle_time_frac", "a16_src", "a16_bound", "fast_share", "fast_label",
                                       "fault_stats", "iau2_busy", "iau2_label", "iau2_wbusy", "iau2_ibusy",
                                       "iau2_iwbusy", "iau2_cldemote", "iau2_cpu_cldemote", "ts_busy", "dma_full_frac", "ts_label", "ts_dma_rule"])     # P4.12, appended
        self.assertEqual(header[:11], ["point_id", "arm", "cell", "mode", "verdict", "reason", "doorbells",
                                       "flush_idle", "read_pct", "err_records", "bad_sqhd"])


def read(path):
    with open(path) as fh:
        return fh.read()


def c_xlist(path, macro):
    """The X(name) tokens of `#define macro(X) \\ ...` in a C header, in order."""
    src = read(path)
    m = re.search(r"#define %s\(X\)((?:[^\n]*\\\n)*[^\n]*)" % re.escape(macro), src)
    assert m, "%s not found in %s" % (macro, path)
    return tuple(re.findall(r"\bX\((\w+)\)", m.group(1)))


def c_fmt(path, start, expand=None):
    """The C format that begins with the string literal starting `start`: adjacent literals concatenated, a PRI*
    macro as its conversion letter, `expand` {macro text: replacement} for X-list macros in the format."""
    src = read(path)
    pos = src.index('"' + start)
    out = []
    tok = re.compile(r'\s*(?:"((?:[^"\\]|\\.)*)"|PRI([duxX])(?:8|16|32|64)\b|(NVME_IAU_QSTATS\(QSTAT_FMT\)))')
    while True:
        m = tok.match(src, pos)
        if not m:
            break
        out.append(m.group(1) if m.group(1) is not None else m.group(2) if m.group(2) else (expand or {})[m.group(3)])
        pos = m.end()
    return "".join(out).replace("\\n", "")


def sample(fmt):
    """A line printed by `fmt` with every numeric conversion 1, %s gone and hex 1f."""
    return re.sub(r"%[-#0-9.]*([duxXs])", lambda m: {"s": "gone", "x": "1f", "X": "1F"}.get(m.group(1), "1"), fmt)


class TileDriftTest(unittest.TestCase):
    """check_l's key lists and regexes against the C sources: the X lists in order, the keys printed around them,
    the defaults, and every evidence format check_l parses (a sample line from the C format must match)."""
    H = os.path.join(SPDK, "lib", "nvme", "nvme_iau.h")
    HC = os.path.join(SPDK, "lib", "nvme", "nvme_iau.c")
    EH = os.path.join(SPDK, "lib", "nvmf", "vfio_user_iau_tile.h")
    EC = os.path.join(SPDK, "lib", "nvmf", "vfio_user_iau_tile.c")
    VU = os.path.join(SPDK, "lib", "nvmf", "vfio_user.c")
    ENG = os.path.join(SPDK, "lib", "nvmf", "vfio_user_iau_engine.c")

    def test_x_lists(self):
        self.assertEqual(c_xlist(self.H, "NVME_IAU_QSTATS"), check_l.TILE_HOST_QSTATS)
        self.assertEqual(c_xlist(self.EH, "IAU_ENG6_MEMBER_STATS"), check_l.TILE_ENG_MEMBER_STATS)
        self.assertEqual(c_xlist(self.EH, "IAU_ENG6_RING_STATS"), check_l.TILE_ENG_RING_STATS)
        self.assertEqual(check_l.TILE_HOST_QSTATS, HOST_QSTATS)          # the fixtures' copies too
        self.assertEqual(check_l.TILE_ENG_MEMBER_STATS, ENG_MSTATS)
        self.assertEqual(check_l.TILE_ENG_RING_STATS, ENG_RSTATS)
        every = set(check_l.TILE_ENG_MEMBER_STATS + check_l.TILE_ENG_MEMBER_TAIL)
        for k in (check_l.TILE_ENG_ZERO + check_l.TILE_ENG_ERR + check_l.TILE_ENG_NONFAULT_ZERO):
            self.assertIn(k, every)
        for k in check_l.TILE_RING_ZERO + check_l.TILE_RING_NONFAULT_ZERO + check_l.TILE_RING_REC + ("bad_route", "stale_gen"):
            self.assertIn(k, check_l.TILE_ENG_RING_STATS)
        for k in check_l.TILE_ENG_REC + ("flushes", "releases", "reissues", "injected"):
            self.assertIn(k, check_l.TILE_ENG_MEMBER_STATS)
        for k in check_l.TILE_RING_TEARDOWN_ZERO:
            self.assertIn(k, check_l.TILE_ENG_RING_TAIL)
        for k in check_l.TILE_HOST_NONFAULT_ZERO + ("releases", "reissues"):
            self.assertIn(k, check_l.TILE_HOST_QSTATS)

    def test_record_sites(self):
        """M2 record identity: every eng6_emit() site increments exactly one record counter, a member's
        (TILE_ENG_REC) or the ring's memberless one (TILE_RING_REC); the memberless sites count stale_gen instead for a
        stale incarnation. Pinned per counter: a new site, or a site moved to another counter, fails here."""
        src = read(self.EC).split("\n")
        sites = [i for i, x in enumerate(src) if "eng6_emit(" in x and not x.startswith("eng6_emit(")]
        want = check_l.TILE_ENG_REC + check_l.TILE_RING_REC
        got = []
        for n, i in enumerate(sites):
            end = sites[n + 1] if n + 1 < len(sites) else len(src)
            win = "\n".join(src[i:min(end, i + 6)])
            hit = [c for c in re.findall(r"st\.(\w+)\+\+", win) if c in want]
            self.assertEqual(len(hit), 1, (i + 1, hit))
            got.append(hit[0])
        self.assertEqual(sorted(got), sorted(["rec_sqdel"] * 4 + ["rec_inval"] * 3 + ["rec_detached"] * 2 + [
            "rec_ack", "rec_abort_req", "rec_err_parked", "rec_err_final", "rec_cpl", "rec_timeout", "orphan_io",
            "orphan_ack"]))
        self.assertEqual(set(got), set(want))
        body = "\n".join(src)
        self.assertEqual(len(re.findall(r"if \(stale\) \{\s*r->st\.stale_gen\+\+", body)), 1)

    def test_tile_knob_lists(self):
        """I1: the mode-6-only knobs and the S2 rule agree in check_l, gen_inv_points.py and lib.sh."""
        import gen_inv_points as gen
        self.assertEqual(gen.TILE_ONLY, check_l.TILE_ONLY_KNOBS)
        self.assertEqual(set(gen.ENV_NAMES), set(check_l.TILE_ONLY_KNOBS) | {"SPDK_IAU_S2"})
        lib = read(os.path.join(ROOT, "scripts", "realcore", "lib.sh"))
        case = re.search(r"\n\s*(SPDK_IAU_GROUP=\*[^)]*)\)\n(.*)\n", lib)
        self.assertIsNotNone(case)
        self.assertEqual(sorted(x[:-2] for x in case.group(1).split("|")), sorted(check_l.TILE_ONLY_KNOBS))
        self.assertIn('[ "$mode" = 6 ]', case.group(2))
        self.assertRegex(lib, r'SPDK_IAU_S2=\*\)\n\s*\[ "\$mode" = 0 \]')

    def test_tails_and_defaults(self):
        q = "".join(" %s=%%u" % k for k in check_l.TILE_HOST_QSTATS)
        f = c_fmt(self.HC, "IAU_TILE_STATS gid=", {"NVME_IAU_QSTATS(QSTAT_FMT)": q})
        self.assertEqual(re.findall(r"(\w+)=%", f)[4:], list(check_l.TILE_HOST_QSTATS + check_l.TILE_HOST_STATS_TAIL))
        f = c_fmt(self.HC, "IAU_TILE_GROUP_END gid=")
        self.assertEqual(re.findall(r"(\w+)=%", f)[1:], list(check_l.TILE_HOST_END_KEYS + check_l.TILE_HOST_END_TAIL))
        self.assertEqual(re.findall(r"(\w+)=%", c_fmt(self.EC, " inflight=")),
                         ["inflight", "parked", "state", "host_ssd_db"])
        self.assertEqual(check_l.TILE_ENG_MEMBER_TAIL, ("inflight", "parked", "host_ssd_db"))
        self.assertEqual(re.findall(r"(\w+)=%", c_fmt(self.EC, " members=")), list(check_l.TILE_ENG_RING_TAIL))
        src = read(self.EC)
        self.assertIn('" %s=%" PRIu64, iau_eng6_member_stat_keys[i]', src)   # the X-list keys, between prefix and tail
        self.assertIn('" %s=%" PRIu64, iau_eng6_ring_stat_keys[i]', src)
        self.assertRegex(read(self.H), r"#define NVME_IAU_RING_ENTRIES_DEFAULT\s+%du" % check_l.TILE_DEFAULT_RING_ENTRIES)
        iau = read(os.path.join(SPDK, "include", "spdk_internal", "iau_tile_abi.h"))
        self.assertRegex(iau, r"#define IAU_TILE_DESC_BYTES\s+%du" % check_l.TILE_DEFAULT_STRIDE)

    def test_formats_parse(self):
        """A sample of each C evidence format matches the check_l regex that reads it."""
        q = "".join(" %s=%%u" % k for k in check_l.TILE_HOST_QSTATS)
        host = (("IAU_TILE_OPS tile=", check_l.TILE_OPS), ("IAU_TILE_GROUP gid=", check_l.TILE_GROUP),
                ("IAU_TILE_QPAIR qid=", check_l.TILE_QPAIR), ("IAU_TILE_GROUP_END gid=", check_l.TILE_END),
                ("IAU_TILE_LOST qid=", check_l.TILE_HOST_BAD), ("IAU_TILE_RESET_REFUSED qid=", check_l.TILE_HOST_BAD),
                ("IAU_TILE_JOIN_REFUSED qid=", check_l.TILE_HOST_BAD), ("IAU_TILE_REFUSED qid=", check_l.TILE_HOST_BAD),
                ("IAU_TILE_CONFIG_ERROR ", check_l.TILE_HOST_BAD))
        for start, rx in host:
            line = sample(c_fmt(self.HC, start))
            self.assertRegex(line, rx, start)
        st = sample(c_fmt(self.HC, "IAU_TILE_STATS gid=", {"NVME_IAU_QSTATS(QSTAT_FMT)": q}))
        self.assertRegex(st, check_l.TILE_STATS)
        eng = (("IAU_ENGINE6_RING gid=", check_l.ENG6_RING, self.EC), ("IAU_ENGINE6_BIND ctrlr=", check_l.ENG6_BIND, self.EC),
               ("IAU_ENGINE6_STATS ctrlr=", check_l.ENG6_STATS, self.EC),
               ("IAU_ENGINE6_RING_END gid=", check_l.ENG6_END, self.EC),
               ("IAU_ENGINE6_PEAK engine=", check_l.ENG6_PEAK, self.VU),
               ("IAU_ENGINE6_REFUSED ctrlr=", check_l.ENG6_BAD, self.VU),
               ("IAU_ENGINE6_BIND_TIMEOUT ctrlr=%d qid=%u engine", check_l.ENG6_BAD, self.VU),
               ("IAU_ENGINE6_BIND_TIMEOUT ctrlr=%d qid=%u gid", check_l.ENG6_BAD, self.VU),
               ("IAU tile ring gid=%u ring=%u: %u members still", check_l.ENG6_BAD, self.VU),
               ("IAU tile ring gid=%u ring=%u: %s; dropping the ring", check_l.ENG6_TEARDOWN, self.VU),
               ("IAU tile ring gid=%u ring=%u: remap to", check_l.ENG6_TEARDOWN, self.VU),
               ("IAU tile: Delete I/O CQ failed", check_l.TILE_HOST_TEARDOWN, self.HC), ("IAU engine %u stopped with %u IAU tile", check_l.ENG6_BAD, self.VU),
               ("IAU_ENG6_FAULT every=", check_l.ENG6_FAULT, self.VU), ("DEV_FAULT ctrlr=", check_l.DEV_FAULT, self.VU),
               ("DEV_FAULT_STATS ctrlr=", check_l.DEV_FAULT_STATS, self.VU),
               ("OPC_STATS qid=", check_l.OPC_P3, self.VU), ("IAU_ENGINE_START engine=", check_l.ENG_START, self.ENG))
        for start, rx, path in eng:
            self.assertRegex(sample(c_fmt(path, start)), rx, start)
        # the full STATS / RING_END lines (prefix, X-list keys, tail) parse with every required key
        mem = sample(c_fmt(self.EC, "IAU_ENGINE6_STATS ctrlr=")) + "".join(" %s=1" % k for k in check_l.TILE_ENG_MEMBER_STATS) \
            + sample(c_fmt(self.EC, " inflight="))
        kv = check_l.tile_kv(check_l.ENG6_STATS.search(mem).group(7))
        self.assertTrue(all(isinstance(kv[k], int) for k in check_l.TILE_ENG_MEMBER_STATS + check_l.TILE_ENG_MEMBER_TAIL))
        self.assertEqual(kv["state"], "gone")
        end = sample(c_fmt(self.EC, "IAU_ENGINE6_RING_END gid=")) + "".join(" %s=1" % k for k in check_l.TILE_ENG_RING_STATS) \
            + sample(c_fmt(self.EC, " members="))
        kv = check_l.tile_kv(check_l.ENG6_END.search(end).group(4))
        self.assertTrue(all(isinstance(kv[k], int) for k in check_l.TILE_ENG_RING_STATS + check_l.TILE_ENG_RING_TAIL))
        kv = check_l.tile_kv(check_l.TILE_STATS.search(st).group(5))
        self.assertTrue(all(isinstance(kv[k], int) for k in check_l.TILE_HOST_QSTATS + check_l.TILE_HOST_STATS_TAIL))


if __name__ == "__main__":
    unittest.main()
