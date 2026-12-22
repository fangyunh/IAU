"""IAU-next P4.8b: check_l NX_TILE on IAU tile GROUP-ring points (mode 6 with SPDK_IAU_GROUP=1, usually with perf's
SPDK_PERF_WORKER_GROUP=1), the IAU_ENGINE6_RELEASE lines, the per-group three-way and the P4.8 drift pins.

Every log in this file is a SYNTHETIC test input with made-up numbers, not a measurement: no group-ring point has run
yet (P4.8c runs the first live one). The line formats are the C ones (host spdk/lib/nvme/nvme_iau.c, target
spdk/lib/nvmf/vfio_user.c and vfio_user_iau_tile.{c,h}); the line SEQUENCE follows the code:
  - the shared group's IAU_TILE_GROUP private=0 at its first join (group_shared() from pg_join()), routes 0, 1, ... in
    join order (lowest free route), route r on ring r mod K, ring k bound on engine (gid + k) mod n_engines
    (iau_tile_pick_engine()) with its first member;
  - perf frees the qpairs one at a time (spdk_nvme_ctrlr_free_io_qpair() waits for Delete I/O SQ, the drain and
    Delete I/O CQ): per member its IAU_ENGINE6_STATS (sq_eng6_detach()), IAU_ENGINE6_RING_END after it when it was
    its ring's last member (the one-message last detach unbinds the ring and frees the gring), else
    IAU_ENGINE6_RELEASE at its Delete I/O CQ (sq_eng6_cq_deleted() walks only listed grings), then its host
    IAU_TILE_STATS and the group-cumulative IAU_TILE_GROUP_END (member_leave());
  - a member's FLUSH is fetched while it lives (flushes=1) unless flush_late names it (fetched after its detach: the
    ring's bad_route +1, do_desc() memberless default case).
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
import test_inv_check_l_tile as tile_t  # noqa: E402  (kv, DROP, NOTICE, HERR, the fixtures' key-list copies)
from test_inv_check_l_tile import DROP, HERR, NOTICE, kv  # noqa: E402

GENV = "SPDK_IAU_GROUP=1;SPDK_PERF_WORKER_GROUP=1"
G4 = [[(0, 1, 500), (0, 2, 500), (1, 1, 500), (1, 2, 500)]]   # one worker, 2 controllers x 2 qpairs: routes 0..3
G2W = [[(0, 1, 300), (0, 2, 300)], [(0, 3, 300), (0, 4, 300)]]  # two workers, 1 controller x 2 qpairs per ns_ctx
CQE_REC = tile_t.CQE_REC                  # member_cq(): one record per CQE (with rec_cpl)
# member 0 with 4 PARKED records (3 REISSUE, 1 RELEASE written by the host: err=4), every disposition fetched by the
# live member; the clean-with-errors fixtures (I2: flushes + releases + reissues + bad_route == BIND + dispositions)
DISP_ENG = {"io_fetched": 500, "reissues": 3, "sqes_written": 503, "cqes_consumed": 503, "rec_err_parked": 4,
            "releases": 1}
DISP_HOST = {"err": 4, "retries": 3, "reissues": 3, "releases": 1}
DISP_OPC = {"reads": 503, "fp_done": 503}
RENV = GENV + ";SPDK_INV_EXPECT_RETRIES=1"


def num(d, k):
    return d.get(k) if isinstance(d.get(k), int) else 0


def g6_logs(groups, k=1, entries=16384, starts=((0, 6),), controllers=2, stride=64, gen=1, credits=192, wgroup=True,
            flush_late=(), polls=1000, idle=10, sq_mmio=None, peak=True, ops=None, grp=None, qp=None, hst=None, end=None,
            rng=None, bind=None, eng=None, ring=None, opc=None, rel=None, db_batch=None, db0=None):
    """A SYNTHETIC clean mode 6 group-ring point. groups: per shared group (gid = its index; perf worker = its index
    with wgroup, else one ns_ctx per group) its members (ctrlr, qid, n IOs) in join order: member j is route j on ring
    j mod k. Overrides as test_inv_check_l_tile.tile_logs (DROP removes a key), keyed by the flat member index (qp, hst,
    bind, eng, opc, rel; rel {i: DROP} drops that RELEASE line), by gid (grp; end: the gid's LAST GROUP_END) or by
    (gid, ring) (rng, ring); ops {key: value} for IAU_TILE_OPS. rec_cpl defaults to cqes_consumed minus the other
    CQE-derived records, records_emitted and the host's records= to the record counters, so an override keeps the
    record identity and the three-way. polls / idle / sq_mmio (default polls // 2): each perf PCIE block's counters;
    a gid's GROUP_END lines count polls + j, idle + j at the j-th leave. db_batch: the OPS db_batch= value (P4.8e);
    None leaves the key out (a host library before P4.8e). db0: the gid's doorbells before its first leave (default
    polls // 2; its j-th GROUP_END has db0 + j + 1, one FLUSH each). Returns (host log, target log)."""
    pick = lambda d, i: (d or {}).get(i, {})
    n_eng = len(starts)
    flat = [(gid, j, j % k, c, q, n) for gid, mem in enumerate(groups) for j, (c, q, n) in enumerate(mem)]
    host = "IAU_TILE_OPS" + kv((("tile", 1), ("stride", stride), ("rcons", 0), ("rings", k), ("ring_entries", entries),
                              ("group", 1)) + ((("db_batch", db_batch),) if db_batch is not None else ()), ops) + "\n"
    tgt = base.devmodel(controllers) + NOTICE + "IAU mode=5 batch_n=1 batch_t_ticks=0\n"
    tgt += "".join(NOTICE + "IAU_ENGINE_START engine=%d lcore=%d want=%d\n" % (e, l, l) for e, l in starts)
    if wgroup:
        host += "PERF_WORKER_GROUP enabled\n"
    for gid in range(len(groups)):
        if wgroup:
            host += "PERF_WORKER_GROUP lcore=%d group=created\n" % gid
        host += "IAU_TILE_GROUP" + kv((("gid", gid), ("k", k), ("entries", entries), ("stride", stride), ("private", 0)),
                                    pick(grp, gid)) + "\n"
        bound = set()
        for i, (g, rt, rg, c, q, n) in enumerate(flat):
            if g != gid:
                continue
            e, lc = starts[(gid + rg) % n_eng]
            host += "IAU_TILE_QPAIR" + kv((("qid", q), ("gid", gid), ("route", rt), ("ring", rg), ("gen", gen),
                                         ("credits", credits), ("nsid", 1), ("fast", 0), ("tmo_us", 0), ("private", 0)),
                                        pick(qp, i)) + "\n"
            if rg not in bound:
                bound.add(rg)
                tgt += NOTICE + "IAU_ENGINE6_RING" + kv((("gid", gid), ("ring", rg), ("nk", k), ("engine", e),
                                                         ("lcore", lc), ("d_entries", entries), ("r_entries", entries),
                                                         ("stride", stride)), pick(rng, (gid, rg))) + "\n"
            tgt += NOTICE + "IAU_ENGINE6_BIND" + kv((("ctrlr", c), ("qid", q), ("gid", gid), ("route", rt), ("ring", rg),
                                                     ("gen", gen), ("engine", e), ("lcore", lc), ("nsid", 1),
                                                     ("credits", credits), ("entries", 1024), ("timeout_us", 0)),
                                                    pick(bind, i)) + "\n"
    for gid, mem in enumerate(groups):   # perf's stats print: one PCIE transport block per poll group
        tot = sum(n for _, _, n in mem)
        if wgroup:
            host += "PERF_WORKER_GROUP lcore=%d ns_ctx=%d qpairs=%d\n" % (gid, len(set(c for c, _, _ in mem)), len(mem))
        host += ("PCIE transport:\n\tpolls:               %d\n\tidle_polls:          %d\n\tcompletions:         %d\n"
                 "\tpcie_stats: polls=%d completions=%d sq_mmio=%d cq_mmio=0\n"
                 % (polls, idle, tot, polls, tot, polls // 2 if sq_mmio is None else sq_mmio))
    head_keys = ("ctrlr", "qid", "gid", "route", "ring", "engine", "inflight", "parked", "state", "host_ssd_db")
    mst = []
    for i, (gid, rt, rg, c, q, n) in enumerate(flat):
        st = dict((x, 0) for x in tile_t.ENG_MSTATS)
        st.update(io_fetched=n, flushes=0 if i in flush_late else 1, sqes_written=n, ssd_db_writes=max(1, n // 8),
                  cqes_consumed=n, cq_db_writes=max(1, n // 8), rec_cpl=n, rec_detached=1, peak_inflight=min(n, 128))
        o = pick(eng, i)
        st.update((x, v) for x, v in o.items() if x not in head_keys)
        if "rec_cpl" not in o:
            st["rec_cpl"] = num(st, "cqes_consumed") - sum(num(st, x) for x in CQE_REC)
        mst.append(st)
    rings = sorted(set((x[0], x[2]) for x in flat))
    on = dict((r, [i for i, x in enumerate(flat) if (x[0], x[2]) == r]) for r in rings)
    rrec = {}
    for r in rings:
        ro = pick(ring, r)
        rrec[r] = ro["records_emitted"] if isinstance(ro.get("records_emitted"), int) else \
            sum(num(mst[i], x) for i in on[r] for x in tile_t.REC_MEMBER) + sum(num(ro, x) for x in tile_t.REC_RING)
    left = {}
    for i, (gid, rt, rg, c, q, n) in enumerate(flat):   # teardown: perf frees the qpairs one at a time, in order
        e, _ = starts[(gid + rg) % n_eng]
        o = pick(eng, i)
        tgt += NOTICE + "IAU_ENGINE6_STATS" + kv(
            [("ctrlr", c), ("qid", q), ("gid", gid), ("route", rt), ("ring", rg), ("engine", e)] + list(mst[i].items())
            + [("inflight", 0), ("parked", 0), ("state", "gone"), ("host_ssd_db", 0)],
            dict((x, v) for x, v in o.items() if x in head_keys)) + "\n"
        last = i == on[(gid, rg)][-1]
        if last:
            mem = on[(gid, rg)]
            nd = sum(flat[j][5] + 1 for j in mem)      # its IO descriptors + one FLUSH per member
            rs = dict((x, 0) for x in tile_t.ENG_RSTATS)
            rs.update(desc_fetched=nd, d_slots=nd, records_emitted=rrec[(gid, rg)],
                      bad_route=sum(1 for j in mem if j in flush_late), peak_slots=min(sum(flat[j][5] for j in mem), 128))
            tgt += NOTICE + "IAU_ENGINE6_RING_END" + kv([("gid", gid), ("ring", rg), ("engine", e)] + list(rs.items())
                                                        + [("members", 0), ("in_use", 0), ("reserved", 1)],
                                                        pick(ring, (gid, rg))) + "\n"
        tgt += NOTICE + "OPC_STATS" + kv((("qid", q), ("reads", n), ("writes", 0), ("other", 0), ("ctrlr", c),
                                          ("fp_done", n)), pick(opc, i)) + "\n"
        if not last and (rel or {}).get(i) is not DROP:
            tgt += NOTICE + "IAU_ENGINE6_RELEASE" + kv((("ctrlr", c), ("cqid", q), ("gid", gid), ("ring", rg),
                                                        ("route", rt), ("gen", gen), ("rc", 0)), pick(rel, i)) + "\n"
        hs = dict((x, 0) for x in tile_t.HOST_QSTATS)
        hs.update(sub_req=n, detached=1)
        host += "IAU_TILE_STATS" + kv([("gid", gid), ("route", rt), ("qid", q), ("gen", gen)] + list(hs.items())
                                    + [("lost", 0), ("pend_left", 0)], pick(hst, i)) + "\n"
        j = left.get(gid, 0)
        left[gid] = j + 1
        m_n = len(groups[gid])
        final = sum(rrec[r] for r in rings if r[0] == gid)
        host += "IAU_TILE_GROUP_END" + kv((("gid", gid), ("records", final - (m_n - 1 - j)), ("stray", 0),
                                         ("polls", polls + j), ("doorbells", (polls // 2 if db0 is None else db0) + j + 1),
                                         ("kept", 0),
                                         ("idle_polls", idle + j), ("sweeps", polls // 64), ("attn_calls", m_n)),
                                        pick(end, gid) if j == m_n - 1 else {}) + "\n"
    if peak:
        tgt += "".join(NOTICE + "IAU_ENGINE6_PEAK engine=%d peak_slots=%d\n" % (e, 100 + e) for e, _ in starts)
    return host, tgt


def refusal_formats():
    """[(name, sample line)] for every IAU_TILE_JOIN_REFUSED / IAU_TILE_RESET_REFUSED format literal in nvme_iau.c (each
    variant, as many as the source has: the P4.8 fix round adds and removes variants), sampled as
    test_inv_check_l_tile.sample() does."""
    src, out = read(tile_t.TileDriftTest.HC), []
    for m in re.finditer(r'"(IAU_TILE_(JOIN|RESET)_REFUSED [^"]*)"', src):
        out.append(("IAU_TILE_%s_REFUSED" % m.group(2), tile_t.sample(tile_t.c_fmt(tile_t.TileDriftTest.HC, m.group(1)))))
    return out


def read(path):
    with open(path) as fh:
        return fh.read()


def dup_line(needle):
    return lambda x: x + next(l for l in x.splitlines() if needle in l) + "\n"


class G6Harness(unittest.TestCase):
    setUp = base.T.setUp
    tearDown = base.T.tearDown
    add = base.T.add
    run_check = base.T.run_check

    def g6(self, pid, groups=G4, k=1, env=None, host=None, tgt=None, cpus="6", controllers=2, app_cpus="0",
           mode=6, bdev="fastpath", wgroup=True, cmd=None, variant="inv-base", **over):
        if env is None:
            env = (GENV if wgroup else "SPDK_IAU_GROUP=1") + (";SPDK_IAU_RINGS=%d" % k if k != 1 else "")
        starts = tuple((i, l) for i, l in enumerate(check_l.cpu_list(cpus)))
        h, t = g6_logs(groups, k=k, starts=starts, controllers=controllers, wgroup=wgroup, **over)
        n_ctx = max(controllers, check_l.cpu_count(app_cpus))
        total = sum(len(g) for g in groups)
        self.add(pid, base.CLEAN + (h if host is None else host(h)), mode=mode, qpairs=total // n_ctx, env=env,
                 tgt_log=t if tgt is None else tgt(t), engine_cpus=cpus, controllers=controllers, app_cpus=app_cpus,
                 bdev=bdev, cmd=cmd, variant=variant)

    def check(self, cases, ok=()):
        """cases: {pid: reason fragment}; every pid FAILs with its fragment; pids in ok pass."""
        r, o = self.run_check()
        for x in ok:
            self.assertEqual(o[x]["verdict"], "ok", (x, o[x]["reason"]))
        for x, frag in cases.items():
            self.assertEqual(o[x]["verdict"], "FAIL", x)
            self.assertIn(frag, o[x]["reason"], x)
        return o


class GroupCleanTest(G6Harness):
    def test_clean_group_points(self):
        """Clean group points pass: K=1 and K=2 with one engine, K=2 on two engines ((gid + k) mod 2), two workers
        (two shared groups, ring k of gid g on engine (g + k) mod 2), FLUSHes fetched after the detach (bad_route
        instead of flushes), SPDK_IAU_RING_ENTRIES, a group per ns_ctx without the worker group, expected errors
        (dispositions written: the FLUSH rule is >=, the doorbell bound counts them)."""
        self.g6("c_k1")
        self.g6("c_k2", k=2)
        self.g6("c_k2e2", k=2, cpus="6+7")
        self.g6("c_2w", groups=G2W, k=2, cpus="6+7", controllers=1, app_cpus="0+1")
        self.g6("c_late", flush_late=(0, 2))
        self.g6("c_late_k2", k=2, flush_late=(1, 3))
        self.g6("c_entries", env=GENV + ";SPDK_IAU_RING_ENTRIES=4096", entries=4096)
        self.g6("c_nowg", groups=[[(0, 1, 400), (0, 2, 400)], [(1, 1, 400), (1, 2, 400)]], wgroup=False)
        self.g6("c_err", env=RENV, eng={0: dict(DISP_ENG, flushes=0)}, ring={(0, 0): {"bad_route": 1}},
                hst={0: DISP_HOST}, opc={0: DISP_OPC})                 # its FLUSH fetched after the detach
        self.g6("c_null", bdev="null", opc=dict((i, {"fp_done": 0}) for i in range(4)),
                tgt=lambda t: t.replace(" fastpath=1 ", " fastpath=0 "))
        self.g6("c_mixed", env=GENV + ";IAU_DEV_FASTPATH_C1=0", opc={2: {"fp_done": 0}, 3: {"fp_done": 0}},
                tgt=lambda t: t.replace("DEV_MODEL ctrlr=1 model=sq fastpath=1 ", "DEV_MODEL ctrlr=1 model=sq fastpath=0 "))
        o = self.check({}, ok=["c_k1", "c_k2", "c_k2e2", "c_2w", "c_late", "c_late_k2", "c_entries", "c_nowg", "c_err",
                               "c_null", "c_mixed"])
        self.assertEqual((o["c_k1"]["tile_records"], o["c_k1"]["host_idle_frac"], o["c_k1"]["group_idle_frac"]),
                         ("2004", "0.0100", "0.0130"))
        self.assertEqual(o["c_2w"]["tile_records"], "1204")
        self.assertEqual(o["c_2w"]["group_idle_frac"], "0.0110")   # (11 + 11) / (1001 + 1001)
        self.assertEqual(o["c_k1"]["db_per_busy_poll"], "0.5051")  # sq_mmio 500 / (1000 - 10)

    def test_private_points_unchanged(self):
        """A private-ring point (P4.6 fixture) keeps passing, group_idle_frac empty; a P4.8 private build (OPS group=0,
        the GROUP_END tail present) passes too."""
        h, t = tile_t.tile_logs(tile_t.ROWS)
        self.add("p_old", base.CLEAN + h, mode=6, qpairs=2, tgt_log=t, engine_cpus="6+7")
        h48 = h.replace("ring_entries=16384\n", "ring_entries=16384 group=0\n").replace(
            " kept=0\n", " kept=0 idle_polls=10 sweeps=0 attn_calls=0\n")
        self.add("p_48", base.CLEAN + h48, mode=6, qpairs=2, tgt_log=t, engine_cpus="6+7")
        o = self.check({}, ok=["p_old", "p_48"])
        self.assertEqual((o["p_old"]["group_idle_frac"], o["p_48"]["group_idle_frac"]), ("", ""))


class GroupEvidenceTest(G6Harness):
    def test_ops_group_lever(self):
        """IAU_TILE_OPS group=1 iff SPDK_IAU_GROUP=1: the knob without group=1 (or a pre-P4.8 OPS line without the key)
        FAILs (the lever-evidence rule), group=1 without the knob FAILs (on silently)."""
        self.g6("o_zero", ops={"group": 0})
        self.g6("o_absent", ops={"group": DROP})
        h, t = tile_t.tile_logs(tile_t.ROWS)
        self.add("o_silent", base.CLEAN + h.replace("ring_entries=16384\n", "ring_entries=16384 group=1\n"), mode=6,
                 qpairs=2, tgt_log=t, engine_cpus="6+7")
        self.check({"o_zero": "NX_TILE SPDK_IAU_GROUP=1 but IAU_TILE_OPS group=0 (the group lever did not switch on)",
                    "o_absent": "NX_TILE SPDK_IAU_GROUP=1 but IAU_TILE_OPS group=absent",
                    "o_silent": "NX_TILE IAU_TILE_OPS group=1 without SPDK_IAU_GROUP=1 (a lever on silently)"})

    def test_group_end_tail_required(self):
        """A P4.8+ build (OPS carries group=) prints idle_polls / sweeps / attn_calls on every GROUP_END (A10: a
        renamed key FAILs), on group and on private points; an older log (no group= key) does not need them."""
        self.g6("t_grp", end={0: {"attn_calls": DROP}})
        h, t = tile_t.tile_logs(tile_t.ROWS)
        self.add("t_priv", base.CLEAN + h.replace("ring_entries=16384\n", "ring_entries=16384 group=0\n"), mode=6,
                 qpairs=2, tgt_log=t, engine_cpus="6+7")
        self.check({"t_grp": "NX_TILE gid=0 IAU_TILE_GROUP_END missing attn_calls",
                    "t_priv": "NX_TILE gid=0 IAU_TILE_GROUP_END missing idle_polls,sweeps,attn_calls"})

    def test_join_and_reset_refused(self):
        """Every IAU_TILE_JOIN_REFUSED and IAU_TILE_RESET_REFUSED variant of nvme_iau.c (NVME_QPAIR_ERRLOG, so a log
        prefix before it; taken from the source, so a variant the fix round adds is covered) FAILs a group point,
        e.g. the -ENOSPC one of a shared ring (the qpair then runs on a private group)."""
        lines = [("IAU_TILE_JOIN_REFUSED", "IAU_TILE_JOIN_REFUSED qid=2 gid=0 ring=0 credits=192 need_d=17000 need_r=17000 "
                                         "entries=16384")] + refusal_formats()
        self.assertGreaterEqual(sum(1 for n, _ in lines if n == "IAU_TILE_RESET_REFUSED"), 2)
        self.assertGreaterEqual(sum(1 for n, _ in lines if n == "IAU_TILE_JOIN_REFUSED"), 4)
        for i, (_, line) in enumerate(lines):
            self.g6("j%d" % i, host=lambda h, line=line: h + HERR + line + "\n")
        self.check(dict(("j%d" % i, "NX_TILE %s in host log (x1)" % n) for i, (n, _) in enumerate(lines)))


class GroupTopologyTest(G6Harness):
    def test_group_lines(self):
        """One IAU_TILE_GROUP private=0 line per perf poll group (worker), k = SPDK_IAU_RINGS (default 1) and entries =
        SPDK_IAU_RING_ENTRIES (default 16384); every QPAIR private=0."""
        self.g6("g_two", groups=[[(0, 1, 400), (0, 2, 400)], [(1, 1, 400), (1, 2, 400)]],
                host=lambda h: h.replace("PERF_WORKER_GROUP lcore=1 group=created\n", "").replace(
                    "PERF_WORKER_GROUP lcore=0 ns_ctx=1 qpairs=2\n", "PERF_WORKER_GROUP lcore=0 ns_ctx=2 qpairs=4\n")
                .replace("PERF_WORKER_GROUP lcore=1 ns_ctx=1 qpairs=2\n", ""))
        self.g6("g_k", grp={0: {"k": 2}})
        self.g6("g_k_env", env=GENV + ";SPDK_IAU_RINGS=2")
        self.g6("g_entries", grp={0: {"entries": 8192}})
        self.g6("g_priv", qp={1: {"private": 1}})
        self.check({"g_two": "NX_TILE IAU_TILE_GROUP private=0 lines 2, expected 1 (one shared group per perf poll group)",
                    "g_k": "NX_TILE gid=0 IAU_TILE_GROUP k=2, expected 1 (SPDK_IAU_RINGS)",
                    "g_k_env": "NX_TILE gid=0 IAU_TILE_GROUP k=1, expected 2 (SPDK_IAU_RINGS)",
                    "g_entries": "NX_TILE gid=0 IAU_TILE_GROUP entries=8192, expected 16384 (SPDK_IAU_RING_ENTRIES)",
                    "g_priv": "NX_TILE private=1, expected 0 (SPDK_IAU_GROUP)"})

    def test_members_per_poll_group(self):
        """Each shared group holds the qpairs of its perf poll group: PERF_WORKER_GROUP qpairs= with the worker group,
        the ns_ctx's qpairs without it."""
        self.g6("m_wg", groups=[[(0, 1, 300), (0, 2, 300), (0, 3, 300)], [(0, 4, 300)]], k=1, cpus="6+7",
                controllers=1, app_cpus="0+1",
                host=lambda h: h.replace("lcore=0 ns_ctx=1 qpairs=3", "lcore=0 ns_ctx=1 qpairs=2").replace(
                    "lcore=1 ns_ctx=1 qpairs=1", "lcore=1 ns_ctx=1 qpairs=2"))
        self.g6("m_nowg", groups=[[(0, 1, 400), (0, 2, 400), (1, 1, 400)], [(1, 2, 400)]], wgroup=False)
        self.check({"m_wg": "NX_TILE shared group members [1, 3], expected [2, 2] (the qpairs of each perf poll group)",
                    "m_nowg": "NX_TILE shared group members [1, 3], expected [2, 2] (the qpairs of each perf poll group)"})

    def test_routes(self):
        """Route r on ring r mod k; a route on one member only; a shared group's routes 0..n-1 (lowest free route at
        each join, nothing leaves before perf's teardown)."""
        self.g6("r_ring", k=2, qp={1: {"ring": 0}})
        self.g6("r_dup", qp={1: {"route": 0}})
        gap = {3: {"route": 4}}
        self.g6("r_gap", qp=gap, bind=gap, hst=gap, eng=gap)
        self.check({"r_ring": "NX_TILE qid=2 gid=0 route=1 on ring 0, expected route mod k=2 = 1",
                    "r_dup": "NX_TILE gid=0 routes [0] on more than one IAU_TILE_QPAIR",
                    "r_gap": "NX_TILE gid=0 routes [0, 1, 2, 4], expected 0..3 (lowest free route at each join)"})

    def test_engine_rings(self):
        """Ring k of group gid on engine (gid + k) mod n_engines (iau_tile_pick_engine()); the engine ring's nk and
        entries are the host group's k and entries."""
        self.g6("e_map", k=2, cpus="6+7", rng={(0, 1): {"engine": 0, "lcore": 6}}, bind={1: {"engine": 0, "lcore": 6},
                3: {"engine": 0, "lcore": 6}}, eng={1: {"engine": 0}, 3: {"engine": 0}},
                ring={(0, 1): {"engine": 0}})
        self.g6("e_nk", rng={(0, 0): {"nk": 2}})
        self.g6("e_ent", rng={(0, 0): {"d_entries": 8192}})
        self.check({"e_map": "NX_TILE IAU_ENGINE6_RING gid=0 ring=1 on engine 0, expected (gid + ring) mod 2 engines = 1",
                    "e_nk": "NX_TILE IAU_ENGINE6_RING gid=0 ring=0 nk=2, expected the group's k=1",
                    "e_ent": "NX_TILE IAU_ENGINE6_RING gid=0 ring=0 d_entries=8192 r_entries=16384, expected the group's "
                             "entries=16384"})


class GroupExactlyOnceTest(G6Harness):
    def test_three_way_per_group(self):
        """Per group and in total: host records (the gid's last GROUP_END) == engine records_emitted over the group's
        rings == SSD posted (OPC_STATS fp_done + other of its members) + its R_DETACHED records. A swap between two
        groups keeps the totals but FAILs per group."""
        self.g6("w_host", end={0: {"records": 2003}})
        self.g6("w_swap", groups=G2W, k=2, cpus="6+7", controllers=1, app_cpus="0+1",
                end={0: {"records": 603}, 1: {"records": 601}})
        self.g6("w_ssd", opc={2: {"fp_done": 499}})
        o = self.check({"w_host": "NX_TILE gid=0 host records 2003 != engine records_emitted 2004",
                        "w_swap": "NX_TILE gid=0 host records 603 != engine records_emitted 602",
                        "w_ssd": "NX_TILE gid=0 host records 2004 != SSD posted 1999 + R_DETACHED 4"})
        self.assertIn("NX_TILE host records 2003 != engine records_emitted 2004", o["w_host"]["reason"])
        self.assertIn("NX_TILE gid=1 host records 601 != engine records_emitted 602", o["w_swap"]["reason"])
        self.assertNotIn("NX_TILE host records", o["w_swap"]["reason"])           # the totals agree
        self.assertIn("NX_TILE host records 2004 != SSD posted 1999 + R_DETACHED 4", o["w_ssd"]["reason"])

    def test_tripwires(self):
        """stray 0 and kept 0 (non-fault: a LOST or removed member's late record / kept memory), no LOST, no credit /
        SQ-full stall, at most K doorbells per poll: the group's doorbells <= K x polls + one FLUSH doorbell per member
        + the host dispositions (both sides pinned, with and without dispositions); GROUP_END counters never decrease
        from one of a gid's lines to the next (the last line holds the totals)."""
        self.g6("x_stray", end={0: {"stray": 1}})
        self.g6("x_kept", end={0: {"kept": 1}})
        self.g6("x_lost", host=lambda h: h + "IAU_TILE_LOST qid=1 n=2 reason=drain\n")
        self.g6("x_credit", eng={2: {"credit_stalls": 1}})
        self.g6("x_sqfull", eng={2: {"sq_full_stalls": 1}})
        # the last GROUP_END: polls 1003, idle_polls 13, so 990 busy polls
        self.g6("x_db_ok", end={0: {"doorbells": 995}})                   # 1 x 990 + K 1 + 4 members
        self.g6("x_db", end={0: {"doorbells": 996}})
        self.g6("x_db2_ok", k=2, end={0: {"doorbells": 1986}})            # 2 x 990 + K 2 + 4
        self.g6("x_db2", k=2, end={0: {"doorbells": 1987}})
        for pid, db in (("x_dbd_ok", 999), ("x_dbd", 1000)):              # 990 + 1 + 4 members + 4 dispositions
            self.g6(pid, env=RENV, eng={0: DISP_ENG}, hst={0: DISP_HOST}, opc={0: DISP_OPC}, end={0: {"doorbells": db}})
        # perf's PCIE block (the poll group's stats during the run): 990 busy polls, R = K
        self.g6("x_pcie_ok", sq_mmio=995)                                 # 1 x 990 + 1 ring + 4 members
        self.g6("x_pcie", sq_mmio=996)
        # perf's queued_requests (a request refused for credits, resubmitted later) adds that many doorbells to both bounds
        q50 = lambda h: h.replace("\tcompletions:         2000\n", "\tcompletions:         2000\n\tqueued_requests:     50\n")
        self.g6("x_queued_ok", host=q50, sq_mmio=1045, end={0: {"doorbells": 1045}})
        self.g6("x_queued", host=q50, sq_mmio=1046, end={0: {"doorbells": 1046}})
        # a_db_storm_lat: one doorbell per IO on a latency-bound point (91% idle polls)
        self.g6("a_db_storm_lat", idle=910, sq_mmio=2000, end={0: {"doorbells": 2004}})
        self.g6("x_mono", host=lambda h: h.replace("IAU_TILE_GROUP_END gid=0 records=2001 stray=0 polls=1000 ",
                                                   "IAU_TILE_GROUP_END gid=0 records=2001 stray=0 polls=5000 "))
        self.g6("x_mono_rec", host=lambda h: h.replace("IAU_TILE_GROUP_END gid=0 records=2002 ",
                                                       "IAU_TILE_GROUP_END gid=0 records=2005 "))
        self.check({"x_stray": "NX_TILE gid=0 stray=1 on a non-fault point",
                    "x_kept": "NX_TILE gid=0 kept=1 on a non-fault point",
                    "x_lost": "NX_TILE IAU_TILE_LOST in host log (x1)",
                    "x_credit": "NX_TILE ctrlr=1 qid=1 credit_stalls=1 on a non-fault point",
                    "x_sqfull": "NX_TILE ctrlr=1 qid=1 sq_full_stalls=1 on a non-fault point",
                    "x_db": "NX_TILE gid=0 doorbells 996 > K x (polls - idle_polls) + K x floor(records / db_batch) + K + queued + members + host "
                            "dispositions + abort controls = 995",
                    "x_db2": "NX_TILE gid=0 doorbells 1987 > K x (polls - idle_polls) + K x floor(records / db_batch) + K + queued + members + host "
                             "dispositions + abort controls = 1986",
                    "x_dbd": "NX_TILE gid=0 doorbells 1000 > K x (polls - idle_polls) + K x floor(records / db_batch) + K + queued + members + host "
                             "dispositions + abort controls = 999",
                    "x_pcie": "NX_TILE PCIE block 0 sq_mmio 996 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + members + "
                              "host dispositions + abort controls = 995 (R=1",
                    "a_db_storm_lat": "NX_TILE gid=0 doorbells 2004 > K x (polls - idle_polls) + K x floor(records / db_batch) + K + queued + members + "
                                      "host dispositions + abort controls = 95",
                    "x_mono": "NX_TILE gid=0 IAU_TILE_GROUP_END polls=1001 after 5000 (not group-cumulative)",
                    "x_mono_rec": "NX_TILE gid=0 IAU_TILE_GROUP_END records=2003 after 2005 (not group-cumulative)"},
                   ok=["x_db_ok", "x_db2_ok", "x_dbd_ok", "x_pcie_ok", "x_queued_ok"])
        o = self.run_check()[1]
        self.assertIn("NX_TILE PCIE block 0 sq_mmio 2000 >", o["a_db_storm_lat"]["reason"])
        self.assertIn("NX_TILE PCIE block 0 sq_mmio 1046 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + members + host "
                      "dispositions + abort controls = 1045", o["x_queued"]["reason"])
        self.assertIn("NX_TILE gid=0 doorbells 1046 > K x (polls - idle_polls) + K x floor(records / db_batch) + K + queued + members + host dispositions "
                      "+ abort controls = 1045", o["x_queued"]["reason"])

    def test_shared_ring_teardown(self):
        """Per ring (non-fault, exact, P4.8b I2): every FLUSH (one per member) and every REISSUE / RELEASE the host
        wrote is fetched once, by its live member (flushes, releases, reissues) or memberless (bad_route), so
        flushes + releases + reissues + bad_route == BIND lines + host dispositions. orphan_io / orphan_ack stay 0."""
        self.g6("f_lost", eng={1: {"flushes": 0}})
        self.g6("f_extra", ring={(0, 0): {"bad_route": 1}})
        self.g6("f_k2", k=2, eng={3: {"flushes": 0}})
        self.g6("f_disp", env=RENV, eng={0: dict(DISP_ENG, flushes=0)}, hst={0: DISP_HOST}, opc={0: DISP_OPC})
        self.g6("f_orphan", ring={(0, 0): {"orphan_io": 1}})
        self.g6("f_oack", ring={(0, 0): {"orphan_ack": 1}})
        self.check({"f_lost": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 3 != BIND 4 + host dispositions 0 "
                              "(every FLUSH / REISSUE / RELEASE the host wrote is fetched once)",
                    "f_extra": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 5 != BIND 4 + host dispositions 0",
                    "f_k2": "NX_TILE gid=0 ring=1 flushes+releases+reissues+bad_route 1 != BIND 2 + host dispositions 0",
                    "f_disp": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 7 != BIND 4 + host dispositions 4",
                    "f_orphan": "NX_TILE gid=0 ring=0 orphan_io=1 on a non-fault point",
                    "f_oack": "NX_TILE gid=0 ring=0 orphan_ack=1 on a non-fault point"})


class ReleaseTest(G6Harness):
    def test_release_lines(self):
        """IAU_ENGINE6_RELEASE (sq_eng6_cq_deleted(), the host's own Delete I/O CQ): each names a bound member (ctrlr,
        cqid = its qid, gid, ring, route) with that BIND's gen, at most one per route incarnation, rc=0 on a
        non-fault point; per ring (non-fault) one per member but each ring incarnation's last (its detach frees the
        gring before its Delete I/O CQ): RELEASE lines == BIND - RING_END, and RING_END reserved == BIND - RELEASE.
        A LOST or held route (no Delete I/O CQ, or a failed one) gets none either: fault points only."""
        self.g6("l_gen", rel={0: {"gen": 2}})
        self.g6("l_nobind", rel={0: {"route": 9}})
        self.g6("l_dup", tgt=dup_line("IAU_ENGINE6_RELEASE ctrlr=0 cqid=1"))
        self.g6("l_missing", rel={0: DROP})
        self.g6("l_last", tgt=lambda t: t + NOTICE + "IAU_ENGINE6_RELEASE ctrlr=1 cqid=2 gid=0 ring=0 route=3 gen=1 rc=0\n")
        self.g6("l_rc", rel={1: {"rc": -116}})
        self.g6("l_resv", ring={(0, 0): {"reserved": 2}})
        self.g6("l_k2", k=2, rel={1: DROP})
        self.check({"l_gen": "NX_TILE IAU_ENGINE6_RELEASE ctrlr=0 cqid=1 gid=0 ring=0 route=0 gen=2: its IAU_ENGINE6_BIND "
                             "gen is 1",
                    "l_nobind": "NX_TILE IAU_ENGINE6_RELEASE ctrlr=0 cqid=1 gid=0 ring=0 route=9 gen=1 matches no "
                                "IAU_ENGINE6_BIND (ctrlr,qid,gid,ring,route)",
                    "l_dup": "NX_TILE IAU_ENGINE6_RELEASE gid=0 ring=0 route=0 gen=1 x2 (at most one per released route)",
                    "l_missing": "NX_TILE gid=0 ring=0 IAU_ENGINE6_RELEASE lines 2, expected 3 (BIND 4 - RING_END 1: every "
                                 "member but each ring incarnation's last)",
                    "l_last": "NX_TILE gid=0 ring=0 IAU_ENGINE6_RELEASE lines 4, expected 3",
                    "l_rc": "NX_TILE IAU_ENGINE6_RELEASE ctrlr=0 cqid=2 gid=0 ring=0 route=1 gen=1 rc=-116 on a non-fault "
                            "point",
                    "l_resv": "NX_TILE gid=0 ring=0 RING_END reserved 2, expected 1 (BIND 4 - RELEASE 3)",
                    "l_k2": "NX_TILE gid=0 ring=1 IAU_ENGINE6_RELEASE lines 0, expected 1"})
        o = self.run_check()[1]
        self.assertIn("NX_TILE gid=0 ring=0 RING_END reserved 1, expected 2 (BIND 4 - RELEASE 2)", o["l_rc"]["reason"])

    def test_release_private_and_other_modes(self):
        """A private ring's only member is its last: no RELEASE line (P4.7 live: the last-member detach frees the
        gring first); a RELEASE line on a non-6 mode FAILs as every IAU_ENGINE6_ line does."""
        h, t = tile_t.tile_logs(tile_t.ROWS)
        rel = NOTICE + "IAU_ENGINE6_RELEASE ctrlr=0 cqid=1 gid=0 ring=0 route=0 gen=1 rc=0\n"
        self.add("l_priv", base.CLEAN + h, mode=6, qpairs=2, tgt_log=t + rel, engine_cpus="6+7")
        p3 = base.devmodel(1) + base.engine_tgt([(0, 1, 500), (0, 2, 500)])
        self.add("l_m5", base.CLEAN + base.host_engine(2, 1000), mode=5, qpairs=2, engine_cpus="6+7", tgt_log=p3 + rel)
        self.check({"l_priv": "NX_TILE gid=0 ring=0 IAU_ENGINE6_RELEASE lines 1, expected 0",
                    "l_m5": "IAU_ENGINE6_RELEASE lines on a mode 5 point"})


class FixRoundTest(G6Harness):
    """P4.8b review fixes (I1-I3, m1-m8)."""

    def test_i1_cqe_identity_and_ssd_leg(self):
        """I1: cqes_consumed == rec_cpl + rec_err_parked + rec_err_final + rec_abort_req + bad_cid per member on every
        point (member_cq()); without a usable fp_done (fastpath=0, or a mixed group) the SSD leg is the members'
        cqes_consumed, so 100 extra completion records, emitted by the engine and consumed by the host, FAIL also on
        bdev null; with the fast path the identity alone catches a record without a CQE."""
        null = dict(bdev="null", opc=dict((i, {"fp_done": 0}) for i in range(4)),
                    tgt=lambda t: t.replace(" fastpath=1 ", " fastpath=0 "))
        self.g6("i1_null", eng={0: {"rec_cpl": 600}}, **null)
        self.g6("i1_mixed", env=GENV + ";IAU_DEV_FASTPATH_C1=0", eng={2: {"rec_cpl": 600}},
                opc={2: {"fp_done": 0}, 3: {"fp_done": 0}},
                tgt=lambda t: t.replace("DEV_MODEL ctrlr=1 model=sq fastpath=1 ", "DEV_MODEL ctrlr=1 model=sq fastpath=0 "))
        h, t = tile_t.tile_logs(tile_t.ROWS, eng={0: {"rec_cpl": 600}}, opc={0: {"fp_done": 0}, 1: {"fp_done": 0}})
        self.add("i1_priv_null", base.CLEAN + h, mode=6, qpairs=2, tgt_log=t.replace(" fastpath=1 ", " fastpath=0 "),
                 engine_cpus="6+7", bdev="null")
        self.g6("i1_fast", eng={1: {"rec_cpl": 499, "rec_err_final": 0, "bad_cid": 0}})
        o = self.check({"i1_null": "NX_TILE ctrlr=0 qid=1 cqes_consumed 500 != rec_cpl+rec_err_parked+rec_err_final+"
                                   "rec_abort_req+bad_cid 600 (one record or bad_cid per consumed CQE)",
                        "i1_mixed": "NX_TILE gid=0 host records 2104 != engine cqes_consumed 2000 + R_DETACHED 4",
                        "i1_priv_null": "NX_TILE gid=0 host records 601 != engine cqes_consumed 500 + R_DETACHED 1",
                        "i1_fast": "NX_TILE ctrlr=0 qid=2 cqes_consumed 500 != rec_cpl+rec_err_parked+rec_err_final+"
                                   "rec_abort_req+bad_cid 499"})
        self.assertIn("NX_TILE gid=0 host records 2104 != engine cqes_consumed 2000 + R_DETACHED 4", o["i1_null"]["reason"])
        self.assertIn("NX_TILE host records 2104 != engine cqes_consumed 2000 + R_DETACHED 4", o["i1_null"]["reason"])

    def test_i2_dispositions(self):
        """I2: host reissues + releases <= err per STATS (error_record(): one PARKED record, at most one disposition);
        per (gid, ring) flushes + releases + reissues + bad_route == BIND + host dispositions, exact, so neither 50
        extra memberless descriptors nor a lost FLUSH masked by one late disposition pass (private and shared)."""
        # the engine side consistent (5 PARKED records released by the live member): only the host's err=0 is wrong
        self.g6("i2_noerr", env=RENV, eng={0: {"rec_err_parked": 5, "releases": 5}}, hst={0: {"releases": 5}})
        self.g6("i2_br50", env=RENV, eng={0: DISP_ENG}, hst={0: DISP_HOST}, opc={0: DISP_OPC},
                ring={(0, 0): {"bad_route": 50}})
        late = dict(env=RENV, eng={0: {"rec_err_parked": 1, "flushes": 0}}, hst={0: {"err": 1, "releases": 1}})
        self.g6("i2_masked", ring={(0, 0): {"bad_route": 1}}, **late)
        h, t = tile_t.tile_logs(tile_t.ROWS, eng=late["eng"], hst=late["hst"], ring={0: {"bad_route": 1}})
        self.add("i2_masked_priv", base.CLEAN + h, mode=6, qpairs=2, env="SPDK_INV_EXPECT_RETRIES=1", tgt_log=t,
                 engine_cpus="6+7")
        self.check({"i2_noerr": "NX_TILE qid=1 gid=0 route=0 reissues+releases 5 > err 0 (at most one disposition per "
                                "PARKED record)",
                    "i2_br50": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 58 != BIND 4 + host dispositions 4",
                    "i2_masked": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 4 != BIND 4 + host "
                                 "dispositions 1",
                    "i2_masked_priv": "NX_TILE gid=0 ring=0 flushes+releases+reissues+bad_route 1 != BIND 1 + host "
                                      "dispositions 1"})

    def test_i3_private_doorbells(self):
        """I3 on private rings: perf's round-robin qpair choice lets a busy poll of one qpair dirty every ring of its
        ns_ctx, so R = the ns_ctx's qpairs (2 here): sq_mmio <= 2 x (polls - idle_polls) + 2 rings + 2 members (both
        sides pinned); one doorbell per IO on a 91% idle point FAILs."""
        for pid, kw in (("p_db_ok", dict(sq_mmio=1984)), ("p_db", dict(sq_mmio=1985)),
                        ("p_db_storm_lat", dict(idle=910, sq_mmio=1000))):
            h, t = tile_t.tile_logs(tile_t.ROWS, **kw)
            self.add(pid, base.CLEAN + h, mode=6, qpairs=2, tgt_log=t, engine_cpus="6+7")
        o = self.check({"p_db": "NX_TILE PCIE block 0 sq_mmio 1985 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + members + "
                                "host dispositions + abort controls = 1984 (R=2",
                        "p_db_storm_lat": "NX_TILE PCIE block 0 sq_mmio 1000 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + "
                                          "members + host dispositions + abort controls = 184"}, ok=["p_db_ok"])
        self.assertEqual(o["p_db_ok"]["db_per_busy_poll"], "2.0040")

    def test_m1_dispositions_per_ring(self):
        """m1: K=2, dispositions on ring 0 and a FLUSH miscount on ring 1 of the same size: keyed per gid the two would
        cancel; per (gid, ring) ring 1 FAILs and ring 0 is exact."""
        self.g6("m1", k=2, env=GENV + ";SPDK_IAU_RINGS=2;SPDK_INV_EXPECT_RETRIES=1",
                eng={0: {"io_fetched": 500, "reissues": 2, "sqes_written": 502, "cqes_consumed": 502, "rec_err_parked": 2}},
                hst={0: {"err": 2, "retries": 2, "reissues": 2}}, opc={0: {"reads": 502, "fp_done": 502}},
                ring={(0, 1): {"bad_route": 2}})
        o = self.check({"m1": "NX_TILE gid=0 ring=1 flushes+releases+reissues+bad_route 4 != BIND 2 + host dispositions 0"})
        self.assertNotIn("gid=0 ring=0 flushes", o["m1"]["reason"])

    def test_m2_m3_m4_m7_m8(self):
        """m2 GROUP_END lines per gid == its QPAIR lines (non-fault); m3 every IAU_ENGINE6_RING / _BIND / _RING_END /
        _RELEASE line parsed (A10); m4 kept on the last line only (1 -> 0 passes); m8 perf interrupt mode (-E) on a
        mode 6 point FAILs as unsupported (mode 0 does not)."""
        g1 = "IAU_TILE_GROUP_END gid=1 records=601 "
        self.g6("m2", groups=G2W, k=2, cpus="6+7", controllers=1, app_cpus="0+1",
                host=lambda h: "\n".join(x for x in h.splitlines() if not x.startswith(g1)).replace(
                    "IAU_TILE_GROUP_END gid=0 records=601 stray=0 polls=1000 doorbells=501 kept=0 idle_polls=10 sweeps=15 "
                    "attn_calls=2", "IAU_TILE_GROUP_END gid=0 records=601 stray=0 polls=1000 doorbells=501 kept=0 "
                    "idle_polls=10 sweeps=15 attn_calls=2\n" * 2).rstrip("\n") + "\n")
        self.g6("m3_rel", tgt=lambda t: t.replace("IAU_ENGINE6_RELEASE ctrlr=0 cqid=1 ", "IAU_ENGINE6_RELEASE ctrlr=0 sqid=1 "))
        self.g6("m3_end", tgt=lambda t: t.replace("IAU_ENGINE6_RING_END gid=0 ring=0 engine=0",
                                                  "IAU_ENGINE6_RING_END gid=0 ring=0 eng=0"))
        self.g6("m3_bind", tgt=lambda t: t.replace("IAU_ENGINE6_BIND ctrlr=1 qid=2 gid=0", "IAU_ENGINE6_BIND ctrlr=1 sqid=2 gid=0"))
        self.g6("m4_ok", host=lambda h: h.replace("IAU_TILE_GROUP_END gid=0 records=2001 stray=0 polls=1000 doorbells=501 kept=0",
                                                  "IAU_TILE_GROUP_END gid=0 records=2001 stray=0 polls=1000 doorbells=501 kept=1"))
        cmd = "/x/build/bin/spdk_nvme_perf -r a -w randread -o 4096 -q 128 -t 20 -E\n"
        self.g6("m8", cmd=cmd)
        self.add("m8_m0", base.CLEAN, cmd=cmd)
        o = self.check({"m2": "NX_TILE gid=0 IAU_TILE_GROUP_END lines 3, expected 2 (one per IAU_TILE_QPAIR of the gid)",
                        "m3_rel": "NX_TILE IAU_ENGINE6_RELEASE lines 3, parsed 2 (an unparsed format: A10)",
                        "m3_end": "NX_TILE IAU_ENGINE6_RING_END lines 1, parsed 0 (an unparsed format: A10)",
                        "m3_bind": "NX_TILE IAU_ENGINE6_BIND lines 4, parsed 3 (an unparsed format: A10)",
                        "m8": "NX_TILE perf interrupt mode (-E) on a mode 6 point: unsupported"}, ok=["m4_ok", "m8_m0"])
        self.assertIn("NX_TILE gid=1 IAU_TILE_GROUP_END lines 1, expected 2", o["m2"]["reason"])


def drop_pcie(h, keep=()):
    """The host log without its PCIE transport blocks' lines (keep: the block-line prefixes to keep)."""
    out, inb = [], False
    for x in h.splitlines():
        if x == "PCIE transport:":
            inb = True
        if not inb or any(x.strip().startswith(k) for k in keep):
            out.append(x)
        if "pcie_stats:" in x:
            inb = False
    return "\n".join(out) + "\n"


class FollowUpTest(G6Harness):
    """P4.8b re-review follow-ups: a missing PCIE block FAILs, interrupt mode from the parsed argv, edge fixtures."""

    def test_pcie_blocks_required(self):
        """Every mode 6 point: exactly one complete PCIE transport block (polls, idle_polls, sq_mmio) per perf poll
        group; none, an incomplete one, or one too few FAILs (private and group)."""
        h, t = tile_t.tile_logs(tile_t.ROWS)
        self.add("b_none_priv", base.CLEAN + drop_pcie(h), mode=6, qpairs=2, tgt_log=t, engine_cpus="6+7")
        self.add("b_noidle_priv", base.CLEAN + "\n".join(x for x in h.splitlines() if "idle_polls:" not in x) + "\n",
                 mode=6, qpairs=2, tgt_log=t, engine_cpus="6+7")
        self.g6("b_none_grp", host=drop_pcie)
        self.g6("b_nosq_grp", host=lambda h: h.replace(" sq_mmio=500 cq_mmio=0", " cq_mmio=0"))
        h2, t2 = tile_t.tile_logs([(0, 1, 300), (0, 2, 300), (1, 1, 300), (1, 2, 300)], controllers=2, n_ctx=2)
        one = h2[:h2.index("PCIE transport:")] + h2[h2.index("PCIE transport:", h2.index("PCIE transport:") + 1):]
        self.add("b_short_priv", base.CLEAN + one, mode=6, qpairs=2, controllers=2, tgt_log=t2, engine_cpus="6+7")
        o = self.check({"b_none_priv": "NX_TILE PCIE transport blocks 0 (complete: polls, idle_polls, sq_mmio 0), expected 1",
                        "b_noidle_priv": "NX_TILE PCIE transport blocks 1 (complete: polls, idle_polls, sq_mmio 0), expected 1",
                        "b_none_grp": "NX_TILE PCIE transport blocks 0 (complete: polls, idle_polls, sq_mmio 0), expected 1",
                        "b_nosq_grp": "NX_TILE PCIE transport blocks 1 (complete: polls, idle_polls, sq_mmio 0), expected 1",
                        "b_short_priv": "NX_TILE PCIE transport blocks 1 (complete: polls, idle_polls, sq_mmio 1), "
                                        "expected 2"})
        self.assertEqual(o["b_none_grp"]["db_per_busy_poll"], "")

    def test_m8_argv_forms(self):
        """Interrupt mode as getopt_long reads perf's argv: -E, bundled (-GE, -LE), --enable-interrupt and its unique
        abbreviations (--enable-i, --enable-inter), the = form; not a value of an option that takes one (-c0xE,
        --logflag -E, --trace-file -E), not --enable-debug."""
        base_cmd = "/x/build/bin/spdk_nvme_perf -r a -w randread -o 4096 -q 128 -t 20 %s\n"
        yes = ("-E", "-GE", "-LE", "--enable-interrupt", "--enable-i", "--enable-inter", "--enable-interrupt=1")
        no = ("-c0xE", "--logflag -E", "--trace-file -E", "--enable-debug", "--enable-", "-G")
        for i, a in enumerate(yes):
            self.g6("y%d" % i, cmd=base_cmd % a)
        for i, a in enumerate(no):
            self.g6("n%d" % i, cmd=base_cmd % a)
        self.check(dict(("y%d" % i, "NX_TILE perf interrupt mode (-E) on a mode 6 point: unsupported") for i in range(len(yes))),
                   ok=["n%d" % i for i in range(len(no))])
        self.assertTrue(check_l.perf_interrupt(["-q", "128", "-GE"]))
        self.assertFalse(check_l.perf_interrupt(["-o", "-E"]))          # -o takes an argument: "-E" is it

    def test_reviewer_edges(self):
        """Edge fixtures for the re-review's surviving mutants: an unparsed IAU_ENGINE6_RING line (m3); dispositions =
        err + 1 (the host rule's edge); a private worker-group point at its PCIE bound with R = the ns_ctx's 2 qpairs
        (not the poll group's 4); a PCIE bound that needs the dispositions term; a K=2 group PCIE edge (R = K)."""
        self.g6("e_ring", tgt=lambda t: t.replace("IAU_ENGINE6_RING gid=0 ring=0 nk=1 engine=0",
                                                  "IAU_ENGINE6_RING gid=0 ring=0 nk=1 eng=0"))
        self.g6("e_err1", env=RENV, eng={0: {"rec_err_parked": 5, "reissues": 3, "releases": 2, "io_fetched": 500,
                                              "sqes_written": 503, "cqes_consumed": 503}},
                hst={0: {"err": 4, "retries": 3, "reissues": 3, "releases": 2}}, opc={0: DISP_OPC})
        rows = [(0, 1, 300), (0, 2, 300), (1, 1, 300), (1, 2, 300)]
        for pid, sq in (("e_wg_ok", 1988), ("e_wg", 1989)):     # 2 x 990 + 4 rings + 4 members
            h, t = tile_t.tile_logs(rows, controllers=2, n_ctx=1, sq_mmio=sq)
            h = h.replace("PCIE transport:", "PERF_WORKER_GROUP lcore=0 ns_ctx=2 qpairs=4\nPCIE transport:")
            self.add(pid, base.CLEAN + h, mode=6, qpairs=2, controllers=2, env="SPDK_PERF_WORKER_GROUP=1", tgt_log=t,
                     engine_cpus="6+7")
        for pid, sq in (("e_disp_ok", 999), ("e_disp", 1000)):  # 990 + 1 ring + 4 members + 4 dispositions
            self.g6(pid, env=RENV, eng={0: DISP_ENG}, hst={0: DISP_HOST}, opc={0: DISP_OPC}, sq_mmio=sq)
        for pid, sq in (("e_k2_ok", 1986), ("e_k2", 1987)):     # 2 x 990 + 2 rings + 4 members
            self.g6(pid, k=2, sq_mmio=sq)
        self.check({"e_ring": "NX_TILE IAU_ENGINE6_RING lines 1, parsed 0 (an unparsed format: A10)",
                    "e_err1": "NX_TILE qid=1 gid=0 route=0 reissues+releases 5 > err 4",
                    "e_wg": "NX_TILE PCIE block 0 sq_mmio 1989 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + members + "
                            "host dispositions + abort controls = 1988 (R=2",
                    "e_disp": "NX_TILE PCIE block 0 sq_mmio 1000 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + members + "
                              "host dispositions + abort controls = 999 (R=1",
                    "e_k2": "NX_TILE PCIE block 0 sq_mmio 1987 > R x (polls - idle_polls) + K x floor(records / db_batch) + rings + queued + members + "
                            "host dispositions + abort controls = 1986 (R=2"}, ok=["e_wg_ok", "e_disp_ok", "e_k2_ok"])


# P4.8e: the fixtures' OWN copy of the mid-pass doorbell term (check_l.tile_db_mid_pass), K x floor(records / N), 0 at
# N = 0. CONFIRMED by the P4.8e fix round (72533ba5, chunks round-robin across the K rings): per busy pass the
# doorbells are <= K x (1 + rounds with a full chunk) <= K + K x floor(R / N). The boundary fixtures are computed from
# it.
MID = lambda k, records, n: k * (records // n) if n > 0 else 0


class DbBatchTest(G6Harness):
    """P4.8e: the group pass's doorbell policy (SPDK_IAU_DB_BATCH, OPS db_batch=, the mid-pass doorbell term)."""

    def test_ops_evidence(self):
        """OPS db_batch= equals the knob when set, 64 (NVME_IAU_DB_BATCH_DEFAULT, P4.8f) on a group run without it, 0
        without the group; an absent key is a host library before P4.8e (0): fine without the knob, a FAIL with it (lever
        evidence); without SPDK_IAU_GROUP=1 only 0 is allowed (a no-op printing db_batch=0, decision m3), a non-zero
        value FAILs (the host refuses it); on a non-6 mode the knob FAILs as every v6 knob. A snapshot built before the
        P4.8f default change (nx-p4a4, TILE_DB_BATCH_DEFAULT_BY_VARIANT) prints its own default, 32."""
        self.g6("d_def", db_batch=64)
        self.g6("d_def_old32", db_batch=32)
        self.g6("d_p4a4", db_batch=32, variant="nx-p4a4")
        self.g6("d_p4a4_bad", db_batch=64, variant="nx-p4a4")
        self.g6("d_p4a4_knob", env=GENV + ";SPDK_IAU_DB_BATCH=16", db_batch=16, variant="nx-p4a4")
        self.g6("d_knob", env=GENV + ";SPDK_IAU_DB_BATCH=8", db_batch=8)
        self.g6("d_off", env=GENV + ";SPDK_IAU_DB_BATCH=0", db_batch=0)
        self.g6("d_old")                                                  # pre-P4.8e: no db_batch key, no knob
        self.g6("d_def_bad", db_batch=0)
        self.g6("d_knob_bad", env=GENV + ";SPDK_IAU_DB_BATCH=8", db_batch=32)
        self.g6("d_knob_old", env=GENV + ";SPDK_IAU_DB_BATCH=8")
        h, t = tile_t.tile_logs(tile_t.ROWS)
        h0 = h.replace("ring_entries=16384\n", "ring_entries=16384 group=0 db_batch=0\n").replace(
            " kept=0\n", " kept=0 idle_polls=10 sweeps=0 attn_calls=0\n")
        self.add("d_priv", base.CLEAN + h0, mode=6, qpairs=2, tgt_log=t, engine_cpus="6+7")
        self.add("d_priv_bad", base.CLEAN + h0.replace("db_batch=0", "db_batch=32"), mode=6, qpairs=2, tgt_log=t,
                 engine_cpus="6+7")
        self.add("d_priv_knob", base.CLEAN + h0, mode=6, qpairs=2, env="SPDK_IAU_DB_BATCH=8", tgt_log=t,
                 engine_cpus="6+7")
        self.add("d_priv_knob0", base.CLEAN + h0, mode=6, qpairs=2, env="SPDK_IAU_DB_BATCH=0", tgt_log=t,
                 engine_cpus="6+7")
        self.add("d_m4", base.CLEAN, mode=4, env="SPDK_IAU_DB_BATCH=8")
        self.check({"d_def_bad": "NX_TILE IAU_TILE_OPS db_batch=0, expected 64 (SPDK_IAU_DB_BATCH unset: the group default)",
                    "d_def_old32": "NX_TILE IAU_TILE_OPS db_batch=32, expected 64 (SPDK_IAU_DB_BATCH unset: the group "
                                   "default)",
                    "d_p4a4_bad": "NX_TILE IAU_TILE_OPS db_batch=64, expected 32 (SPDK_IAU_DB_BATCH unset: the group "
                                  "default)",
                    "d_knob_bad": "NX_TILE IAU_TILE_OPS db_batch=32, expected 8 (SPDK_IAU_DB_BATCH)",
                    "d_knob_old": "NX_TILE SPDK_IAU_DB_BATCH=8 but IAU_TILE_OPS has no db_batch= (the lever did not switch on)",
                    "d_priv_bad": "NX_TILE IAU_TILE_OPS db_batch=32, expected 0 (SPDK_IAU_DB_BATCH unset: 0 without the group)",
                    "d_priv_knob": "NX_TILE SPDK_IAU_DB_BATCH=8 without SPDK_IAU_GROUP=1 (only 0 is allowed without the "
                                   "group",
                    "d_m4": "NX_TILE v6 knob on a mode 4 point: SPDK_IAU_DB_BATCH"},
                   ok=["d_def", "d_knob", "d_off", "d_old", "d_priv", "d_priv_knob0", "d_p4a4", "d_p4a4_knob"])

    def test_mid_pass_bound(self):
        """sq_mmio / doorbells <= R x (polls - idle_polls) + MID + rings + queued + members + host dispositions, MID =
        K x floor(records / N), N = db_batch (0 at N = 0 and for an older log without the key). A 91% idle point: 90
        busy polls, 2004 records (the last GROUP_END), 1 ring, 4 members. At N=32 the bound passes at exactly its
        value and FAILs one above (PCIE block and GROUP_END), and one doorbell per IO (2000) FAILs; K=2 doubles the
        busy and mid terms; N=0 has no mid term; N=1 allows one doorbell per record."""
        lat = dict(idle=910, db0=0)                             # PCIE: 1000 polls, 910 idle; GROUP_END 1003 / 913
        b32 = 90 + MID(1, 2004, 32) + 1 + 4
        b0 = 90 + MID(1, 2004, 0) + 1 + 4
        bk2 = 2 * 90 + MID(2, 2004, 32) + 2 + 4
        b1 = 90 + MID(1, 2004, 1) + 1 + 4
        for pid, db in (("b32_ok", b32), ("b32", b32 + 1), ("b32_storm", 2000)):
            self.g6(pid, env=GENV + ";SPDK_IAU_DB_BATCH=32", db_batch=32, sq_mmio=db, end={0: {"doorbells": db}}, **lat)
        for pid, db in (("b0_ok", b0), ("b0", b0 + 1)):
            self.g6(pid, env=GENV + ";SPDK_IAU_DB_BATCH=0", db_batch=0, sq_mmio=db, end={0: {"doorbells": db}}, **lat)
        self.g6("bold", sq_mmio=b0 + 1, end={0: {"doorbells": b0 + 1}}, **lat)    # no key: N = 0
        for pid, db in (("bk2_ok", bk2), ("bk2", bk2 + 1)):
            self.g6(pid, k=2, env=GENV + ";SPDK_IAU_RINGS=2;SPDK_IAU_DB_BATCH=32", db_batch=32, sq_mmio=db,
                    end={0: {"doorbells": db}}, **lat)
        self.g6("b1_ok", env=GENV + ";SPDK_IAU_DB_BATCH=1", db_batch=1, sq_mmio=b1, end={0: {"doorbells": b1}}, **lat)
        frag = "NX_TILE gid=0 doorbells %d > K x (polls - idle_polls) + K x floor(records / db_batch) + K + queued + " \
               "members + host dispositions + abort controls = %d"
        o = self.check({"b32": frag % (b32 + 1, b32), "b32_storm": frag % (2000, b32), "b0": frag % (b0 + 1, b0),
                        "bold": frag % (b0 + 1, b0), "bk2": frag % (bk2 + 1, bk2)},
                       ok=["b32_ok", "b0_ok", "bk2_ok", "b1_ok"])
        for pid, n in (("b32", b32 + 1), ("b32_storm", 2000)):
            self.assertIn("NX_TILE PCIE block 0 sq_mmio %d > R x (polls - idle_polls) + K x floor(records / db_batch) + "
                          "rings + queued + members + host dispositions + abort controls = %d (R=1" % (n, b32), o[pid]["reason"])
        self.assertEqual((b32, b0, bk2), (157, 95, 310))      # confirmed P4.8e formula (72533ba5)
        self.assertGreater(2000, 10 * b32)                    # one doorbell per IO is >10x the bound at N=32
        for k, rec, n in ((1, 2004, 32), (2, 2004, 32), (2, 31, 32), (1, 64, 32), (3, 999, 0)):
            self.assertEqual(check_l.tile_db_mid_pass(k, rec, n), MID(k, rec, n))

    def test_round_robin_pass(self):
        """The fix round's round-robin shape (72533ba5): K=2, N=8, one busy pass of R=30 records, 15 per ring, in
        rounds A8 B8 | A7 B7: one round with full chunks, so 4 doorbells <= K x (1 + 1); the bound K + K x floor(R/N)
        = 2 + 2 x 3 = 8. As a point (SYNTHETIC counters of that one pass): perf's PCIE block polls 1, idle 0, sq_mmio 4;
        the gid's GROUP_END after the 4 leaves (polls 4, idle 3: one busy poll; records 30; doorbells 4 + 4 FLUSHes).
        It passes."""
        self.assertEqual(2 + check_l.tile_db_mid_pass(2, 30, 8), 8)
        self.assertEqual(2 + MID(2, 30, 8), 8)
        rr = [[(0, 1, 7), (0, 2, 7), (1, 1, 6), (1, 2, 6)]]   # rings A (routes 0, 2) and B (1, 3): 7+6+2 R_DETACHED each
        self.g6("rr8", groups=rr, k=2, env=GENV + ";SPDK_IAU_RINGS=2;SPDK_IAU_DB_BATCH=8", db_batch=8, polls=1,
                idle=0, sq_mmio=4, db0=4)
        o = self.check({}, ok=["rr8"])
        self.assertEqual(o["rr8"]["tile_records"], "30")
        self.assertEqual(o["rr8"]["db_per_busy_poll"], "4.0000")

    def test_two_workers_sum(self):
        """Two perf workers (two shared gids, two PCIE blocks): a block's mid-pass term counts every shared gid's records
        (blocks cannot be mapped to gids): MID over 602 + 602 records per block; the GROUP_END term is per gid (MID over
        602)."""
        two = dict(groups=G2W, k=1, cpus="6+7", controllers=1, app_cpus="0+1", db_batch=32, idle=910, db0=0,
                   env=GENV + ";SPDK_IAU_DB_BATCH=32")
        pcie, gend = 90 + MID(1, 602 + 602, 32) + 1 + 4, 90 + MID(1, 602, 32) + 1 + 2
        self.g6("w_ok", sq_mmio=pcie, end={0: {"doorbells": gend}, 1: {"doorbells": gend}}, **two)
        self.g6("w_pcie", sq_mmio=pcie + 1, **two)
        self.g6("w_end", end={1: {"doorbells": gend + 1}}, **two)
        self.check({"w_pcie": "NX_TILE PCIE block 0 sq_mmio %d > " % (pcie + 1), "w_end": "NX_TILE gid=1 doorbells %d > "
                    % (gend + 1)}, ok=["w_ok"])
        self.assertEqual((pcie, gend), (132, 111))            # confirmed P4.8e formula (72533ba5)


class LastLineTest(unittest.TestCase):
    def test_last_line_per_gid(self):
        """The LAST GROUP_END line of a gid holds its totals (printed per leave, group-cumulative), not the largest
        value: a non-cumulative sequence is a FAIL of its own (x_mono) and the totals are the last line's."""
        h = ["IAU_TILE_GROUP_END gid=0 records=600 stray=0 polls=2 doorbells=2 kept=0",
             "IAU_TILE_GROUP_END gid=0 records=300 stray=0 polls=1 doorbells=1 kept=0"]
        t = [NOTICE + "IAU_ENGINE6_RING_END gid=0 ring=0 engine=0 records_emitted=300"]
        self.assertEqual(check_l.tile_records(h, t), (300, 300))
        self.assertEqual(check_l.tile_group_records(h, t)["0"]["host"], 300)


class GroupFaultTest(unittest.TestCase):
    """The P4.12 path in process (as test_inv_check_l_tile.PerfFaultP412Test): on a fault point the non-fault-only group
    rules (FLUSH sum, RELEASE count / rc / reserved, the SSD leg of the three-way, stray, kept, the route sequence)
    are off;
    the RELEASE gen match and the host == engine records per group stay."""

    def setUp(self):
        self.saved = check_l.TILE_PERF_FAULT_EVIDENCE
        check_l.TILE_PERF_FAULT_EVIDENCE = re.compile(r"PERF_FAULT_P412_STANDIN\b")

    def tearDown(self):
        check_l.TILE_PERF_FAULT_EVIDENCE = self.saved

    def reasons(self, env, end_dup=False, **over):
        h, t = g6_logs(G4, **over)
        if end_dup:                                                      # a gid-0 GROUP_END line twice (equal values)
            l0 = next(x for x in h.splitlines() if x.startswith("IAU_TILE_GROUP_END gid=0 "))
            h = h.replace(l0 + "\n", l0 + "\n" + l0 + "\n", 1)
        hl = [x.strip() for x in (base.CLEAN + h).splitlines()] + ["PERF_FAULT_P412_STANDIN aborts=1"]
        return check_l.check_tile(hl, 6, [x.strip() for x in t.splitlines()], "tgt.log", 4, "6", 2, env, {}, "fastpath",
                                "0")

    def test_fault_relaxes_group_rules(self):
        f = {"SPDK_PERF_FAULT": "1", "SPDK_IAU_GROUP": "1", "SPDK_PERF_WORKER_GROUP": "1"}
        gap = {3: {"route": 4}}
        self.assertEqual(self.reasons(f, eng={0: {"rec_timeout": 1}, 1: {"flushes": 0}, 3: {"route": 4}}, qp=gap,
                                      bind=gap, hst=gap, rel={0: DROP, 1: {"rc": -2}},
                                      end={0: {"kept": 1, "stray": 2}}), [])
        r = self.reasons(f, qp={1: {"route": 0}})                        # m7: a rejoin prints a route again
        self.assertFalse([x for x in r if "on more than one IAU_TILE_QPAIR" in x], r)
        r = self.reasons(f, end_dup=True)                                # m2: a rejoin leaves once more
        self.assertFalse([x for x in r if "one per IAU_TILE_QPAIR of the gid" in x], r)
        self.assertIn("NX_TILE IAU_TILE_GROUP_END lines 5, expected 4", r)
        r = self.reasons(f, rel={0: {"gen": 3}}, end={0: {"records": 2003}})
        self.assertIn("NX_TILE IAU_ENGINE6_RELEASE ctrlr=0 cqid=1 gid=0 ring=0 route=0 gen=3: its IAU_ENGINE6_BIND gen is 1",
                      r)
        self.assertIn("NX_TILE gid=0 host records 2003 != engine records_emitted 2004", r)



class GroupDriftTest(unittest.TestCase):
    """The P4.8 evidence formats check_l reads, against the C sources (as test_inv_check_l_tile.TileDriftTest)."""
    HC = tile_t.TileDriftTest.HC
    VU = tile_t.TileDriftTest.VU

    def test_formats(self):
        m = check_l.TILE_OPS.search(tile_t.sample(tile_t.c_fmt(self.HC, "IAU_TILE_OPS tile=")))
        self.assertIsNotNone(m)
        self.assertEqual(m.group(6), "1")                       # group=%u is read (the lever evidence)
        self.assertEqual(m.group(7), "1")                       # db_batch=%u (P4.8e)
        line = tile_t.sample(tile_t.c_fmt(self.VU, "IAU_ENGINE6_RELEASE ctrlr="))
        self.assertRegex(line, check_l.ENG6_RELEASE)
        self.assertEqual(check_l.ENG6_RELEASE.search(line).groups(), ("1",) * 7)
        # every JOIN_REFUSED / RESET_REFUSED variant in the source is caught by name (TILE_HOST_BAD)
        fmts = refusal_formats()
        src = read(self.HC)
        self.assertEqual(len(fmts), src.count('"IAU_TILE_JOIN_REFUSED ') + src.count('"IAU_TILE_RESET_REFUSED '))
        for name, line in fmts:
            self.assertEqual(check_l.TILE_HOST_BAD.search(line).group(0), name, line)
        self.assertIn('"IAU_TILE_GROUP gid=%u k=%u entries=%u stride=%u private=0\\n", g->gid, g->k, e, stride', src)

    def test_perf_option_tables(self):
        """m8: check_l's copies of perf's getopt tables (perf.c PERF_GETOPT_SHORT, the arg-taking long options) and the
        interrupt option: 'E' a flag (no argument), --enable-interrupt no_argument, PERF_INTERRUPT_MIN its shortest
        unique prefix among perf's long option names (getopt_long abbreviations)."""
        src = read(os.path.join(ROOT, "spdk", "app", "spdk_nvme_perf", "perf.c"))
        self.assertEqual(re.search(r'#define PERF_GETOPT_SHORT "([^"]*)"', src).group(1), check_l.PERF_GETOPT_SHORT)
        tab = src[src.index("static const struct option g_perf_cmdline_opts[] = {"):]
        tab = tab[:tab.index("\n};")]
        longs = re.findall(r'\{"([^"]*)",\s*(no_argument|required_argument|optional_argument)', tab)
        self.assertEqual(tuple(n for n, h in longs if h != "no_argument"), check_l.PERF_LONG_ARG)
        self.assertIn(("enable-interrupt", "no_argument"), longs)
        self.assertIn("#define PERF_ENABLE_INTERRUPT\t'E'", src)
        short = check_l.PERF_GETOPT_SHORT
        self.assertIn("E", short)
        self.assertNotEqual(short[short.index("E") + 1:short.index("E") + 2], ":")
        names = [n for n, _ in longs]
        L = next(L for L in range(1, len("enable-interrupt") + 1)
                 if not any(n != "enable-interrupt" and n.startswith("enable-interrupt"[:L]) for n in names))
        self.assertEqual("enable-interrupt"[:L], check_l.PERF_INTERRUPT_MIN)

    def test_defaults(self):
        """SPDK_IAU_RINGS / SPDK_IAU_RING_ENTRIES defaults (env_u32(name, lo, hi, default, ...) in nvme_iau.c)."""
        src = read(self.HC)
        self.assertRegex(src, r'env_u32\("SPDK_IAU_RINGS", 1, IAU_TILE_MAX_K, %d,' % check_l.TILE_DEFAULT_RINGS)
        self.assertRegex(src, r'env_u32\("SPDK_IAU_RING_ENTRIES", 64, 65535, NVME_IAU_RING_ENTRIES_DEFAULT,')
        self.assertRegex(src, r'env_u32\("SPDK_IAU_DB_BATCH", 0, 65535, NVME_IAU_DB_BATCH_DEFAULT,')
        self.assertRegex(read(tile_t.TileDriftTest.H), r"#define NVME_IAU_DB_BATCH_DEFAULT\s+%du" % check_l.TILE_DEFAULT_DB_BATCH)
        self.assertIn("c.db_batch = 0;", src)                   # without the group (IAU_TILE_OPS db_batch=0)

    def test_engine_pick_and_release_walk(self):
        """The rules' code facts: ring k of gid on engine (gid + k) mod n_engines; a RELEASE only from a listed gring
        (a ring's last member's detach frees it first); the shared-ring detach emits R_DETACHED for a non-last member."""
        vu = read(self.VU)
        self.assertIn("uint32_t e = (uint32_t)(((uint64_t)gid + k) % vt->n_engines), lcore;", vu)
        self.assertIn("TAILQ_FOREACH(gr, &vt->grings, link) {\n\t\tfor (r = 0; r < IAU_TILE_MAX_ROUTES; r++) {", vu)
        ec = read(tile_t.TileDriftTest.EC)
        self.assertIn("last = emit && r->n == 1;", ec)
        self.assertIn("if (emit && !last) {", ec)


class PcieRejoinTest(unittest.TestCase):
    """P13 nx_p13_cores k = 2: a second worker's teardown lines cut a PCIE block's idle_polls line, in the shapes of
    the run logs (stripped): key alone, key glued to the first foreign line, before or after the colon, foreign line
    IAU_TILE_STATS or PERF_IDLE_TIME; made-up numbers."""
    END = "IAU_TILE_GROUP_END gid=0 records=7 stray=0 polls=100"
    TS = "IAU_TILE_STATS gid=0 route=0 qid=1 gen=1"
    IT = "PERF_IDLE_TIME lcore=1 idle_tsc=5 window_tsc=9"
    # (cut key line, foreign line on its own line or None, rest, the foreign line expected after the rejoin)
    SHAPES = [("idle_polls", TS, ":          60", TS),
              ("idle_polls" + TS, None, ":          60", TS),
              ("idle_polls: " + TS, None, "60", TS),
              ("idle_polls:  " + IT, None, "60", IT)]

    def cut(self, key_line, own, tail):
        return (["PCIE transport:", "polls:               100", key_line] + ([own] if own else []) + [self.END] +
                ([tail] if tail else []) +
                ["completions:         40", "pcie_stats: polls=100 completions=40 sq_mmio=3 cq_mmio=0"])

    def test_shapes_rejoin(self):
        for key_line, own, tail, foreign in self.SHAPES:
            h = check_l.pcie_rejoin(self.cut(key_line, own, tail))
            self.assertEqual(check_l.pcie_blocks(h), [{"polls": 100, "idle_polls": 60, "completions": 40, "sq_mmio": 3}])
            self.assertIn(foreign, h)
            self.assertIn(self.END, h)
            self.assertAlmostEqual(check_l.host_idle_frac(h), 0.6)

    def test_no_remainder_or_two_colons_stays_incomplete(self):
        for key_line, own, tail in [("idle_polls", self.TS, None), ("idle_polls: " + self.TS, None, ":          60")]:
            h = check_l.pcie_rejoin(self.cut(key_line, own, tail))
            self.assertNotIn("idle_polls", check_l.pcie_blocks(h)[0])

    def test_clean_block_unchanged(self):
        h = ["PCIE transport:", "polls:               100", "idle_polls:          60",
             "pcie_stats: polls=100 completions=40 sq_mmio=3 cq_mmio=0", "idle_polls", ": 5"]
        self.assertEqual(check_l.pcie_rejoin(h), h)


class DbTmoTest(G6Harness):
    """P14: the group pass's doorbell timeout (SPDK_IAU_DB_TMO_NS, OPS db_tmo_ns=, GROUP_END tmo_rounds=)."""

    def test_ops_evidence(self):
        """OPS db_tmo_ns= equals the knob on a group run, 0 without it; absent = a library before P14 (fine without the
        knob, a FAIL with a non-zero knob); a non-zero knob without SPDK_IAU_GROUP=1 or on a non-6 mode FAILs."""
        self.g6("t_knob", env=GENV + ";SPDK_IAU_DB_TMO_NS=10000", db_batch=64, ops={"db_tmo_ns": 10000})
        self.g6("t_unset", db_batch=64, ops={"db_tmo_ns": 0})
        self.g6("t_old", db_batch=64)
        self.g6("t_knob0", env=GENV + ";SPDK_IAU_DB_TMO_NS=0", db_batch=64, ops={"db_tmo_ns": 0})
        self.g6("t_bad", env=GENV + ";SPDK_IAU_DB_TMO_NS=10000", db_batch=64, ops={"db_tmo_ns": 5000})
        self.g6("t_silent", db_batch=64, ops={"db_tmo_ns": 10000})
        self.g6("t_absent", env=GENV + ";SPDK_IAU_DB_TMO_NS=10000", db_batch=64)
        self.add("t_m4", base.CLEAN, mode=4, env="SPDK_IAU_DB_TMO_NS=10000")
        self.check({"t_bad": "NX_TILE IAU_TILE_OPS db_tmo_ns=5000, expected 10000 (SPDK_IAU_DB_TMO_NS)",
                    "t_silent": "NX_TILE IAU_TILE_OPS db_tmo_ns=10000, expected 0 (SPDK_IAU_DB_TMO_NS unset)",
                    "t_absent": "NX_TILE SPDK_IAU_DB_TMO_NS=10000 but IAU_TILE_OPS has no db_tmo_ns= (the lever did "
                                "not switch on)",
                    "t_m4": "NX_TILE v6 knob on a mode 4 point: SPDK_IAU_DB_TMO_NS"},
                   ok=["t_knob", "t_unset", "t_old", "t_knob0"])

    def test_bound_counts_tmo_rounds(self):
        """The doorbell bound adds K x tmo_rounds (the last GROUP_END) to the P4.8e terms; tmo_rounds > 0 with
        db_tmo_ns 0 FAILs (a lever on silently). Same 91 % idle point as DbBatchTest.test_mid_pass_bound, N = 32."""
        lat = dict(idle=910, db0=0)
        env = GENV + ";SPDK_IAU_DB_BATCH=32;SPDK_IAU_DB_TMO_NS=10000"
        b = 90 + MID(1, 2004, 32) + 7 + 1 + 4                  # 7 timer rounds x K = 1
        for pid, db in (("tr_ok", b), ("tr", b + 1)):
            self.g6(pid, env=env, db_batch=32, ops={"db_tmo_ns": 10000}, sq_mmio=db,
                    end={0: {"doorbells": db, "tmo_rounds": 7}}, **lat)
        self.g6("tr_silent", env=GENV + ";SPDK_IAU_DB_BATCH=32", db_batch=32, ops={"db_tmo_ns": 0},
                end={0: {"tmo_rounds": 3}}, **lat)
        self.check({"tr": "NX_TILE PCIE block 0 sq_mmio %d > " % (b + 1),
                    "tr_silent": "NX_TILE gid=0 tmo_rounds=3 with IAU_TILE_OPS db_tmo_ns=0 (a lever on silently)"},
                   ok=["tr_ok"])


class HostLeverTest(G6Harness):
    """P14: the host levers Fix A / B / C (OPS fix_fwd= cb_cache= desc_nt=)."""

    def test_ops_evidence(self):
        """Each key equals "1" iff its knob is exactly "1"; absent keys are fine without the knob, a FAIL with it; a
        knob on a non-6 mode FAILs."""
        K = dict(fix_fwd=0, cb_cache=0, desc_nt=0)
        for key, knob in (("fix_fwd", "SPDK_IAU_FIX_FWD"), ("cb_cache", "SPDK_IAU_CB_CACHE"),
                          ("desc_nt", "SPDK_IAU_DESC_NT")):
            on = dict(K, **{key: 1})
            self.g6("h_ok_" + key, env=GENV + ";%s=1" % knob, db_batch=64, ops=dict(on))
            self.g6("h_bad_" + key, env=GENV + ";%s=1" % knob, db_batch=64, ops=dict(K))
            self.g6("h_silent_" + key, db_batch=64, ops=dict(on))
            self.g6("h_absent_" + key, env=GENV + ";%s=1" % knob, db_batch=64)
            self.add("h_m4_" + key, base.CLEAN, mode=4, env="%s=1" % knob)
        self.g6("h_off", db_batch=64, ops=dict(K))
        self.g6("h_old", db_batch=64)
        exp = {}
        for key, knob in (("fix_fwd", "SPDK_IAU_FIX_FWD"), ("cb_cache", "SPDK_IAU_CB_CACHE"),
                          ("desc_nt", "SPDK_IAU_DESC_NT")):
            exp["h_bad_" + key] = "NX_TILE IAU_TILE_OPS %s=0, expected 1 (%s)" % (key, knob)
            exp["h_silent_" + key] = "NX_TILE IAU_TILE_OPS %s=1, expected 0 (%s)" % (key, knob)
            exp["h_absent_" + key] = "NX_TILE %s=1 but IAU_TILE_OPS has no %s= (the lever did not switch on)" % (knob, key)
            exp["h_m4_" + key] = "NX_TILE v6 knob on a mode 4 point: " + knob
        self.check(exp, ok=["h_ok_fix_fwd", "h_ok_cb_cache", "h_ok_desc_nt", "h_off", "h_old"])


if __name__ == "__main__":
    unittest.main()
