"""Task 13: check_l.py check_iau2 (mode 7 evidence rules) and the mode 7 plumbing of gen_inv_points.py.
Logs are SYNTHETIC canned lines in the C formats (nvme_iau2.c, vfio_user_iau2.c, vfio_user.c), not measurements."""
import os
import re
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "inv"))
import check_l  # noqa: E402

ENV = {"SPDK_PERF_WORKER_GROUP": "1", "SPDK_DB_COST_NS": "130", "SPDK_DB_COST_IAU_NS": "130"}
STATS = dict(submitted=1000, records=1000, busy=0, exc=0, doorbells=20, lines=501, cb_fallback=0, core=0, declined=0,
             req=0, split_children=0, fused=0, resent=0, retries=0, giveups=0, aborts=0, cancelled=0, drvcmds=0, ended=0,
             xinst=0, refused_inflight=0, refused_room=0, queued_max=0, refused_free=0)
ENGINE = dict(engines=1, busy=0.5, fetched_lines=501, admitted=1000, busy_recs=0, bad=0, cmds=1000, cpls=1000,
              dropped=0, records=1000, lines=501, quarantined=0)
DRIVE = dict(cmds=1000, list_reads=0, list_bad=0, host_db_ignored=0, cpl_foreign=0)


def line(tag, d):
    return tag + " " + " ".join("%s=%s" % kv for kv in d.items())


def logs(stats=(STATS,), engine=(ENGINE,), drive=(DRIVE,), ops=True, dbcost=True, **drop):
    h = ["IAU2_OPS desc_lines=8 rec_lines=8 queues_per_drive=2 queue_positions=512 detach_us=100 db_batch=64 "
         "max_inflight=256 reset=giveup"] if ops else []
    h += ["MD_DBCOST ssd_ns=130 iau_ns=130 ticks=1 iau_ticks=1"] if dbcost else []
    h += [line("IAU2_STATS", s) for s in stats]
    t = ["[notice] " + line("IAU2_ENGINE", e) for e in engine] + ["[notice] IAU2_ENGINE_BUSY engine=0 busy=0.500 passes=9",
                                                                  "[notice] IAU2_ENGINE_START engine=0 lcore=6 submit=1 complete=1"]
    t += ["[notice] " + line("IAU2_DRIVE", d) for d in drive]
    for k in drop:
        (h if k == "h" else t)[:] = [x for x in (h if k == "h" else t) if drop[k] not in x]
    return h, t


GOOD_BUSY = {"max_busy": 0.2, "max_busy_engine": 0.5}


def run(h, t, env=ENV, workers=1, mode=7, engine_cpus="6", busy=GOOD_BUSY):
    extras = dict(check_l.EXTRAS0)
    return "; ".join(check_l.check_iau2(h, t, mode, env, workers, extras, engine_cpus, busy)), extras


def mod(base, **kw):
    d = dict(base)
    d.update(kw)
    return d


class Iau2Rules(unittest.TestCase):
    def ok(self, *a, **k):
        self.assertEqual(run(*a, **k)[0], "")

    def bad(self, needle, *a, **k):
        r = run(*a, **k)[0]
        self.assertIn(needle, r)

    def test_clean_passes_and_reports_busy(self):
        r, ex = run(*logs())
        self.assertEqual(r, "")
        self.assertEqual(ex["iau2_busy"], "0.500")

    def test_wbusy_keys_accepted_and_reported(self):
        # Task 14d: per-engine work-time busy (diagnostic, no gate) after the old fields, floats max over lines
        h, t = logs(engine=(mod(ENGINE, engines=2, busy=0.99, wbusy0=0.812, wbusy1=0.655),))
        r, ex = run(h, t + ["[notice] IAU2_ENGINE_START engine=1 lcore=7 submit=0 complete=1"], engine_cpus="6+7")
        self.assertEqual(r, "")
        self.assertEqual((ex["iau2_busy"], ex["iau2_wbusy"]), ("0.990", "0.812/0.655"))
        e2 = (mod(ENGINE, busy=0.4, wbusy0=0.300), mod(ENGINE, busy=0.2, wbusy0=0.350, admitted=0, cmds=0, cpls=0,
                                                       records=0, lines=0))
        self.assertEqual(run(*logs(engine=e2))[1]["iau2_wbusy"], "0.350")
        self.assertEqual(run(*logs())[1]["iau2_wbusy"], "")    # an older target: no key, no value, no FAIL
        self.assertEqual(run(*logs())[0], "")

    def test_roles_match_engines(self):
        # Task 14d step 2: roles=3 with 3 engine threads (submit, finisher, writer), else 2; an older target: no key
        start = ["[notice] IAU2_ENGINE_START engine=%d lcore=%d submit=0 complete=1" % (e, c) for e, c in ((1, 7), (2, 1))]
        h, t = logs(engine=(mod(ENGINE, engines=3, roles=3, wbusy0=0.5, wbusy1=0.6, wbusy2=0.4),))
        r, ex = run(h, t + start, engine_cpus="6+7+1")
        self.assertEqual(r, "")
        self.assertEqual(ex["iau2_wbusy"], "0.500/0.600/0.400")
        h, t = logs(engine=(mod(ENGINE, engines=3, roles=2),))
        self.assertIn("roles", run(h, t + start, engine_cpus="6+7+1")[0])
        h, t = logs(engine=(mod(ENGINE, engines=2, roles=3),))
        self.assertIn("roles", run(h, t + start[:1], engine_cpus="6+7")[0])
        self.assertEqual(run(*logs(engine=(mod(ENGINE, roles=2),)))[0], "")

    def test_off_mode_clean_logs_pass(self):
        self.assertEqual(check_l.check_iau2(["Starting"], ["[notice] x"], 0, {}, 1, {}), [])

    def test_off_mode_iau2_lines_fail(self):
        # a lever switched on silently: any IAU2_ line on a mode != 7 point, host or target
        h, t = logs()
        for m in (0, 4, 6):
            self.assertIn("IAU2", run(h, [], mode=m)[0])
            self.assertIn("IAU2", run([], t, mode=m)[0])

    def test_target_iau2_ops_fails_any_mode(self):
        h, t = logs()
        t = t + ["[notice] IAU2_OPS desc_lines=8"]
        self.bad("IAU2_OPS in the target", h, t)
        self.assertIn("IAU2_OPS in the target", run(["x"], t, mode=0)[0])

    def test_missing_evidence(self):
        self.bad("IAU2_OPS", *logs(ops=False))
        self.bad("MD_DBCOST", *logs(dbcost=False))
        self.bad("IAU2_STATS", *logs(stats=()))
        self.bad("IAU2_ENGINE", *logs(engine=()))
        self.bad("IAU2_DRIVE", *logs(drive=()))

    def test_worker_group_required(self):
        self.bad("SPDK_PERF_WORKER_GROUP", *logs(), env={})

    def test_stats_line_count_matches_workers(self):
        self.bad("IAU2_STATS lines 1, expected 2", *logs(), workers=2)
        s2 = (mod(STATS, submitted=500, records=500, lines=251),) * 2
        e = mod(ENGINE, admitted=1000, records=1000, lines=502, fetched_lines=502)
        self.ok(*logs(stats=s2, engine=(e,)), workers=2)

    def test_sums_across_lines(self):
        s2 = (mod(STATS, submitted=400, records=400, lines=251), mod(STATS, submitted=600, records=600, lines=250, core=1))
        self.ok(*logs(stats=s2), workers=2)
        self.bad("lines", *logs(stats=s2, engine=(mod(ENGINE, lines=1),)), workers=2)

    def test_conservation(self):
        self.bad("intake", *logs(engine=(mod(ENGINE, admitted=999),)))
        self.bad("intake", *logs(engine=(mod(ENGINE, admitted=998, bad=1),), stats=(mod(STATS, submitted=1001),)))
        # a bad descriptor is an intake outcome, but the clean chain wants admitted == submitted
        self.bad("exactly-once", *logs(engine=(mod(ENGINE, admitted=999, bad=1),)))
        e = mod(ENGINE, admitted=999, bad=1, cmds=999, cpls=999)
        self.bad("exactly-once", *logs(engine=(e,), drive=(mod(DRIVE, cmds=999),)))

    def test_records_and_lines_equal(self):
        self.bad("records", *logs(engine=(mod(ENGINE, records=999),)))
        self.bad("lines", *logs(engine=(mod(ENGINE, lines=500),)))
        # live (r1_smoke_1): the engine wrote one trailing FETCHED-only line per core the host never read
        self.ok(*logs(engine=(mod(ENGINE, lines=502),)))
        self.bad("lines", *logs(engine=(mod(ENGINE, lines=503),)))
        s2 = (mod(STATS, submitted=500, records=500, lines=251),) * 2
        self.ok(*logs(stats=s2, engine=(mod(ENGINE, lines=504),)), workers=2)
        self.bad("lines", *logs(stats=s2, engine=(mod(ENGINE, lines=505),)), workers=2)

    def test_exactly_once_chain_clean(self):
        # records == submitted == admitted == cmds == cpls > 0
        # records: one final record per IO (a clean cell has no exception, notice or probe record; FETCHED are not records)
        # submitted: IO descriptors only (probe ATTACH, padding NONE and DETACH are not counted)
        # admitted: IO intake only (control and EMPTY have no counter); cmds: one drive command per admitted IO; cpls: its completion
        dup = mod(STATS, records=1001)      # a duplicate final record, counted on both sides
        self.bad("exactly-once", *logs(stats=(dup,), engine=(mod(ENGINE, records=1001),)))
        z = mod(STATS, submitted=0, records=0)
        self.bad("exactly-once", *logs(stats=(z,), engine=(mod(ENGINE, admitted=0, cmds=0, cpls=0, records=0),),
                                       drive=(mod(DRIVE, cmds=0),)))
        self.bad("exactly-once", *logs(engine=(mod(ENGINE, cpls=999),)))

    def test_cpls_equal_cmds_in_every_cell(self):
        fenv = dict(ENV, IAU2_SLOTS="64")
        self.bad("cpls", *logs(engine=(mod(ENGINE, cpls=999),)), env=fenv)

    def test_missing_field_fails_not_keyerror(self):
        s = dict(STATS)
        del s["resent"]
        self.bad("IAU2_STATS field resent", *logs(stats=(s,)))
        e = dict(ENGINE)
        del e["cpls"]
        self.bad("IAU2_ENGINE field cpls", *logs(engine=(e,)))
        d = dict(DRIVE)
        del d["cpl_foreign"]
        self.bad("IAU2_DRIVE field cpl_foreign", *logs(drive=(d,)))

    def test_ops_exactly_one_with_values(self):
        h, t = logs()
        self.bad("IAU2_OPS lines 2", h + [h[0]], t)
        self.bad("db_batch", *logs(), env=dict(ENV, SPDK_IAU2_DB_BATCH="16"))
        self.ok(*logs(), env=dict(ENV, SPDK_IAU2_DB_BATCH="64"))
        self.bad("reset", *logs(), env=dict(ENV, SPDK_IAU2_RESET="retry"))
        h2 = [x.replace("db_batch=64", "db_batch=16").replace("reset=giveup", "reset=retry") for x in h]
        self.ok(h2, t, env=dict(ENV, SPDK_IAU2_DB_BATCH="16", SPDK_IAU2_RESET="retry"))

    def test_engine_cpus_match(self):
        self.bad("engine", *logs(), engine_cpus="6+7")
        self.bad("engine", *logs(), engine_cpus="7")
        h, t = logs()
        t = [x.replace("engines=1", "engines=2") for x in t] + ["[notice] IAU2_ENGINE_START engine=1 lcore=7 submit=0 complete=1"]
        self.ok(h, t, engine_cpus="6+7")
        self.bad("engine", h, t, engine_cpus="6")

    def test_quarantined_and_still_bound(self):
        self.bad("quarantined", *logs(engine=(mod(ENGINE, quarantined=2),)))
        h, t = logs()
        self.bad("still bound", h, t + ["[error] IAU2: 2 window queue(s) still bound at transport destroy; the model is left allocated"])

    def test_engine_cmds_equal_drive_cmds(self):
        self.bad("cmds", *logs(drive=(mod(DRIVE, cmds=999),)))

    def test_zero_rules(self):
        self.bad("list_bad", *logs(drive=(mod(DRIVE, list_bad=1),)))
        self.bad("host_db_ignored", *logs(drive=(mod(DRIVE, host_db_ignored=1),)))
        self.bad("cpl_foreign", *logs(drive=(mod(DRIVE, cpl_foreign=1),)))
        self.bad("dropped", *logs(engine=(mod(ENGINE, dropped=1),)))
        self.bad("cb_fallback", *logs(stats=(mod(STATS, cb_fallback=1),)))
        self.bad("declined", *logs(stats=(mod(STATS, declined=1),)))

    def test_declined_exempts_fused(self):
        self.ok(*logs(stats=(mod(STATS, declined=3, fused=3),)))
        self.bad("declined", *logs(stats=(mod(STATS, declined=3, fused=2),)))

    def test_slow_path_cold_without_faults(self):
        for k in ("busy", "resent", "retries", "giveups", "ended", "cancelled", "exc", "drvcmds", "aborts"):
            self.bad(k, *logs(stats=(mod(STATS, **{k: 1}),)))

    def faulty(self):
        s = mod(STATS, submitted=1010, records=1030, busy=5, exc=15, resent=5, retries=5, giveups=2, drvcmds=1, ended=1)
        # 1010 first writes + 5 resends = 1015 intake outcomes: 1010 admitted, 5 busy
        e = mod(ENGINE, admitted=1010, busy_recs=5, cmds=1010, cpls=1010, records=1030)
        return logs(stats=(s,), engine=(e,), drive=(mod(DRIVE, cmds=1010),))

    def test_fault_cell_exempt(self):
        for knob, v in (("IAU_DEV_FAULT_ERR_EVERY", "100"), ("IAU_DEV_FAULT_ERR_EVERY_C1", "7"), ("IAU2_SLOTS", "64"),
                        ("IAU2_TICK_NS", "1000000"), ("IAU_DEV_FAULT_HOLD_EVERY", "1")):   # Task 16b: the hold knob
            self.ok(*self.faulty(), env=dict(ENV, **{knob: v}))
        # still conserved in a fault cell: an outcome with no descriptor behind it fails
        h, t = self.faulty()
        t2 = [x.replace("admitted=1010", "admitted=1020") for x in t]
        self.bad("intake", h, t2, env=dict(ENV, IAU2_SLOTS="64"))

    def test_fault_knobs_decided_by_value(self):
        for knob, v in (("IAU_DEV_FAULT_ERR_EVERY", "0"), ("IAU_DEV_FAULT_ERR_SC", "5"),
                        ("IAU_DEV_FAULT_HOLD_EVERY", "0"), ("IAU_DEV_FAULT_HOLD_MS", "1500"),   # a time alone holds nothing
                        ("IAU2_SLOTS", "16384"),   # the compiled default IAU2_SLOTS (iau2_abi.h)
                        ("IAU2_TICK_NS", "2000000000"), ("IAU2_TICK_NS", "9000000000"),
                        ("IAU2_TICK_NS", "0")):    # the default (vfio_user.c iau2_env) and above; 0 = watchdog off
            self.bad("slow path not cold", *self.faulty(), env=dict(ENV, **{knob: v}))

    def test_eng_fault_and_perf_fault_refused_on_mode7(self):
        for knob in ("IAU_ENG_FAULT_ERR_EVERY", "SPDK_PERF_FAULT"):
            self.bad(knob, *logs(), env=dict(ENV, **{knob: "1"}))

    def test_dropped_allowed_in_fault_cell(self):
        self.ok(*logs(engine=(mod(ENGINE, dropped=2),)), env=dict(ENV, IAU2_TICK_NS="1000000"))

    def test_label_follows_nonbinding_on_busy_max(self):
        # device_stats max_busy (SSD poll groups and iau_engine threads, window) through nonbinding.point_ok: PASS iff < 0.70
        def lab(mb, eng=0.5, **kw):
            r, ex = run(*logs(**kw), busy={"max_busy": mb, "max_busy_engine": eng})
            return r, ex["iau2_label"], ex["iau2_busy"]
        self.assertEqual(lab(0.69), ("", "nonbinding", "0.500"))
        self.assertEqual(lab(0.70)[1], "device-binding")      # the boundary agrees with nonbinding.point_ok
        self.assertEqual(lab(0.71)[:2], ("", "device-binding"))
        self.assertEqual(lab(0.3, engine=(mod(ENGINE, busy=0.9),))[2], "0.900")   # lifetime busy stays diagnostic

    def test_device_busy_json_absent_fails(self):
        r, ex = run(*logs(), busy=None)   # missing evidence, not a silent pass
        self.assertIn("IAU2 no device_busy json", r)
        self.assertEqual(ex["iau2_label"], "")

    def test_no_engine_thread_in_window_fails(self):
        r, ex = run(*logs(), busy={"max_busy": 0.2, "max_busy_engine": 0.0})
        self.assertIn("no iau_engine thread", r)
        self.assertEqual(ex["iau2_label"], "")


class Iau2Instances(unittest.TestCase):
    """Task 14d step 4: model instances (canned lines in the formats of nvme_iau2.c IAU2_OPS / IAU2_STATS and
    vfio_user.c IAU2_ENGINE_INST / IAU2_ENGINE / IAU2_ENGINE_START)."""
    ENV2 = dict(ENV, SPDK_IAU2_INSTANCES="2", IAU2_INSTANCES="2")
    HALF = dict(admitted=500, cmds=500, cpls=500, records=500, lines=251)

    def logs2(self, m=2, host_m=2, inst=None, engines=4, xinst=0, cpus=(6, 7, 22, 23), roles=2):
        s = (mod(STATS, submitted=500, records=500, lines=251, xinst=xinst), mod(STATS, submitted=500, records=500,
                                                                                lines=251, core=1))
        e = mod(ENGINE, engines=engines, roles=roles, fetched_lines=502, lines=502, **({"instances": m} if m > 1 else {}))
        h, t = logs(stats=s, engine=(e,), drop="IAU2_ENGINE_START")
        h[0] += " instances=%d" % host_m if host_m > 1 else ""
        if inst is None:
            inst = [mod(ENGINE, engines=engines // max(m, 1), roles=roles, busy=0.9 + i / 100, wbusy0=0.7 + i / 100,
                        wbusy1=0.8, **self.HALF) for i in range(m)]
        t += ["[notice] IAU2_ENGINE_INST inst=%d " % i + line("IAU2_ENGINE", d)[len("IAU2_ENGINE "):]
              for i, d in enumerate(inst)]
        t += ["[notice] IAU2_ENGINE_START engine=%d lcore=%d submit=1 complete=0 write=0 inst=%d" % (k, c, k // 2)
              for k, c in enumerate(cpus)]
        return h, t

    def run2(self, *lt, env=None, cpus="6+7+22+23"):
        return run(*lt, env=self.ENV2 if env is None else env, workers=2, engine_cpus=cpus)

    def test_two_instances_clean(self):
        r, ex = self.run2(*self.logs2())
        self.assertEqual(r, "")
        self.assertEqual((ex["iau2_ibusy"], ex["iau2_iwbusy"]), ("0.900/0.910", "0.700/0.800;0.710/0.800"))
        # the summed line's wbusy<e> of every engine thread, past the 3 one model has (r1_mc_0 lost wbusy3)
        h, t = self.logs2()
        t = [x.replace(" instances=2", " wbusy0=0.700 wbusy1=0.800 wbusy2=0.710 wbusy3=0.810 instances=2") for x in t]
        self.assertEqual(self.run2(h, t)[1]["iau2_wbusy"], "0.700/0.800/0.710/0.810")

    def test_host_target_and_settings_match(self):
        self.assertIn("instances host 1 target 2", self.run2(*self.logs2(host_m=1), env=dict(self.ENV2,
                                                                                             SPDK_IAU2_INSTANCES="1"))[0])
        self.assertIn("SPDK_IAU2_INSTANCES", self.run2(*self.logs2(), env=dict(self.ENV2, SPDK_IAU2_INSTANCES="1"))[0])
        self.assertIn("IAU2_INSTANCES", self.run2(*self.logs2(), env=dict(self.ENV2, IAU2_INSTANCES="1"))[0])

    def test_instance_lines_required_and_summed(self):
        self.assertIn("IAU2_ENGINE_INST lines", self.run2(*self.logs2(inst=[mod(ENGINE, engines=2, **self.HALF)]))[0])
        bad = [mod(ENGINE, engines=2, **self.HALF), mod(ENGINE, engines=2, **mod(self.HALF, cpls=499))]
        self.assertIn("IAU2_ENGINE_INST cpls sum 999", self.run2(*self.logs2(inst=bad))[0])

    def test_engine_cpus_two_per_instance(self):
        r = self.run2(*self.logs2(engines=6, cpus=(6, 7, 22, 23, 4, 5)), cpus="6+7+22+23+4+5")[0]
        self.assertIn("engines=6 with instances=2", r)
        # m = 1 on a new target (one IAU2_ENGINE_INST line): 2 or 3 engine CPUs, not 1
        one = [mod(ENGINE, engines=2, admitted=1000, cmds=1000, cpls=1000, records=1000, lines=502)]
        h, t = self.logs2(m=1, host_m=1, inst=one, engines=2, cpus=(6, 7))
        self.assertEqual(run(h, t, env=ENV, workers=2, engine_cpus="6+7")[0], "")
        h, t = self.logs2(m=1, host_m=1, inst=[mod(one[0], engines=3)], engines=3, roles=3, cpus=(6, 7, 1))
        self.assertEqual(run(h, t, env=ENV, workers=2, engine_cpus="6+7+1")[0], "")
        h, t = self.logs2(m=1, host_m=1, inst=[mod(one[0], engines=1)], engines=1, cpus=(6,))
        self.assertIn("engines=1 with instances=1", run(h, t, env=ENV, workers=2, engine_cpus="6")[0])

    def test_xinst_zero_in_clean_cells(self):
        self.assertIn("xinst=3", self.run2(*self.logs2(xinst=3))[0])
        self.assertEqual(run(*logs())[0], "")    # an older host: no key, no rule
        # every mode-7 cell, fault cells too: no cell sets a cross-instance layout (review of Task 14d step 4)
        self.assertIn("xinst=3", self.run2(*self.logs2(xinst=3), env=dict(self.ENV2, IAU2_SLOTS="64"))[0])


class Iau2Cldemote(unittest.TestCase):
    """PF-1 testbed knob (2026-11-23): the target's mode-7 startup line ends in cldemote=<0|1> cpu_cldemote=<0|1>;
    cldemote must equal IAU2_CLDEMOTE (absent = 0); a target without the field counts as 0."""
    START = ("[2026-11-23 08:15:11.347976] vfio_user.c:4946:iau2_engines_create: *NOTICE*: IAU mode 7: IAU2 model on 1 "
             "engine thread(s) (IAU_ENGINE_CPUS=6) roles=2 slots=16384 guarantee=256 hold_ns=128 tick_ns=2000000000 "
             "instances=1")

    def go(self, tail, env=ENV):
        h, t = logs()
        return run(h, [self.START + tail] + t, env=env)

    def test_match(self):
        r, ex = self.go(" cldemote=0 cpu_cldemote=1")
        self.assertEqual(r, "")
        self.assertEqual((ex["iau2_cldemote"], ex["iau2_cpu_cldemote"]), ("0", "1"))
        r, ex = self.go(" cldemote=1 cpu_cldemote=0", dict(ENV, IAU2_CLDEMOTE="1"))
        self.assertEqual(r, "")
        self.assertEqual((ex["iau2_cldemote"], ex["iau2_cpu_cldemote"]), ("1", "0"))
        self.assertEqual(self.go(" cldemote=0 cpu_cldemote=0", dict(ENV, IAU2_CLDEMOTE="0"))[0], "")

    def test_mismatch_fails(self):
        self.assertIn("IAU2_CLDEMOTE", self.go(" cldemote=0 cpu_cldemote=1", dict(ENV, IAU2_CLDEMOTE="1"))[0])
        self.assertIn("IAU2_CLDEMOTE", self.go(" cldemote=1 cpu_cldemote=1")[0])

    def test_older_target_counts_as_zero(self):
        r, ex = self.go("")
        self.assertEqual(r, "")
        self.assertEqual((ex["iau2_cldemote"], ex["iau2_cpu_cldemote"]), ("", ""))
        self.assertIn("IAU2_CLDEMOTE", self.go("", dict(ENV, IAU2_CLDEMOTE="1"))[0])
        self.assertIn("IAU2_CLDEMOTE", run(*logs(), env=dict(ENV, IAU2_CLDEMOTE="1"))[0])   # no startup line at all


class Iau2Helpers(unittest.TestCase):
    def test_fpshare_mode7_counts_window_queues(self):
        env = {"IAU_DEV_MODEL": "ctrlr"}
        def lines(per, extra):
            return ["[notice] FP_SHARE ctrlr=%d qid=%d lcore=2 users=%d" % (c, q, q) for c in range(4) for q in range(1, per + extra + 1)]
        self.assertEqual(check_l.check_fpshare(env, lines(1, 2), "t", 4, 4, "fastpath", 7), [])
        self.assertTrue(check_l.check_fpshare(env, lines(1, 2), "t", 4, 4, "fastpath", 0))
        self.assertTrue(check_l.check_fpshare(env, lines(1, 0), "t", 4, 4, "fastpath", 7))
        self.assertEqual(check_l.check_fpshare(env, lines(1, 0), "t", 4, 4, "fastpath", 0), [])

    def test_devmodel_required_on_mode7_with_model(self):
        self.assertTrue(check_l.devmodel_required(7, {"IAU_DEV_MODEL": "ctrlr"}, False))
        self.assertFalse(check_l.devmodel_required(7, {}, False))
        self.assertTrue(check_l.devmodel_required(5, {}, False))

    def test_stderr_prefix_covers_iau2(self):
        got = check_l.stderr_rejoin(["Total: 12 IAU2_STATS submitted=1 records=1", "IAU2_STATS x=2", "34 IOPS"])
        self.assertEqual(got, ["IAU2_STATS submitted=1 records=1", "IAU2_STATS x=2", "Total: 12 34 IOPS"])

    def test_tagged_line_cut_by_tagged_lines(self):
        # 3-core host logs: a PERF_WORKER_GROUP line cut at any offset (inside the tag name too) by IAU2_STATS lines
        full = "PERF_WORKER_GROUP lcore=7 ns_ctx=4 qpairs=4"
        for cut in (len("PERF_WORKER_GR"), len("PERF_WORKER_GROUP lcor"), len("PERF_WORKER_GROUP lcore=7")):
            got = check_l.stderr_rejoin(["a", full[:cut] + "IAU2_STATS x=1", "IAU2_STATS x=2", full[cut:], "b"])
            self.assertEqual(got, ["a", "IAU2_STATS x=1", "IAU2_STATS x=2", full, "b"])

    def test_tagged_line_missing_tail_stays_cut(self):
        got = check_l.stderr_rejoin(["PERF_WORKER_GROUP lcoreIAU2_STATS x=1", "IAU2_STATS x=2"])
        self.assertEqual(got, ["PERF_WORKER_GROUP lcoreIAU2_STATS x=1", "IAU2_STATS x=2"])


class TsRules(unittest.TestCase):
    """Task 7: IAU2_TS=1 evidence (IAU2TS_*) and the mode 0 IAU_CQ_DMA evidence (CQDMA). Canned lines per the Task 5 / 6 specs."""
    TENV = dict(ENV, IAU2_TS="1", IAU2_TS_DELIVERY="dsa")
    # wbusy_s<i> / wbusy_f<i> (T5 review fix): IO-window busy, diagnostic; not thread keys, not the gate (ts_busy)
    TENG = dict(threads=4, busy_s0=0.30, busy_s1=0.20, busy_f0=0.40, busy_f1=0.35, wbusy_s0=0.31, wbusy_f0=0.95,
                wbusy_s1=0.21, wbusy_f1=0.36, taken=1000, records=1000, lines=501,
                fetched_recs=0, would_busy=0, unsupported=0, late_p50_ns=10, late_p99_ns=90, int_p50_ns=5, cap_waits=0)
    DMA = "f=%d kind=dsa ops=1000 batches=100 full_waits=0 err=0 lat_p50_ns=900 lat_p99_ns=2000 split=0 wq_shared=0 pf=0 leak=0"

    def tlogs(self, eng=None, dma=None, start=True, extra=()):
        h, _ = logs()
        t = ["[notice] IAU2TS_START k=1 delivery=dsa rtl_mhz=300 cyc_per_io=2.000 fetch_ns=100 ssd_in_ns=0 ssd_out_ns=0 "
             "hold_ns=0 lat_row=1 constant=0 tile_miops=0 flush_min=8 flush_ns=1000"] if start else []
        t += ["[notice] " + line("IAU2TS_ENGINE", eng or self.TENG)]
        t += ["[notice] IAU2TS_DMA " + (self.DMA % i) for i in range(2)] if dma is None else dma
        return h, t + list(extra)

    def go(self, h, t, env=None, campaign="t1c_head", busy=GOOD_BUSY):
        check_l.CAMPAIGN = campaign
        ex = dict(check_l.EXTRAS0)
        r = "; ".join(check_l.check_iau2(h, t, 7, env or self.TENV, 1, ex, "6+7", busy))
        return r, ex

    def test_clean(self):
        r, ex = self.go(*self.tlogs())
        self.assertEqual(r, "")
        self.assertEqual((ex["ts_busy"], ex["dma_full_frac"], ex["ts_label"]), ("0.400", "0.0000", ""))
        self.assertIn("not applied", ex["ts_dma_rule"])

    def test_missing_lines(self):
        self.assertIn("IAU2TS_START lines 0", self.go(*self.tlogs(start=False))[0])
        self.assertIn("IAU2TS_DMA lines 1, expected 2", self.go(*self.tlogs(dma=["IAU2TS_DMA " + self.DMA % 0]))[0])
        self.assertIn("IAU2TS_ENGINE lines 0", self.go(self.tlogs()[0], [])[0])

    def test_no_engine_drive_lines(self):
        h, t = self.tlogs()
        self.assertIn("IAU2_ENGINE line", self.go(h, t + ["[notice] " + line("IAU2_ENGINE", ENGINE)])[0])

    def test_conservation_and_zero_counters(self):
        self.assertIn("host submitted 1000 != engine taken 999", self.go(*self.tlogs(eng=mod(self.TENG, taken=999)))[0])
        self.assertIn("host records 1000 != engine records 998", self.go(*self.tlogs(eng=mod(self.TENG, records=998)))[0])
        self.assertIn("would_busy=2", self.go(*self.tlogs(eng=mod(self.TENG, would_busy=2)))[0])
        self.assertIn("unsupported=1", self.go(*self.tlogs(eng=mod(self.TENG, unsupported=1)))[0])
        d = ["IAU2TS_DMA " + (self.DMA % 0), "IAU2TS_DMA " + (self.DMA % 1).replace("err=0", "err=3")]
        self.assertIn("DMA err=3", self.go(*self.tlogs(dma=d))[0])

    def test_tile_miops_only_in_val(self):
        env = dict(self.TENV, IAU2_TS_TILE_MIOPS="5")
        self.assertIn("IAU2_TS_TILE_MIOPS", self.go(*self.tlogs(), env=env)[0])
        self.assertEqual(self.go(*self.tlogs(), env=env, campaign="t1c_val_1")[0], "")

    def test_lower_bound_on_busy_and_full(self):
        r, ex = self.go(*self.tlogs(eng=mod(self.TENG, busy_f1=0.81)))
        self.assertEqual((r, ex["ts_label"], ex["ts_busy"]), ("", "lower bound", "0.810"))
        d = ["IAU2TS_DMA " + (self.DMA % 0), "IAU2TS_DMA " + (self.DMA % 1).replace("full_waits=0", "full_waits=40")]
        r, ex = self.go(*self.tlogs(dma=d))
        self.assertEqual((r, ex["ts_label"], ex["dma_full_frac"]), ("", "lower bound", "0.0200"))

    def test_p50_rule_from_env(self):
        os.environ[check_l.TS_GATE_F_ENV] = "400"
        try:
            self.assertEqual(self.go(*self.tlogs())[1]["ts_label"], "lower bound")    # 900 > 2 x 400
            os.environ[check_l.TS_GATE_F_ENV] = "500"
            self.assertEqual(self.go(*self.tlogs())[1]["ts_label"], "")
        finally:
            del os.environ[check_l.TS_GATE_F_ENV]

    def test_swq_and_store(self):
        t = self.tlogs(dma=["IAU2TS_DMA " + (self.DMA % i).replace("kind=dsa", "kind=swq") for i in range(2)])
        t = (t[0], [x.replace("delivery=dsa", "delivery=swq") for x in t[1]])
        self.assertEqual(self.go(*t, env=dict(self.TENV, IAU2_TS_DELIVERY="swq"))[0], "")
        s = self.tlogs(dma=[])
        s = (s[0], [x.replace("delivery=dsa", "delivery=store") for x in s[1]])
        self.assertEqual(self.go(*s, env=dict(self.TENV, IAU2_TS_DELIVERY="store"))[0], "")

    def test_ts_line_without_knob(self):
        h, t = logs()
        self.assertIn("IAU2TS_", run(h, t + ["IAU2TS_START k=1"])[0])

    def test_fix2_engine_evidence(self):
        nb = {k: v for k, v in self.TENG.items() if not k.startswith("busy_")}
        self.assertIn("busy_s", self.go(*self.tlogs(eng=nb))[0])
        self.assertIn("threads=3", self.go(*self.tlogs(eng=mod(self.TENG, threads=3)))[0])
        h, t = self.tlogs()
        self.assertIn("IAU2TS_ENGINE lines 2", self.go(h, t + [x for x in t if "IAU2TS_ENGINE" in x])[0])
        self.assertIn("IAU2TS_START lines 2", self.go(h, t + [x for x in t if "IAU2TS_START" in x])[0])
        self.assertIn("f= repeated", self.go(*self.tlogs(dma=["IAU2TS_DMA " + self.DMA % 0] * 2))[0])
        self.assertIn("delivery=dsa, expected", self.go(*self.tlogs(), env=dict(self.TENV, IAU2_TS_DELIVERY="swq"))[0])

    def test_fix2_no_dma_lines_with_dsa(self):
        e = mod(self.TENG, threads=2)
        e = {k: v for k, v in e.items() if k not in ("busy_f0", "busy_f1")}
        self.assertIn("IAU2TS_DMA", self.go(*self.tlogs(eng=e, dma=[]))[0])

    def test_fix2_dma_fields_required_and_numeric(self):
        for k in ("ops", "err", "full_waits", "lat_p50_ns"):
            d = [re.sub(r"\b%s=\S+ " % k, "", "IAU2TS_DMA " + self.DMA % i) for i in range(2)]
            self.assertIn(k, self.go(*self.tlogs(dma=d))[0])
        d = ["IAU2TS_DMA " + (self.DMA % i).replace("err=0", "err=x") for i in range(2)]
        self.assertIn("err", self.go(*self.tlogs(dma=d))[0])
        d = ["IAU2TS_DMA " + (self.DMA % i).replace("err=0", "err=1e5") for i in range(2)]
        self.assertIn("DMA err=200000", self.go(*self.tlogs(dma=d))[0])
        d = ["IAU2TS_DMA " + (self.DMA % i).replace("ops=1000", "ops=0") for i in range(2)]
        self.assertIn("ops", self.go(*self.tlogs(dma=d))[0])

    def test_fix2_val_tag_exact(self):
        env = dict(self.TENV, IAU2_TS_TILE_MIOPS="5")
        self.assertIn("IAU2_TS_TILE_MIOPS", self.go(*self.tlogs(), env=env, campaign="t1c_valid")[0])
        self.assertEqual(self.go(*self.tlogs(), env=env, campaign="t1c_val")[0], "")
        self.assertEqual(self.go(*self.tlogs(), env=env, campaign="t1_val2")[0], "")

    def test_cap1_opc_exempt_on_ts_points(self):
        """Capacity round 1 fix B: the stand-in models its drives inside (no native op counters, OPC_STATS reads+writes=0):
        exempt on IAU2_TS=1 points only; a mode 7 C model point and a mode 0 point with the same log still FAIL."""
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            tgt = os.path.join(d, "nvmf_tgt_x.log")
            open(tgt, "w").write("[notice] OPC_STATS qid=1 reads=0 writes=0 other=0\n")
            ts = {"workload": "randread", "env": "SPDK_PERF_WORKER_GROUP=1;IAU2_TS=1;IAU2_TS_DELIVERY=dsa"}
            self.assertEqual(check_l.check_opc(tgt, ts, 7), ("", ""))
            model = dict(ts, env="SPDK_PERF_WORKER_GROUP=1")
            self.assertIn("OPC_STATS reads+writes=0", check_l.check_opc(tgt, model, 7)[0])
            self.assertIn("OPC_STATS reads+writes=0", check_l.check_opc(tgt, ts, 0)[0])

    def test_fix2_cqdma_on_mode7_with_ts(self):
        h, t = self.tlogs(extra=["[notice] CQDMA thread=t0 kind=dsa cqes=1 ops=1 full_waits=0 err=0 lat_p50_ns=1"])
        self.assertIn("CQDMA line on a mode 7", self.go(h, t)[0])


class CqDmaRules(unittest.TestCase):
    CENV = {"SPDK_PERF_WORKER_GROUP": "1", "SPDK_DB_COST_NS": "130", "IAU_CQ_DMA": "dsa"}

    def cq(self, cqes=(600, 400), err=0, full=0, kind="dsa", comps=1000):
        t = ["[notice] CQDMA thread=t%d kind=%s cqes=%d ops=%d batches=10 full_waits=%d err=%d lat_p50_ns=800 lat_p99_ns=3000 "
             "split=0 wq_shared=0 pf=0 leak=0 flush_min=8 flush_ns=1000" % (i, kind, c, c, full, err)
             for i, c in enumerate(cqes)]
        return ["pcie_stats: polls=5 completions=%d" % comps], t

    def go(self, h, t, env=CENV, busy=GOOD_BUSY):
        ex = dict(check_l.EXTRAS0)
        return "; ".join(check_l.check_iau2(h, t, 0, env, 1, ex, "", busy)), ex

    def test_clean(self):
        r, ex = self.go(*self.cq())
        self.assertEqual((r, ex["ts_label"]), ("", ""))

    def test_failures(self):
        self.assertIn("cqes 999 != host completions 1000", self.go(*self.cq(cqes=(600, 399)))[0])
        self.assertIn("err=2", self.go(*self.cq(err=1))[0])
        self.assertIn("CQDMA missing", self.go(["pcie_stats: polls=5 completions=3"], [])[0])
        self.assertIn("kind != IAU_CQ_DMA", self.go(*self.cq(kind="swq"))[0])
        self.assertIn("CQDMA line without", self.go(*self.cq(), env={"SPDK_PERF_WORKER_GROUP": "1"})[0])

    def test_labelled(self):
        self.assertEqual(self.go(*self.cq(full=20))[1]["ts_label"], "labelled")
        self.assertEqual(self.go(*self.cq(), busy={"max_busy": 0.8})[1]["ts_label"], "labelled")

    def test_fix2_kind_required_and_exact(self):
        h, t = self.cq()
        self.assertIn("kind", self.go(h, [x.replace("kind=dsa ", "") for x in t])[0])
        self.assertIn("kind != IAU_CQ_DMA", self.go(h, [x.replace("kind=dsa", "kind=dsax") for x in t])[0])
        self.assertIn("kind != IAU_CQ_DMA", self.go(h, [x.replace("kind=dsa", "xkind=dsa") for x in t])[0])

    def test_fix2_mode_and_duplicates(self):
        h, t = self.cq()
        ex = dict(check_l.EXTRAS0)
        r = "; ".join(check_l.check_iau2(h, t, 6, self.CENV, 1, ex, "", GOOD_BUSY))
        self.assertIn("CQDMA", r)
        self.assertIn("thread", self.go(h, t + t[:1])[0])

    def test_fix2_fields_required(self):
        h, t = self.cq()
        for k in ("ops", "err", "full_waits", "lat_p50_ns"):
            self.assertIn(k, self.go(h, [re.sub(r"\b%s=\S+ " % k, "", x) for x in t])[0])
        self.assertIn("ops", self.go(h, [x.replace(" ops=", " ops=0 x=") for x in t])[0])


class Iau2Plumbing(unittest.TestCase):
    def gen(self, arms, cells):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            a, c = os.path.join(d, "a.csv"), os.path.join(d, "c.csv")
            open(a, "w").write(arms)
            open(c, "w").write(cells)
            return subprocess.run([sys.executable, os.path.join(ROOT, "scripts/realcore/inv/gen_inv_points.py"), "--arms", a,
                                   "--cells", c, "--repeats", "1", "--prefix", "t"], capture_output=True, text=True)

    CELLS = "cell_id,app_cpus,dev_cpus,qd,qpairs,controllers,compute,lat,placement,env,engine_cpus\nc1,0,2+3,32,1,1,0,1,same-socket,,6\n"
    ARMS = "arm_id,variant,tgt_variant,mode,env,trace\nIAU2,nx-r1a,,7,SPDK_PERF_WORKER_GROUP=1;SPDK_IAU2_DB_BATCH=32;IAU2_SLOTS=64,\n"

    def test_mode7_accepted(self):
        r = self.gen(self.ARMS, self.CELLS)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn(",7,", r.stdout)

    def test_mode7_needs_engine_cpus(self):
        r = self.gen(self.ARMS, self.CELLS.replace(",6\n", ",\n"))
        self.assertNotEqual(r.returncode, 0)

    def test_placeholder_refused_anywhere(self):
        r = self.gen(self.ARMS.replace("IAU2_SLOTS=64", "IAU2_SLOTS=64;IAU2_TS_X=a@WQS@b"), self.CELLS)
        self.assertNotEqual(r.returncode, 0)

    def test_spdk_iau2_is_set_by_mode(self):
        r = self.gen(self.ARMS.replace("SPDK_PERF_WORKER_GROUP=1", "SPDK_IAU2=1"), self.CELLS)
        self.assertNotEqual(r.returncode, 0)

    def test_iau2_knob_needs_mode7(self):
        r = self.gen(self.ARMS.replace(",7,", ",0,"), self.CELLS)
        self.assertNotEqual(r.returncode, 0)


class DevDnrPoint(unittest.TestCase):
    def test_dev_dnr_point(self):
        """Task 16a: injected drive errors with DNR=1 end IOs in error by design; DNR=0, no injection, junk do not."""
        f = check_l.dev_dnr_point
        self.assertTrue(f({"IAU_DEV_FAULT_ERR_EVERY": "1000", "IAU_DEV_FAULT_ERR_DNR": "1"}))
        self.assertFalse(f({"IAU_DEV_FAULT_ERR_EVERY": "1000", "IAU_DEV_FAULT_ERR_DNR": "0"}))
        self.assertFalse(f({"IAU_DEV_FAULT_ERR_EVERY": "0", "IAU_DEV_FAULT_ERR_DNR": "1"}))
        self.assertFalse(f({"IAU_DEV_FAULT_ERR_EVERY": "x", "IAU_DEV_FAULT_ERR_DNR": "1"}))
        self.assertFalse(f({}))


if __name__ == "__main__":
    unittest.main()
