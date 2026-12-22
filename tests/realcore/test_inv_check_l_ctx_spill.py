"""IAU-next P4.10b (A19): check_l's IAU_TILE_CTX_SPILL rules, on SYNTHETIC logs (made-up numbers, not measurements)
built on the NX_TILE fixtures of test_inv_check_l_tile.py. The line formats are the C ones (vfio_user.c iau_faults_init(),
sq_eng6_attach(); vfio_user_iau_tile.c iau_eng6_fmt_spill()), pinned against the C source below.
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
import gen_inv_points as gen  # noqa: E402
import test_inv_check_l_tile as tilet  # noqa: E402

NOTICE, ERROR, ROWS = tilet.NOTICE, tilet.ERROR, tilet.ROWS
SLOTS = 1024                     # the BIND fixture's entries
BLOCK = ((64 * SLOTS + 255) // 256) * 256 + 256 * SLOTS
REGION = 4 * BLOCK


def rd(p):
    with open(p) as f:
        return f.read()


def on_line(line=64):
    return NOTICE + "IAU_ENGINE6_CTX_SPILL on=1 line=%d\n" % line


def bind_line(c, q, gid, off, slots=SLOTS, block=BLOCK, region=REGION, route=0):
    return NOTICE + ("IAU_ENGINE6_CTX_SPILL_BIND ctrlr=%d qid=%d gid=%d route=%d ring=0 off=%d slots=%d block=%d "
                     "region=%d\n" % (c, q, gid, route, off, slots, block, region))


def stats_line(c, q, gid, stores, loads):
    return NOTICE + ("IAU_ENGINE6_CTX_SPILL_STATS ctrlr=%d qid=%d gid=%d route=0 ring=0 stores=%d loads=%d\n"
                     % (c, q, gid, stores, loads))


def evidence(rows=ROWS, on=True, binds=True, stats=True, offs=None, tweak=None):
    """The target lines a good IAU_TILE_CTX_SPILL=1 run prints: ON, one BIND and one STATS per member (rows: (ctrlr,
    qid, n); each its own gid in the fixtures, so the blocks never share a region)."""
    out = on_line() if on else ""
    for i, (c, q, n) in enumerate(rows):
        if binds:
            out += bind_line(c, q, i, (offs or {}).get(i, 0))
    for i, (c, q, n) in enumerate(rows):
        if stats:
            s, l = (tweak or {}).get(i, (n, n))
            out += stats_line(c, q, i, s, l)
    return out


class CtxSpillTest(tilet.TileHarness):
    check = tilet.NxTileTest.check

    def spill(self, pid, extra, env="IAU_TILE_CTX_SPILL=1", rows=ROWS, **kw):
        self.tile(pid, rows=rows, env=env, tgt=lambda t: t + extra, **kw)

    def test_clean_and_off(self):
        self.spill("s0", evidence())
        self.tile("s1")                                        # no knob, no lines
        self.spill("s2", "", env="IAU_TILE_CTX_SPILL=0")
        self.spill("s3", "", env="IAU_TILE_CTX_SPILL=")
        self.spill("s4", evidence(rows=[(0, 1, 300), (0, 2, 300)]), rows=[(0, 1, 300), (0, 2, 300)])
        self.spill("s5", evidence(offs={0: 0, 1: BLOCK}))    # offsets differ per member of one region: fine
        self.check({}, ok=["s0", "s1", "s2", "s3", "s4", "s5"])

    def test_on_needs_evidence(self):
        self.spill("f1", evidence(on=False))
        self.spill("f2", evidence() + on_line())
        self.spill("f3", evidence(on=False) + on_line(32))
        self.spill("f4", evidence() + ERROR + "IAU_ENGINE6_CTX_SPILL_REFUSED ctrlr=0 qid=3 gid=0 route=1 rc=-2: the GCB "
                    "publishes no ctx region\n")
        self.spill("f5", evidence(binds=False))
        self.spill("f6", evidence(stats=False))
        self.spill("f7", evidence(tweak={0: (499, 500)}))     # one store missing
        self.spill("f8", evidence(tweak={1: (500, 501)}))     # one load too many
        self.spill("f9", evidence(tweak={0: (0, 0), 1: (0, 0)}))
        self.check({"f1": "on=1 line=64 lines: [], expected exactly 1", "f2": "expected exactly 1",
                    "f3": "expected exactly 1", "f4": "IAU_ENGINE6_CTX_SPILL_REFUSED x1",
                    "f5": "IAU_ENGINE6_CTX_SPILL_BIND (ctrlr,qid) set []", "f6": "IAU_ENGINE6_CTX_SPILL_STATS (ctrlr,qid) set []",
                    "f7": "stores 499 != sqes_written - reissues 500", "f8": "loads 501 != cqes_consumed - bad_cid 500",
                    "f9": "stores or loads total 0"})

    def test_blocks_are_a19(self):
        self.spill("b1", evidence().replace("block=%d" % BLOCK, "block=%d" % (BLOCK - 256), 1))       # not the A19 size
        self.spill("b2", evidence(offs={0: 64}))                                                      # off % 256
        self.spill("b3", evidence(offs={0: 3 * BLOCK + 256}))                                         # past the region
        # overlap: two members (routes 0 and 1) of the same gid (one ring): both BINDs on gid 0 at overlapping offsets
        two = on_line() + bind_line(0, 1, 0, 0) + bind_line(0, 2, 0, 256, route=1) + stats_line(0, 1, 0, 500, 500) + \
            stats_line(0, 2, 1, 500, 500)
        self.spill("b4", two)
        self.check({"b1": "is not an A19 route block", "b2": "is not an A19 route block", "b3": "is not an A19 route block",
                    "b4": "blocks of gid=0 overlap"})

    def test_silent_and_modes(self):
        self.spill("m1", evidence(), env="")                      # evidence without the knob: on silently
        self.spill("m2", evidence(), env="IAU_TILE_CTX_SPILL=0")
        self.spill("m3", "", env="IAU_TILE_CTX_SPILL=2")
        self.spill("m4", on_line() + evidence(on=False), env="IAU_TILE_CTX_SPILL=1", mode=5)
        self.spill("m5", "", env="IAU_TILE_CTX_SPILL=1", mode=0)
        self.spill("m6", "", env="IAU_TILE_CTX_SPILL=0", mode=0)    # off is fine on any mode
        o = self.check({"m1": "without IAU_TILE_CTX_SPILL=1 (the knob was on silently)",
                        "m2": "without IAU_TILE_CTX_SPILL=1 (the knob was on silently)",
                        "m3": "IAU_TILE_CTX_SPILL=2 is not 0 or 1",
                        "m4": "v6 knob on a mode 5 point: IAU_TILE_CTX_SPILL", "m5": "v6 knob on a mode 0 point: IAU_TILE_CTX_SPILL"})
        self.assertNotIn("IAU_TILE_CTX_SPILL", o["m6"]["reason"])

    def test_generator_and_lib(self):
        env = gen.parse_env("IAU_TILE_CTX_SPILL=1;SPDK_IAU_GROUP=1")
        self.assertEqual(env["IAU_TILE_CTX_SPILL"], "1")
        self.assertEqual(gen.SPILL_KNOB, check_l.TILE_SPILL_KNOB)
        lib = rd(os.path.join(ROOT, "scripts", "realcore", "lib.sh"))
        m = re.search(r"\n\s*IAU_TILE_CTX_SPILL=\*\)(.*?)\n\s*SPDK_IAU_S2=\*\)", lib, re.S)
        self.assertIsNotNone(m)
        self.assertIn('[ "$mode" = 6 ]', m.group(1))
        self.assertIn("export", m.group(1))

    def test_formats_pinned_to_c(self):
        """The evidence lines are the C format strings (a renamed key fails here, not in a campaign)."""
        vu = rd(os.path.join(ROOT, "spdk", "lib", "nvmf", "vfio_user.c"))
        en = rd(os.path.join(ROOT, "spdk", "lib", "nvmf", "vfio_user_iau_tile.c"))
        self.assertIn('"IAU_ENGINE6_CTX_SPILL on=1 line=%u\\n"', vu)
        self.assertIn("IAU_ENGINE6_CTX_SPILL_BIND ctrlr=%d qid=%u gid=%u route=%u ring=%u off=%u slots=%u block=%\" PRIu64", vu)
        self.assertIn("IAU_ENGINE6_CTX_SPILL_REFUSED ctrlr=%d qid=%u gid=%u route=%u rc=%d", vu)
        self.assertIn("IAU_ENGINE6_CTX_SPILL_STATS ctrlr=%d qid=%u gid=%u route=%u ring=%u stores=%\" PRIu64", en)
        for rx, line in ((check_l.SPILL_ON, on_line()), (check_l.SPILL_BIND, bind_line(0, 1, 0, 0)),
                         (check_l.SPILL_STATS, stats_line(0, 1, 0, 5, 5))):
            self.assertIsNotNone(rx.search(line))
        self.assertIsNotNone(check_l.SPILL_REFUSED.search("IAU_ENGINE6_CTX_SPILL_REFUSED ctrlr=0"))


if __name__ == "__main__":
    unittest.main()
