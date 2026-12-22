"""cl_layout: CPU layouts per k from canned lscpu -p topologies (lab server, r650, 2 x 56, 2 x 64), cells and arms (IAU2 Task 25)."""
import csv
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "next"))
import cl_layout as cl  # noqa: E402

TOPO = os.path.join(ROOT, "tests", "realcore", "topo")


def topo(name):
    with open(os.path.join(TOPO, name + ".txt")) as f:
        return cl.parse_topo(f.read())


def sockets(rows, cpus):
    s = {c: sk for c, _, sk in rows}
    return {s[c] for c in cpus}


class Layout(unittest.TestCase):
    def check_disjoint(self, lay):
        allc = lay["app"] + lay["engines"] + lay["drives"]
        self.assertEqual(len(allc), len(set(allc)), "a CPU is used twice")
        self.assertEqual((len(lay["app"]), len(lay["engines"]), len(lay["drives"])),
                         (lay["k"], 2 * lay["k"], 4 * lay["k"]))
        self.assertFalse(set(allc) & set(lay["os_cpus"]))

    def test_app_excl_c6620(self):
        t = topo("c6620_5512u")
        core = {c: cs for ss in cl.cores_of(t).values() for cs in ss for c in cs}
        self.assertEqual(cl.layout(t, 4, 2, app_excl=True), cl.layout(t, 4, 2))   # fits on physical cores: as today
        self.assertEqual(cl.layout(t, 3, 4, app_excl=True), cl.layout(t, 3, 4))
        self.assertEqual(cl.layout(t, 8, 2)["placement"], "ht-sibling")            # default unchanged
        for k, dpa in ((8, 2), (4, 4)):
            l = cl.layout(t, k, dpa, app_excl=True)
            self.assertEqual(l["placement"], "ht-support")
            used = l["app"] + l["engines"] + l["drives"]
            self.assertEqual((len(used), len(set(used))), (k * (3 + dpa), k * (3 + dpa)))
            self.assertFalse(set(used) & set(l["os_cpus"]))
            for a in l["app"]:
                self.assertEqual([c for c in core[a] if c in used], [a])   # nothing else on an app core
        self.assertEqual(cl.layout(t, 8, 2, app_excl=True)["app"], [1, 4, 7, 10, 13, 16, 19, 22])
        self.assertIsNone(cl.layout(t, 8, 4, app_excl=True))                     # pure IO k = 8: 56 threads do not fit

    def test_split_c6620(self):
        t = topo("c6620_5512u")
        core = {c: cs for ss in cl.cores_of(t).values() for cs in ss for c in cs}
        one = cl.split_layout(t, 1, 4)
        self.assertEqual((one["app"], one["engines"], one["ts_dev"], one["native_dev"]), ([1], [2, 3], [4, 5], [2, 3, 4, 5]))
        c8 = cl.split_layout(t, 8, 2)   # compute 1, k = 8: both arms on physical cores only
        self.assertEqual(c8["app"], [1, 4, 7, 10, 13, 16, 19, 22])
        self.assertEqual((c8["ts_dev"], c8["native_dev"]), ([25, 26], c8["engines"]))
        self.assertEqual((c8["ts_place"], c8["native_place"]), ("same-socket", "same-socket"))
        p8 = cl.split_layout(t, 8, 4)   # pure IO, k = 8: native shares HT cores, never an app core's
        self.assertEqual((len(p8["native_dev"]), p8["native_place"], p8["ts_place"]), (32, "ht-support", "same-socket"))
        for s in (one, c8, p8):
            for a in s["app"]:
                self.assertFalse((set(core[a]) - {a}) & set(s["engines"] + s["ts_dev"] + s["native_dev"]))
            self.assertEqual(len(set(s["native_dev"])), len(s["native_dev"]))
            self.assertFalse(set(s["ts_dev"]) & set(s["engines"]))

    def test_split_points(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "p.csv")
            with open(p, "w") as f:
                f.write("point_id,mode,app_cpus,dev_cpus,placement,engine_cpus\n"
                        "p00000,7,1+4,7+8,ht-sibling,2+3+5+6\np00001,0,1+4,7+8,ht-sibling,2+3+5+6\n")
            subprocess.run([sys.executable, "-I", os.path.join(ROOT, "scripts/realcore/next/cl_layout.py"), "split", "--topo",
                            os.path.join(TOPO, "c6620_5512u.txt"), "--points", p, "--dpa", "4"],
                           capture_output=True, text=True, check=True)
            r = list(csv.DictReader(open(p)))
        self.assertEqual((r[0]["dev_cpus"], r[0]["engine_cpus"], r[0]["placement"]), ("7+8", "2+3+5+6", "same-socket"))
        self.assertEqual((r[1]["dev_cpus"], r[1]["engine_cpus"], r[1]["placement"]), ("2+3+5+6+7+8+9+10", "", "same-socket"))

    def test_r650(self):
        t = topo("r650_8360y")
        self.assertEqual(cl.max_k(t, 14), {"clean": 5, "cross-socket": 10, "any": 14})
        l1 = cl.layout(t, 1)
        self.assertEqual((l1["app"], l1["engines"], l1["drives"]), ([2], [4, 6], [8, 10, 12, 14]))
        self.assertFalse(l1["bracket"])
        self.assertEqual(l1["os_cpus"], [0, 72])
        for k in (4, 5, 8, 10, 14):
            self.check_disjoint(cl.layout(t, k))
        l5 = cl.layout(t, 5)   # 35 physical cores of socket 0 exactly
        self.assertEqual(l5["placement"], "same-socket")
        self.assertEqual(sockets(t, l5["app"] + l5["engines"] + l5["drives"]), {0})
        l8 = cl.layout(t, 8)
        self.assertEqual(l8["placement"], "cross-socket")
        self.assertTrue(l8["bracket"])
        self.assertEqual(sockets(t, l8["app"] + l8["engines"]), {0})   # the drives are what spills to socket 1
        self.assertEqual(sockets(t, l8["drives"]), {0, 1})
        self.assertEqual(l8["notes"], [])
        self.assertEqual(cl.layout(t, 9)["notes"], ["k > 8: needs IAU_ENGINE_MAX 32 (blocker B1)"])
        l14 = cl.layout(t, 14)
        self.assertEqual(l14["placement"], "cross-socket-ht-sibling")
        self.assertEqual(l14["max_cpu"], 126)   # 27 siblings (74, 76, ...) below CPU id 128
        self.assertEqual(max(c for c in l14["drives"]), 126)
        self.assertIsNone(cl.layout(t, 21))     # 147 threads on 142 usable CPUs

    def test_lab(self):
        t = topo("lab_6134")
        self.assertEqual(cl.max_k(t, 14), {"clean": 1, "cross-socket": 2, "any": 4})
        l1 = cl.layout(t, 1)
        self.assertEqual((l1["app"], l1["engines"], l1["drives"]), ([1], [2, 3], [4, 5, 6, 7]))
        self.assertEqual(cl.layout(t, 2)["placement"], "cross-socket")
        self.assertIsNone(cl.layout(t, 5))

    def test_2x56_node_numbering(self):
        t = topo("n2x56")
        self.assertEqual(cl.max_k(t, 14), {"clean": 7, "cross-socket": 14, "any": 14})
        self.assertEqual(cl.layout(t, 7)["placement"], "same-socket")
        l8 = cl.layout(t, 8)
        self.assertEqual(l8["placement"], "cross-socket")
        self.assertEqual(sockets(t, l8["drives"]), {0, 1})
        self.assertEqual(cl.layout(t, 14)["max_cpu"], 98)   # no HT sibling needed
        self.assertEqual(cl.layout(t, 1)["os_cpus"], [0, 112])

    def test_2x64_lcore_note(self):
        t = topo("n2x64")
        self.assertEqual(cl.max_k(t, 14)["clean"], 9)
        self.assertEqual(cl.layout(t, 9)["notes"], ["k > 8: needs IAU_ENGINE_MAX 32 (blocker B1)"])
        self.assertEqual(cl.layout(t, 14)["max_cpu"], 98)   # 55 CPUs on socket 0, the rest on socket 1, no HT, below 128
        big = cl.parse_topo("\n".join("%d,%d,0,0" % (c, c) for c in range(140)))   # one socket, 139 usable cores
        self.assertIn("blocker B3", " ".join(cl.layout(big, 19)["notes"]))   # CPU ids up to 133

    def test_pick_ks(self):
        self.assertEqual(cl.pick_ks(topo("r650_8360y"), [1, 4, 8], 14), [1, 4, 8, 14])
        self.assertEqual(cl.pick_ks(topo("lab_6134"), [1, 4, 8], 14), [1, 4])

    def test_parse_lscpu_default_columns(self):
        rows = cl.parse_topo("# CPU,Core,Socket,Node,,L1d,L1i,L2,L3\n0,0,0,0,,0,0,0,0\n1,0,0,0,,0,0,0,0\n")
        self.assertEqual(rows, [(0, 0, 0), (1, 0, 0)])


class Emit(unittest.TestCase):
    def test_emit_r650(self):
        cells = os.path.join(ROOT, "scripts/realcore/next/cells/r1_head_cells.csv")
        arms = os.path.join(ROOT, "scripts/realcore/next/arms/r1_arms.csv")
        with tempfile.TemporaryDirectory() as d:
            r = subprocess.run([sys.executable, "-I", os.path.join(ROOT, "scripts/realcore/next/cl_layout.py"), "emit",
                                "--topo", os.path.join(TOPO, "r650_8360y.txt"), "--cells", cells, "--arms", arms,
                                "--outdir", d], capture_output=True, text=True, check=True)
            self.assertIn("k=14", r.stdout)
            self.assertIn("k=14: skipped (more than 64 drives): g6q16n1024k1 bigg5x8", r.stdout)
            c1 = list(csv.DictReader(open(os.path.join(d, "cells_k1.csv"))))
            self.assertEqual([x["cell_id"] for x in c1], ["nzq4d32", "nzq4d128", "g6q16n1024k1", "bigg5x8"])
            self.assertEqual(c1[0]["engine_cpus"], "4+6")
            self.assertEqual(c1[0]["placement"], "same-socket")
            c4 = {x["cell_id"]: x for x in csv.DictReader(open(os.path.join(d, "cells_k4.csv")))}
            self.assertEqual(set(c4), {"nzq4d32k4", "nzq4d128k4", "g6q16n1024k4", "bigg5x8k4"})
            self.assertEqual(c4["g6q16n1024k4"]["controllers"], "64")
            self.assertEqual(c4["nzq4d128k4"]["controllers"], "16")
            self.assertEqual(c4["nzq4d128k4"]["engine_cpus"], "4+6+10+12+16+18+22+24")  # S0 F0 S1 F1 ...
            c8 = {x["cell_id"]: x for x in csv.DictReader(open(os.path.join(d, "cells_k8.csv")))}
            self.assertEqual(set(c8), {"nzq4d32k8", "nzq4d128k8", "bigg5x8k8"})   # g6q16 (16 per core) needs 128 drives
            self.assertEqual(c8["nzq4d128k8"]["placement"], "cross-socket")
            c14 = {x["cell_id"] for x in csv.DictReader(open(os.path.join(d, "cells_k14.csv")))}
            self.assertEqual(c14, {"nzq4d32k14", "nzq4d128k14"})
            a1 = list(csv.DictReader(open(os.path.join(d, "arms_k1.csv"))))
            a8 = {x["arm_id"]: x for x in csv.DictReader(open(os.path.join(d, "arms_k8.csv")))}
            self.assertEqual([x["arm_id"] for x in a1], ["S0n", "IAU2"])
            self.assertEqual(set(a8), {"S0n", "IAU2i8"})
            self.assertTrue(a8["IAU2i8"]["env"].endswith("SPDK_IAU2_INSTANCES=8;IAU2_INSTANCES=8"))
            self.assertNotIn("INSTANCES", a8["S0n"]["env"])
            self.assertTrue(os.path.exists(os.path.join(d, "layout.csv")))

    def test_dpa_and_standin_arms(self):
        t = topo("r650_8360y")
        l = cl.layout(t, 2, 2)
        self.assertEqual((len(l["app"]), len(l["engines"]), len(l["drives"])), (2, 4, 4))
        self.assertGreater(cl.max_k(t, 14, 2)["any"], cl.max_k(t, 14)["any"] - 1)
        arms = "arm_id,variant,tgt_variant,mode,env,trace\nTSd,nx-t1a,nx-t1a,7,IAU2_TS=1;IAU2_TS_DELIVERY=dsa,\nIAU2t,nx-t1a,nx-t1a,7,A=1,\n"
        out = {r["arm_id"]: r for r in cl.arm_rows(list(csv.DictReader(arms.splitlines())), 3)}
        self.assertEqual(set(out), {"TSdi3", "IAU2ti3"})
        self.assertNotIn("INSTANCES", out["TSdi3"]["env"])
        self.assertIn("IAU2_INSTANCES=3", out["IAU2ti3"]["env"])
        cells = os.path.join(ROOT, "scripts/realcore/next/cells/t1_mc_cells.csv")
        with tempfile.TemporaryDirectory() as d:
            ap = os.path.join(d, "a.csv")
            open(ap, "w").write(arms)
            subprocess.run([sys.executable, "-I", os.path.join(ROOT, "scripts/realcore/next/cl_layout.py"), "emit", "--topo",
                            os.path.join(TOPO, "r650_8360y.txt"), "--cells", cells, "--arms", ap, "--outdir", d, "--ks", "3",
                            "--dpa", "2"], capture_output=True, text=True, check=True)
            c3 = list(csv.DictReader(open(os.path.join(d, "cells_k3.csv"))))[0]
            self.assertEqual((c3["cell_id"], len(c3["engine_cpus"].split("+")), len(c3["dev_cpus"].split("+"))),
                             ("nzq4d128c1k3", 6, 6))

    def test_points_cldemote_arms(self):
        """PF-1: cl_points.sh with CL_ARMS / CL_TAG; every mode-7 arm (IAU2m, IAU2d) gets i<k> and the instances env."""
        arms = os.path.join(ROOT, "scripts/realcore/next/arms/r1_cd_arms.csv")
        with tempfile.TemporaryDirectory() as d:
            env = dict(os.environ, CL_ARMS=arms, CL_TAG="r1c_cd")
            subprocess.run(["bash", os.path.join(ROOT, "scripts/realcore/next/node/cl_points.sh"),
                            os.path.join(TOPO, "r650_8360y.txt"), d, "2", "1,2", "2"], env=env, capture_output=True,
                           text=True, check=True)
            self.assertEqual(sorted(os.listdir(os.path.join(d, "points"))),
                             ["r1c_cd_head_k1.csv", "r1c_cd_head_k2.csv", "r1c_cd_prof.csv", "r1c_cd_smoke_k1.csv",
                              "r1c_cd_smoke_k2.csv"])
            a2 = {x["arm_id"]: x for x in csv.DictReader(open(os.path.join(d, "head", "arms_k2.csv")))}
            self.assertEqual(set(a2), {"S0n", "IAU2mi2", "IAU2di2"})
            for a in ("IAU2mi2", "IAU2di2"):
                self.assertTrue(a2[a]["env"].endswith("SPDK_IAU2_INSTANCES=2;IAU2_INSTANCES=2"))
            self.assertIn("IAU2_CLDEMOTE=1", a2["IAU2di2"]["env"])
            self.assertNotIn("CLDEMOTE", a2["IAU2mi2"]["env"])
            pts = list(csv.DictReader(open(os.path.join(d, "points", "r1c_cd_smoke_k2.csv"))))
            self.assertEqual(sorted(p["arm"] for p in pts), ["IAU2di2", "IAU2mi2", "S0n"])
            self.assertTrue(all(p["tag"].startswith("r1c_cd_smoke_k2_") for p in pts))


if __name__ == "__main__":
    unittest.main()
