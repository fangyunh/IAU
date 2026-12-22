import os, sys, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "syn"))
import lib_check as lc
FIX = os.path.join(HERE, "fixtures")

class T(unittest.TestCase):
    def lib(self):
        return lc.parse_lib(open(os.path.join(FIX, "bank.lib")).read())
    def test_parse(self):
        cell = lc.find(self.lib(), "cell")[0]
        self.assertAlmostEqual(float(cell.attrs["area"]), 249.14304)
        self.assertEqual({p.args for p in lc.find(cell, "pin")},
                         {"clk", "ADDRESS[0]", "dataout[0]"})
        self.assertEqual(lc.table(lc.find(cell, "cell_rise")[0]), [[0.1, 0.2], [0.3, 0.4]])
    def test_area_rule_pass(self):
        w, h = lc.lef_size(os.path.join(FIX, "bank.lef"))
        self.assertTrue(lc.area_ok(249.14304, w, h))
    def test_area_rule_fails_on_4x(self):
        w, h = lc.lef_size(os.path.join(FIX, "bank_4x.lef"))
        self.assertFalse(lc.area_ok(249.14304, w, h))
    def test_bank_row(self):
        r = lc.bank_row("srambank_64x4x16_6t122", self.lib(), os.path.join(FIX, "bank.lef"))
        self.assertEqual((r["words"], r["bits"]), (256, 16))
        self.assertAlmostEqual(r["clk_to_dataout_ns"], 0.4)
        self.assertEqual(r["power_pins"], "ADDRESS+dataout")

if __name__ == "__main__":
    unittest.main()
