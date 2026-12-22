"""Unit tests of rtl/iau/syn/mem_plan.py on a 3-bank toy table (plan Task 4)."""
import csv
import importlib.util
import os
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('mem_plan', os.path.join(HERE, '..', 'syn', 'mem_plan.py'))
mp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mp)

TOY_ROWS = [('srambank_64x4x16_6t122', 256, 16, 100.0),
            ('srambank_256x4x16_6t122', 1024, 16, 300.0),
            ('srambank_256x4x40_6t122', 1024, 40, 700.0)]


def toy_table(d):
    path = os.path.join(d, 'bank_table.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['name', 'words', 'bits', 'area_um2', 'um2_per_bit'])
        for name, words, bits, area in TOY_ROWS:
            w.writerow([name, words, bits, area, area / (words * bits)])
    return path


class TestMemPlan(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.banks = mp.load_banks(toy_table(self.tmp.name))

    def tearDown(self):
        self.tmp.cleanup()

    def test_load(self):
        self.assertEqual([(b['name'], b['words'], b['bits'], b['area']) for b in self.banks], TOY_ROWS)

    def test_cheapest_tiling(self):
        # 1024 x 16: 4 x 256x16 = 400, 1 x 1024x16 = 300, 1 x 1024x40 = 700
        p = mp.pick(1024, 16, self.banks)
        self.assertEqual((p['bank'], p['rows'], p['cols'], p['macros'], p['area']),
                         ('srambank_256x4x16_6t122', 1, 1, 1, 300.0))
        # 1024 x 40: the wide bank (700) beats 3 columns of x16 (900)
        p = mp.pick(1024, 40, self.banks)
        self.assertEqual((p['bank'], p['macros'], p['area']), ('srambank_256x4x40_6t122', 1, 700.0))

    def test_round_up(self):
        # 2048 x 41: x40 needs 2 x 2 = 2800, 1024x16 needs 2 x 3 = 1800, 256x16 needs 8 x 3 = 2400
        p = mp.pick(2048, 41, self.banks)
        self.assertEqual((p['bank'], p['rows'], p['cols'], p['macros'], p['area']),
                         ('srambank_256x4x16_6t122', 2, 3, 6, 1800.0))
        # 1000 words still take a whole bank row
        self.assertEqual(mp.pick(1000, 16, self.banks)['rows'], 1)

    def test_generic_below_256(self):
        p = mp.pick(8, 10, self.banks)
        self.assertEqual((p['bank'], p['words'], p['bits'], p['macros'], p['area']), ('generic', 0, 0, 0, 0.0))

    def test_outputs(self):
        out = os.path.join(self.tmp.name, 'mem')
        vh = os.path.join(self.tmp.name, 'banks.vh')
        tot = mp.run('must', self.banks, out, vh)
        with open(os.path.join(out, 'plan_must.csv')) as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(list(rows[0].keys()),
                         ['memory', 'bank', 'rows', 'columns', 'macros', 'area_um2', 'bits'])
        cmd = next(r for r in rows if r['memory'] == 'CMD')
        self.assertEqual(int(cmd['bits']), 16384 * 167)
        self.assertEqual(tot['macros'], sum(int(r['macros']) for r in rows))
        text = open(vh).read()
        for build in ('MUST', 'GOAL', 'SMALL'):
            self.assertIn('localparam integer IAU2_BANK_D_CMD_%s = ' % build, text)
        self.assertIn('localparam integer IAU2_BANK_D_CMD_SMALL = 0;', text)
        # every bank type a plan uses has a case item, none other
        used = {p['bank'] for b in mp.BUILDS for p in mp.sram_plan(b, self.banks)} - {'generic'}
        self.assertTrue(used)
        for b in self.banks:
            self.assertEqual(('%s u_bank' % b['name']) in text, b['name'] in used, b['name'])


if __name__ == '__main__':
    unittest.main()
