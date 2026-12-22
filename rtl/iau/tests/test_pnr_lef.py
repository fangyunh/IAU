import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'pnr'))
import legalize_lef as L

FIX = os.path.join(os.path.dirname(__file__), 'fixtures', 'pnr_bank.lef')


class T(unittest.TestCase):
    def setUp(self):
        self.t = open(FIX).read()

    def test_legalize(self):
        new, n, size, pins, lo = L.legalize(self.t)
        self.assertIn('RECT 0.104 0.173 0.458 0.221 ;', new)    # 0.048 side keeps its size
        self.assertIn('RECT 0.200 0.200 0.224 0.300 ;', new)    # on-grid sides untouched
        self.assertIn('RECT 0.005 0.256 0.353 0.350 ;', new)    # OBS grows (0.2565->0.256 down)
        self.assertIn('RECT 0.005 0.400 0.353 0.500 ;', new)    # OBS 0.0054->0.005
        self.assertNotIn('SITE', new)
        self.assertIn('USE GROUND', new)
        self.assertEqual(new.count('USE POWER'), 1)              # VDD stays
        self.assertEqual(size, '0.540x0.810')
        self.assertEqual(pins, ['VDD', 'VSS', 'q[0]', 'sdel[0]'])
        self.assertEqual(lo, ['sdel[0]'])
        self.assertGreater(n, 0)

    def test_vanishing_pin(self):
        bad = self.t.replace('RECT 0.1220 0.2165 0.1400 0.3765', 'RECT 0.1225 0.2165 0.1404 0.3765')
        with self.assertRaises(SystemExit):
            L.legalize(bad)

    def test_keep_width(self):  # 0.024 wide pin with half-grid edges keeps 0.024 (min width M4)
        t = self.t.replace('RECT 0.1040 0.3000 0.4580 0.3480', 'RECT 0.1040 0.3005 0.4580 0.3245')
        self.assertIn('RECT 0.104 0.301 0.458 0.325 ;', L.legalize(t)[0])

    def test_keep_width_nearest(self):  # lower edge 0.1046 rounds to 0.105, not up by <1 nm unbounded: shift <= 0.5 nm
        t = self.t.replace('RECT 0.1040 0.3000 0.4580 0.3480', 'RECT 0.1040 0.3006 0.4580 0.3246')
        self.assertIn('RECT 0.104 0.301 0.458 0.325 ;', L.legalize(t)[0])
        t = self.t.replace('RECT 0.1040 0.3000 0.4580 0.3480', 'RECT 0.1040 0.3004 0.4580 0.3244')
        self.assertIn('RECT 0.104 0.300 0.458 0.324 ;', L.legalize(t)[0])

    def test_size_off_grid(self):
        with self.assertRaises(AssertionError):
            L.legalize(self.t.replace('SIZE 0.540 BY 0.810', 'SIZE 0.541 BY 0.810'))


if __name__ == '__main__':
    unittest.main()
