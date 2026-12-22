import os, sys, tempfile, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../../scripts/realcore/next'))
import ssd_balance

def mk(root, name, iops):
    d = os.path.join(root, name, 'core0_qp1', 'logs'); os.makedirs(d)
    with open(os.path.join(d, 'run_s4096_q32_r1.log'), 'w') as f:
        for i, v in enumerate(iops):
            f.write(f'VFIOUSER (x/vfu{i}) NSID 1 from core  1: {v:.2f}   1.0  10.0  5.0  250.0\n')

class T(unittest.TestCase):
    def test(self):
        with tempfile.TemporaryDirectory() as t:
            mk(t, 'c_TSd_cellA', [5e6, 5e6, 4.9e6, 5e6]); mk(t, 'c_TSd_cellB', [5e6, 5e6, 2e6, 0])
            a = list(ssd_balance.rows(t + '/c_TSd_cellA'))[0]; b = list(ssd_balance.rows(t + '/c_TSd_cellB'))[0]
            self.assertEqual(a[:5], ['c', 'TSd', 'cellA', '1', 4]); self.assertGreaterEqual(a[7], 0.9)
            self.assertEqual(b[7], 0.0)
if __name__ == '__main__':
    unittest.main()
