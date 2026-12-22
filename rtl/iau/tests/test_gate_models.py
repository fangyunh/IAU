import contextlib, io, os, sys, tempfile, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "syn"))
import gate_models as gm

NET = "module t(clk, rst_n, a, y);\n input clk;\n input rst_n;\n input [3:0] a;\n output y;\nendmodule\n"
HDR = "# in rst_n a\n# out y\n"


class T(unittest.TestCase):
    def run_ports(self, net, body):
        d = tempfile.mkdtemp()
        open(d + "/n.v", "w").write(net)
        open(d + "/p.ports", "w").write(HDR + body)
        with contextlib.redirect_stdout(io.StringIO()):
            gm.ports(d + "/p.ports", d, d + "/n.v")
        return open(d + "/ports.hex").read().split()

    def test_ok(self):
        self.assertEqual(self.run_ports(NET, " 0 3| 0\n 1 f| 1\n# end 2\n"), ["06", "3f"])

    def test_truncated(self):  # no footer, or a footer that does not match the line count
        for body in (" 0 3| 0\n 1 f| 1\n", " 0 3| 0\n 1 f| 1\n# end 3\n", " 0 3| 0\n 1 f"):
            with self.assertRaises(AssertionError):
                self.run_ports(NET, body)

    def test_two_modules(self):
        with self.assertRaises(AssertionError):
            self.run_ports(NET + "module u(x);\n input x;\nendmodule\n", " 0 3| 0\n# end 1\n")

    def test_range_not_zero_based(self):
        with self.assertRaises(AssertionError):
            self.run_ports(NET.replace("[3:0]", "[4:1]"), " 0 3| 0\n# end 1\n")

    def test_nmax(self):
        with self.assertRaises(AssertionError):
            self.run_ports(NET, " 0 3| 0\n" * (gm.NMAX + 1) + "# end %d\n" % (gm.NMAX + 1))


if __name__ == "__main__":
    unittest.main()
