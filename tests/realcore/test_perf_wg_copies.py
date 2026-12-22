"""IAU-next P3.11: the SPDK_PERF_WORKER_GROUP=1 path of spdk_nvme_perf keeps private perf_wg_* copies of the
helpers work_fn() inlines, and WG-SYNC-marked copies of work_fn() blocks, so that work_fn()'s code does not change
(a second caller of an original would end GCC's called-once inlining into work_fn()). These tests keep the copies
in step with the originals and keep the originals at one direct caller each.
IAU-next P4.12: the fault mode's perf_fault_* functions (SPDK_PERF_FAULT=1) are a fixed set, all PERF_FAULT_COLD
(.text.unlikely.perf_fault, not __attribute__((cold)): a cold callee splits its caller) and defined after work_fn();
its copies keep the originals' library calls (perf_fault_submit_io() / nvme_submit_io()'s one-iovec read and write,
perf_fault_check_io() / nvme_check_io()'s group poll, perf_fault_poll_ctrlrs() / nvme_poll_ctrlrs())."""
import os
import re
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PERF_C = os.path.join(os.path.dirname(os.path.dirname(HERE)), "spdk", "app", "spdk_nvme_perf", "perf.c")

COPIES = ("allocate_task", "submit_io", "cleanup_ns_worker_ctx", "print_periodic_performance")
# WG-SYNC block name -> (default-path function, worker-group function)
SYNC = {
    "warmup-reset": ("work_fn", "work_fn_worker_group"),
    "elapsed-time": ("work_fn", "work_fn_worker_group"),
    "periodic-print": ("work_fn", "work_fn_worker_group"),
    "transport-switch": ("nvme_dump_transport_stats", "perf_worker_dump_transport_statistics"),
}
MARK = re.compile(r"/\* WG-SYNC:([a-z-]+) (begin|end) \*/")
# P4.12: the fault mode's functions, a fixed set (a new or dropped one must update this test)
FAULT_FUNCS = ("perf_fault_classify", "perf_fault_io_complete", "perf_fault_abort_cb", "perf_fault_timeout_cb",
               "perf_fault_submit_io",
               "perf_fault_disconnect_cb", "perf_fault_ticks", "perf_fault_drain_bound", "perf_fault_check_io",
               "perf_fault_admin_tolerated", "perf_fault_poll_ctrlrs", "perf_fault_knob", "perf_fault_init",
               "perf_fault_setup", "perf_fault_attach", "perf_fault_print_end", "perf_idle_time_print")
FAULT_INLINE = ("perf_fault_inc",)     # static inline, inlined into the PERF_FAULT_COLD functions


def read_src():
    with open(PERF_C) as fh:
        return fh.read()


def match_brace(src, i):
    """src[i] == '{' -> index of its matching '}', skipping comments and string/char literals."""
    depth, n = 0, len(src)
    while i < n:
        c = src[i]
        if src.startswith("/*", i):
            i = src.index("*/", i + 2) + 2
            continue
        if src.startswith("//", i):
            i = src.index("\n", i)
            continue
        if c in "\"'":
            j = i + 1
            while src[j] != c:
                j += 2 if src[j] == "\\" else 1
            i = j + 1
            continue
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    raise ValueError("unbalanced braces")


def strip_comments(src):
    """Comments blanked (newlines kept), string/char literals kept."""
    out, i, n = [], 0, len(src)
    while i < n:
        if src.startswith("/*", i):
            j = src.index("*/", i + 2) + 2
            out.append(re.sub(r"[^\n]", " ", src[i:j]))
            i = j
        elif src.startswith("//", i):
            j = src.index("\n", i)
            out.append(" " * (j - i))
            i = j
        elif src[i] in "\"'":
            j = i + 1
            while src[j] != src[i]:
                j += 2 if src[j] == "\\" else 1
            out.append(src[i:j + 1])
            i = j + 1
        else:
            out.append(src[i])
            i += 1
    return "".join(out)


def func(src, name):
    """The full definition (return-type line through closing brace) of the one function `name`."""
    defs = list(re.finditer(r"^([^\n]*)\n%s\(" % re.escape(name), src, re.M))
    defs = [m for m in defs if m.group(1).startswith("static")]
    if len(defs) != 1:
        raise AssertionError("%s: %d definitions" % (name, len(defs)))
    m = defs[0]
    body = src.index("\n{", m.end()) + 1
    return src[m.start():match_brace(src, body) + 1]


def norm_copy(text):
    return text.replace("PERF_WG_NO_ICF ", "").replace("perf_wg_", "")


def sync_block(text, name):
    begin, end = "/* WG-SYNC:%s begin */" % name, "/* WG-SYNC:%s end */" % name
    if text.count(begin) != 1 or text.count(end) != 1:
        raise AssertionError("WG-SYNC:%s: %d begin / %d end markers" % (name, text.count(begin), text.count(end)))
    a, b = text.index(begin) + len(begin), text.index(end)
    if a > b:
        raise AssertionError("WG-SYNC:%s: end before begin" % name)
    return [x.strip() for x in text[a:b].strip("\n").splitlines()]


class PerfWgCopiesTest(unittest.TestCase):
    def setUp(self):
        self.src = read_src()

    def test_copy_set(self):
        """Exactly the four helper copies exist (a new or dropped copy must update this test)."""
        got = sorted(re.findall(r"^(perf_wg_\w+)\(", self.src, re.M))
        self.assertEqual(got, sorted("perf_wg_" + n for n in COPIES))

    def test_copies_match_originals(self):
        for n in COPIES:
            self.assertEqual(norm_copy(func(self.src, "perf_wg_" + n)), func(self.src, n), n)

    def test_copies_carry_no_icf(self):
        for n in COPIES:
            self.assertIn("PERF_WG_NO_ICF", func(self.src, "perf_wg_" + n).split("\n", 1)[0], n)

    def test_originals_keep_one_caller(self):
        """The default-path originals stay called once (from the default path), the copies only from the
        worker-group path: that is what keeps work_fn()'s called-once inlining."""
        callers = {"allocate_task": "submit_io", "submit_io": "work_fn", "cleanup_ns_worker_ctx": "work_fn",
                   "print_periodic_performance": "work_fn"}
        code = strip_comments(self.src)
        for n, caller in callers.items():
            call = re.compile(r"(?<![\w>.])%s\(" % n)
            defs = sum(1 for m in call.finditer(code) if code[m.start() - 1] == "\n")
            self.assertEqual(defs, 1, n)
            self.assertEqual(len(call.findall(code)) - defs, 1, "%s: direct callers" % n)
            self.assertEqual(len(call.findall(func(code, caller))), 1, "%s not called from %s" % (n, caller))
        wg = func(code, "work_fn_worker_group")
        for n in ("submit_io", "cleanup_ns_worker_ctx", "print_periodic_performance"):
            self.assertEqual(len(re.findall(r"\bperf_wg_%s\(" % n, wg)), 1, n)

    def test_sync_marker_set(self):
        names = {}
        for m in MARK.finditer(self.src):
            names.setdefault(m.group(1), []).append(m.group(2))
        self.assertEqual(sorted(names), sorted(SYNC))
        for n, ends in names.items():
            self.assertEqual(ends, ["begin", "end", "begin", "end"], n)

    def test_sync_blocks_match(self):
        for n, (dflt, wg) in SYNC.items():
            a = sync_block(func(self.src, dflt), n)
            b = [norm_copy(x) for x in sync_block(func(self.src, wg), n)]
            self.assertTrue(a, n)
            self.assertEqual(b, a, n)

    def test_raw_inval_knob_removed(self):
        """P4.12b I1: the RAW_INVAL_EVERY knob is gone from the code (the ns_cmd SGL split ignores next_sge_fn's return, so
        the failing callback never reached the payload builder); only the explanatory comment names it."""
        code = strip_comments(self.src)
        for word in ("RAW_INVAL", "raw_inval", "perf_fault_inval"):
            self.assertNotIn(word, code, word)
        self.assertNotIn("raw_inval_every", self.src)

    def test_fault_set_and_placement(self):
        """P4.12: exactly FAULT_FUNCS, each defined once with PERF_FAULT_COLD and after work_fn() (the default path's
        functions keep their places in perf.o's .text); PERF_FAULT_COLD places, never __attribute__((cold))."""
        got = sorted(set(re.findall(r"^(perf_fault_\w+|perf_idle_time_print)\(", self.src, re.M)))
        self.assertEqual(got, sorted(FAULT_FUNCS + FAULT_INLINE))
        wf = self.src.index("\nwork_fn(void *arg)\n")
        for n in FAULT_FUNCS + FAULT_INLINE:
            f = func(self.src, n)
            self.assertIn("static inline" if n in FAULT_INLINE else "PERF_FAULT_COLD", f.split("\n", 1)[0], n)
            self.assertGreater(self.src.index(f), wf, n)
        m = re.search(r"#define PERF_FAULT_COLD\s+(.*)", self.src)
        self.assertEqual(m.group(1).strip(), '__attribute__((noinline, section(".text.unlikely.perf_fault")))')
        self.assertNotIn("__attribute__((cold", strip_comments(self.src))

    def test_fault_calls_match_originals(self):
        """P4.12: the fault copies call the library as the originals do: perf_fault_submit_io()'s read / write =
        nvme_submit_io()'s one-iovec read / write but for the qpair argument and the callback; perf_fault_check_io()'s
        group poll = nvme_check_io()'s polling one but for the disconnect callback; perf_fault_poll_ctrlrs() =
        nvme_poll_ctrlrs() but for the tolerance term. work_fn() calls none of them."""
        code = strip_comments(self.src)

        def calls(fn, callee):
            body = func(code, fn)
            out = []
            for m in re.finditer(r"\b%s\(" % re.escape(callee), body):
                i = m.end() - 1
                depth, j = 0, i
                while True:
                    depth += {"(": 1, ")": -1}.get(body[j], 0)
                    if depth == 0:
                        break
                    j += 1
                out.append([a.strip() for a in re.sub(r"\s+", " ", body[i + 1:j]).split(",")])
            return out
        for c in ("spdk_nvme_ns_cmd_read_with_md", "spdk_nvme_ns_cmd_write_with_md"):
            o, f = calls("nvme_submit_io", c), calls("perf_fault_submit_io", c)
            self.assertEqual(len(o), 1, c)
            self.assertEqual(len(f), 1, c)
            norm = lambda a: [a[0]] + a[2:6] + [x.replace("perf_fault_io_complete", "io_complete") for x in a[6:]]
            self.assertEqual(norm(f[0]), norm(o[0]), c)
            self.assertEqual(o[0][1], "ns_ctx->u.nvme.qpair[qp_num]")
            self.assertEqual(f[0][1], "qpair")
        c = "spdk_nvme_poll_group_process_completions"
        self.assertEqual([a[:2] for a in calls("perf_fault_check_io", c)], [a[:2] for a in calls("nvme_check_io", c)])
        self.assertEqual(calls("perf_fault_check_io", c)[0][2], "perf_fault_disconnect_cb")
        self.assertEqual(func(code, "perf_fault_poll_ctrlrs").replace(" && !perf_fault_admin_tolerated()", "")
                         .replace("PERF_FAULT_COLD ", "").replace("perf_fault_poll_ctrlrs", "nvme_poll_ctrlrs"),
                         func(code, "nvme_poll_ctrlrs"))
        wf = func(code, "work_fn")
        for n in FAULT_FUNCS:
            self.assertNotIn(n, wf, n)
        wg = func(code, "work_fn_worker_group")
        self.assertEqual(len(re.findall(r"\bperf_idle_time_print\(", wg)), 1)
        self.assertNotIn("perf_fault_", wg)

    def test_helpers_on_synthetic_source(self):
        """The checker itself: braces in strings/comments are skipped, and a drifted copy is caught."""
        src = ("static void\nf(int x)\n{\n\tif (x) { printf(\"}\"); /* } */ }\n}\n"
               "static PERF_WG_NO_ICF void\nperf_wg_f(int x)\n{\n\tif (x) { printf(\"}\"); /* } */ }\n}\n")
        self.assertEqual(norm_copy(func(src, "perf_wg_f")), func(src, "f"))
        self.assertNotEqual(norm_copy(func(src.replace("(x) {", "(!x) {", 1), "perf_wg_f")),
                            func(src.replace("(x) {", "(!x) {", 1), "f"))
        with self.assertRaises(AssertionError):
            sync_block("/* WG-SYNC:x begin */ a", "x")


if __name__ == "__main__":
    unittest.main()
