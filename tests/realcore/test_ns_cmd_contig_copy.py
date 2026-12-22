#!/usr/bin/env python3
"""IAU-next P4.9 / P4.9b (plan rev 2 Step 4, I10; P4.9 review I2): the copy-sync guard of the request-free fast path.

nvme_ns_cmd_rw_contig() (spdk/lib/nvme/nvme_ns_cmd.c), where nvme_iau_fast_rw() (spdk/lib/nvme/nvme_iau.c) sends a
declined IO, is a copy of the stock body of the four contiguous entries spdk_nvme_ns_cmd_{read,write}{,_with_md}. These
tests extract each entry's body after its iau_fast block and nvme_ns_cmd_rw_contig()'s body, tokenize them (whitespace
and comments dropped), substitute the contig copy's parameters by the entry's values (metadata -> NULL for the entries
without one, opc -> the entry's opcode, apptag_mask / apptag -> 0 where the entry passes 0) and require equal token
sequences. They also pin each entry's iau_fast block (the first statement: `return nvme_iau_fast_rw(...)` with the
contig copy's twelve arguments, built from the entry's own parameters by the same substitutions), and the fast path's
decline (nvme_iau_fast_rw() has the contig copy's parameter list, and its only call of nvme_ns_cmd_rw_contig() is
`iq->st.declined++; return nvme_ns_cmd_rw_contig(<its twelve parameters in order>);`, the tail call). A mutation of one
argument in any copy makes them fail (the mutation tests below).
P4.11 (the S2 ablation): nvme_iau_fast_rw() is the dispatcher: its C form (the non-x86-64 #else) is exactly the S2-bit
test and the two tail calls with the twelve parameters in order, nvme_iau_s2_fast_rw() (nvme_iau_s2.c) and tile_fast_rw()
(the P4.9b body); the x86-64 asm form tests the same bit and jumps to the same two functions; each target has the contig
copy's parameter list and its only call of nvme_ns_cmd_rw_contig() is its counted tail call (iq->st.declined / s->st.declined).
IAU2 (Task 11): the entries' block tests iau_fast || iau2 and returns nvme_iau_hook_rw() (nvme_iau2.c), whose C form is the
iau2 test and the two tail calls (nvme_iau2_rw(), nvme_iau_fast_rw()) and whose asm form tests the iau2 bit (0x80 of byte
12) and jumps to the same two; nvme_iau2_rw() and its cold half iau2_rw_slow() have the copy's parameter list, the first
reaches the second only by `return iau2_rw_slow(<the twelve>);` and the second the stock body only by
`a->stock = 1; return nvme_ns_cmd_rw_contig(<the twelve>);`."""
import os
import re
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "spdk", "lib", "nvme", "nvme_ns_cmd.c")
SRC_IAU = os.path.join(HERE, "..", "..", "spdk", "lib", "nvme", "nvme_iau.c")
SRC_S2 = os.path.join(HERE, "..", "..", "spdk", "lib", "nvme", "nvme_iau_s2.c")
SRC_IAU2 = os.path.join(HERE, "..", "..", "spdk", "lib", "nvme", "nvme_iau2.c")
TOK = re.compile(r"[A-Za-z_][A-Za-z0-9_]*|0[xX][0-9a-fA-F]+[uUlL]*|[0-9]+[uUlL]*|->|&&|\|\||==|!=|<=|>=|<<|>>|\+\+|--|\S")
# entry -> (opcode, has metadata)
ENTRIES = {
    "spdk_nvme_ns_cmd_read": ("SPDK_NVME_OPC_READ", False),
    "spdk_nvme_ns_cmd_read_with_md": ("SPDK_NVME_OPC_READ", True),
    "spdk_nvme_ns_cmd_write": ("SPDK_NVME_OPC_WRITE", False),
    "spdk_nvme_ns_cmd_write_with_md": ("SPDK_NVME_OPC_WRITE", True),
}
CONTIG_PARAMS = ["ns", "qpair", "buffer", "metadata", "lba", "lba_count", "cb_fn", "cb_arg", "opc", "io_flags",
                 "apptag_mask", "apptag"]


def strip_comments(s):
    return re.sub(r"/\*.*?\*/|//[^\n]*", " ", s, flags=re.S)


def toks(s):
    return TOK.findall(strip_comments(s))


def function(src, name):
    """(parameter text, body text without the outer braces) of the function definition `name`"""
    m = re.search(r"(?m)^%s\(" % re.escape(name), src)
    if m is None:
        raise AssertionError("no definition of %s" % name)
    i = m.end() - 1
    depth, j = 0, i
    while True:
        if src[j] == "(":
            depth += 1
        elif src[j] == ")":
            depth -= 1
            if depth == 0:
                break
        j += 1
    params = src[i + 1:j]
    k = src.index("{", j)
    depth, e = 0, k
    while True:
        if src[e] == "{":
            depth += 1
        elif src[e] == "}":
            depth -= 1
            if depth == 0:
                break
        e += 1
    return params, src[k + 1:e]


def param_names(params):
    """the parameter names of a C parameter list, in order"""
    return [toks(p)[-1] for p in strip_comments(params).split(",")]


HOOK_BLOCK = re.compile(r"\n\tif \(spdk_unlikely\(qpair->iau_fast \|\| qpair->iau2\)\) \{\n(.*?)\n\t\}\n", re.S)


def entry_split(body):
    """(iau_fast block statements, the body without the block) of an entry; the block is the first statement after
    the declarations"""
    blocks = HOOK_BLOCK.findall(body)
    if len(blocks) != 1:
        raise AssertionError("expected exactly one iau_fast block, found %d" % len(blocks))
    m = HOOK_BLOCK.search(body)
    before = toks(body[:m.start()])
    if before != toks("struct nvme_request *req; struct nvme_payload payload; int rc = 0;"):
        raise AssertionError("the iau_fast block is not the first statement: %r" % before)
    return blocks[0], body[:m.start()] + "\n" + body[m.end():]


def substitute(ts, sub):
    return [sub.get(t, t) for t in ts]


def call(f, args):
    return [f, "("] + sum(([x, ","] for x in args), [])[:-1] + [")"]


def check_decline(src_t, name, cparams, counter):
    """name (in src_t) has the contig copy's parameter list, and its only call of nvme_ns_cmd_rw_contig() is the counted
    tail call `{ <counter>->st.declined++; return nvme_ns_cmd_rw_contig(<the twelve parameters>); }`"""
    fparams, fbody = function(src_t, name)
    if toks(fparams) != toks(cparams):
        raise AssertionError("%s parameters %r differ from nvme_ns_cmd_rw_contig's %r" % (name, toks(fparams), toks(cparams)))
    ft = toks(fbody)
    if ft.count("nvme_ns_cmd_rw_contig") != 1:
        raise AssertionError("%s calls nvme_ns_cmd_rw_contig %d times" % (name, ft.count("nvme_ns_cmd_rw_contig")))
    want = ["{", counter, "->", "st", ".", "declined", "++", ";", "return"] + call("nvme_ns_cmd_rw_contig",
                                                                                  CONTIG_PARAMS) + [";", "}"]
    if not any(ft[i:i + len(want)] == want for i in range(len(ft))):
        raise AssertionError("%s: no decline block %r" % (name, want))


ASM_HOOK2 = '"\\ttestb $0x80, 12(%rsi)\\n\\tjne nvme_iau2_rw@PLT\\n\\tjmp nvme_iau_fast_rw@PLT\\n"'


def check_iau2(src2, cparams):
    """nvme_iau2.c: the hook (C and asm forms), nvme_iau2_rw() and iau2_rw_slow() with the copy's parameters and their
    tail calls with the twelve parameters in order"""
    hparams, hbody = function(src2, "nvme_iau_hook_rw")
    if toks(hparams) != toks(cparams):
        raise AssertionError("nvme_iau_hook_rw parameters %r" % toks(hparams))
    want = (toks("if (qpair->iau2) {") + ["return"] + call("nvme_iau2_rw", CONTIG_PARAMS) + [";", "}", "return"] +
            call("nvme_iau_fast_rw", CONTIG_PARAMS) + [";"])
    if toks(hbody) != want:
        raise AssertionError("nvme_iau_hook_rw: not the hook %r" % toks(hbody))
    if src2.count(ASM_HOOK2) != 1:
        raise AssertionError("nvme_iau_hook_rw: not the x86-64 hook (testb of iau2, jne nvme_iau2_rw, jmp nvme_iau_fast_rw)")
    for name, callee, lead in [("nvme_iau2_rw", "iau2_rw_slow", ["return"]),
                               ("iau2_rw_slow", "nvme_ns_cmd_rw_contig", toks("a->stock = 1;") + ["return"])]:
        fparams, fbody = function(src2, name)
        if toks(fparams) != toks(cparams):
            raise AssertionError("%s parameters %r differ from nvme_ns_cmd_rw_contig's" % (name, toks(fparams)))
        ft = toks(fbody)
        w = lead + call(callee, CONTIG_PARAMS) + [";"]
        if ft.count(callee) != 1 or not any(ft[i:i + len(w)] == w for i in range(len(ft))):
            raise AssertionError("%s: not one tail call %r" % (name, w))


ASM_DISPATCH = ('"\\ttestb $" NVME_IAU_STR(NVME_IAU_KIND_S2_BIT) ", " NVME_IAU_STR(NVME_IAU_KIND_BYTE) "(%rsi)\\n"\n'
                '\t"\\tjne nvme_iau_s2_fast_rw@PLT\\n\\tjmp tile_fast_rw\\n')


def check_source(src, src_iau, src_s2=None, src_iau2=None):
    """every assertion of this guard on the source texts; raises AssertionError on the first violation"""
    cparams, cbody = function(src, "nvme_ns_cmd_rw_contig")
    cnames = param_names(cparams)
    if cnames != CONTIG_PARAMS:
        raise AssertionError("nvme_ns_cmd_rw_contig parameters %r" % cnames)
    ctoks = toks(cbody)
    for entry, (opc, md) in ENTRIES.items():
        eparams, ebody = function(src, entry)
        enames = param_names(eparams)
        block, rest = entry_split(ebody)
        sub = {"metadata": "metadata" if md else "NULL", "opc": opc, "apptag_mask": "apptag_mask" if md else "0",
               "apptag": "apptag" if md else "0"}
        # the block: return nvme_iau_hook_rw(<the contig copy's arguments, as the entry's stock body passes them>)
        args = substitute(CONTIG_PARAMS, sub)
        missing = [a for a in args if a not in enames and not a.isupper() and a not in ("NULL", "0")]
        if missing:
            raise AssertionError("%s: %r are not its parameters" % (entry, missing))
        want = ["return"] + call("nvme_iau_hook_rw", args) + [";"]
        if toks(block) != want:
            raise AssertionError("%s: iau_fast block %r, expected %r" % (entry, toks(block), want))
        if substitute(ctoks, sub) != toks(rest):
            raise AssertionError("%s: its body differs from nvme_ns_cmd_rw_contig()'s copy" % entry)
    # P4.11: the dispatcher (its C form; the x86-64 asm form below) and its two targets
    fparams, fbody = function(src_iau, "nvme_iau_fast_rw")
    if toks(fparams) != toks(cparams):
        raise AssertionError("nvme_iau_fast_rw parameters %r differ from nvme_ns_cmd_rw_contig's %r"
                             % (toks(fparams), toks(cparams)))
    want = (toks("if (spdk_unlikely((qpair->iau_kind & NVME_IAU_KIND_S2) != 0)) {") + ["return"] +
            call("nvme_iau_s2_fast_rw", CONTIG_PARAMS) + [";", "}", "return"] + call("tile_fast_rw", CONTIG_PARAMS) + [";"])
    if toks(fbody) != want:
        raise AssertionError("nvme_iau_fast_rw: not the dispatcher %r" % toks(fbody))
    if src_iau.count(ASM_DISPATCH) != 1 or src_iau.count("#define NVME_IAU_KIND_S2_BIT\t0x40") != 1 or \
            src_iau.count("#define NVME_IAU_KIND_BYTE\t12") != 1:
        raise AssertionError("nvme_iau_fast_rw: not the x86-64 dispatcher (testb of the S2 bit, jne S2, jmp v6)")
    check_decline(src_iau, "tile_fast_rw", cparams, "iq")
    if src_s2 is not None:
        check_decline(src_s2, "nvme_iau_s2_fast_rw", cparams, "s")
    if src_iau2 is not None:
        check_iau2(src_iau2, cparams)
    return True


class ContigCopyTest(unittest.TestCase):
    def setUp(self):
        with open(SRC) as f:
            self.src = f.read()
        with open(SRC_IAU) as f:
            self.src_iau = f.read()
        with open(SRC_S2) as f:
            self.src_s2 = f.read()
        with open(SRC_IAU2) as f:
            self.src_iau2 = f.read()

    def test_copies_equal(self):
        self.assertTrue(check_source(self.src, self.src_iau, self.src_s2, self.src_iau2))

    def test_iau2_mutations_fail(self):
        """IAU2: the hook's bit, targets and arguments, the slow half's and the stock body's arguments"""
        for old, new in [
            ("\\ttestb $0x80, 12(%rsi)", "\\ttestb $0x40, 12(%rsi)"),
            ("\\tjne nvme_iau2_rw@PLT\\n\\tjmp nvme_iau_fast_rw@PLT", "\\tje nvme_iau2_rw@PLT\\n\\tjmp nvme_iau_fast_rw@PLT"),
            ("\tif (qpair->iau2) {", "\tif (qpair->iau_fast) {"),
            ("\t\treturn nvme_iau2_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,\n"
             "\t\t\t\t    apptag_mask, apptag);",
             "\t\treturn nvme_iau2_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,\n"
             "\t\t\t\t    apptag, apptag_mask);"),
            ("return iau2_rw_slow(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags, apptag_mask,",
             "return iau2_rw_slow(ns, qpair, buffer, metadata, lba, lba_count, cb_arg, cb_fn, opc, io_flags, apptag_mask,"),
            ("\ta->stock = 1;\t/* the stock pass polls the qpair's own queue */\n\treturn nvme_ns_cmd_rw_contig(ns, qpair, buffer, "
             "metadata,", "\ta->stock = 1;\t/* the stock pass polls the qpair's own queue */\n\treturn nvme_ns_cmd_rw_contig(ns, qpair, "
             "buffer, NULL,"),
        ]:
            with self.assertRaises(AssertionError):
                check_source(self.src, self.src_iau, self.src_s2, self.mutated(self.src_iau2, old, new))

    def test_dispatch_mutations_fail(self):
        """P4.11: the dispatcher's arguments, its targets, its asm test and jumps, and S2's decline"""
        for old, new in [
            ("return nvme_iau_s2_fast_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,",
             "return nvme_iau_s2_fast_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_arg, cb_fn, opc, io_flags,"),
            ("return tile_fast_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags, apptag_mask, apptag);",
             "return tile_fast_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags, apptag, apptag_mask);"),
            ("if (spdk_unlikely((qpair->iau_kind & NVME_IAU_KIND_S2) != 0)) {",
             "if (spdk_unlikely((qpair->iau_kind & NVME_IAU_KIND_TILE) != 0)) {"),
            ("\\tjne nvme_iau_s2_fast_rw@PLT\\n\\tjmp tile_fast_rw", "\\tje nvme_iau_s2_fast_rw@PLT\\n\\tjmp tile_fast_rw"),
            ("#define NVME_IAU_KIND_BYTE\t12", "#define NVME_IAU_KIND_BYTE\t13"),
        ]:
            with self.assertRaises(AssertionError):
                check_source(self.src, self.mutated(self.src_iau, old, new), self.src_s2)
        for old, new in [
            ("\t\ts->st.declined++;\n\t\treturn nvme_ns_cmd_rw_contig(", "\t\treturn nvme_ns_cmd_rw_contig("),
            ("return nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,\n"
             "\t\t\t\t\t     apptag_mask, apptag);",
             "return nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,\n"
             "\t\t\t\t\t     apptag, apptag_mask);"),
        ]:
            with self.assertRaises(AssertionError):
                check_source(self.src, self.src_iau, self.mutated(self.src_s2, old, new))

    def test_copy_out_of_text(self):
        """the copy is in the hook section (NVME_IAU_HOOK), noipa, extern (the fast path's decline jumps to it); the
        P4.9 hooks are gone"""
        self.assertIn('#define NVME_IAU_HOOK __attribute__((noipa, section(".text.nvme_iau_hook")))', self.src)
        self.assertRegex(self.src, r"(?m)^int NVME_IAU_HOOK\nnvme_ns_cmd_rw_contig\(")
        self.assertNotRegex(self.src, r"nvme_iau_ns_cmd_|nvme_iau_fast_submit|NVME_IAU_HOOK_PAD")

    def mutated(self, src, old, new, count=1):
        self.assertEqual(src.count(old), count, old)
        return src.replace(old, new)

    def test_mutations_fail(self):
        """one changed argument or statement in any copy makes the guard fail"""
        _, cbody = function(self.src, "nvme_ns_cmd_rw_contig")
        muts = [
            # the copy: apptag_mask and apptag swapped; cdw13 1; check_sgl true; the -EINVAL changed
            (cbody, cbody.replace("io_flags, apptag_mask,\n\t\t\t      apptag, 0, false", "io_flags, apptag,\n\t\t\t      apptag_mask, 0, false")),
            (cbody, cbody.replace("apptag, 0, false, NULL, &rc", "apptag, 1, false, NULL, &rc")),
            (cbody, cbody.replace("apptag, 0, false, NULL, &rc", "apptag, 0, true, NULL, &rc")),
            (cbody, cbody.replace("return -EINVAL;", "return -ENOMEM;")),
            (cbody, cbody.replace("ns->sectors_per_max_io,", "ns->sectors_per_max_io_no_md,")),
        ]
        for old, new in muts:
            self.assertNotEqual(old, new)
            with self.assertRaises(AssertionError):
                check_source(self.src.replace(old, new), self.src_iau)
        # an entry's stock body; an iau_fast block's argument order, opcode, md and apptag arguments
        for old, new in [
            ("SPDK_NVME_OPC_WRITE,\n\t\t\t      io_flags, apptag_mask, apptag, 0, false, NULL, &rc);",
             "SPDK_NVME_OPC_WRITE,\n\t\t\t      io_flags, apptag, apptag_mask, 0, false, NULL, &rc);"),
            ("return nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_READ,",
             "return nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_arg, cb_fn, SPDK_NVME_OPC_READ,"),
            ("return nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_WRITE,",
             "return nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_READ,"),
            ("return nvme_iau_hook_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_READ,",
             "return nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_READ,"),
            ("\tif (spdk_unlikely(qpair->iau_fast || qpair->iau2)) {\n\t\treturn nvme_iau_hook_rw(ns, qpair, buffer, NULL, "
             "lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_READ,",
             "\tif (spdk_unlikely(qpair->iau_fast)) {\n\t\treturn nvme_iau_hook_rw(ns, qpair, buffer, NULL, "
             "lba, lba_count, cb_fn, cb_arg, SPDK_NVME_OPC_READ,"),
            ("cb_arg, SPDK_NVME_OPC_WRITE,\n\t\t\t\t\tio_flags, apptag_mask, apptag);",
             "cb_arg, SPDK_NVME_OPC_WRITE,\n\t\t\t\t\tio_flags, 0, apptag);"),
        ]:
            with self.assertRaises(AssertionError):
                check_source(self.mutated(self.src, old, new), self.src_iau)
        # an iau_fast block that is not the first statement
        with self.assertRaises(AssertionError):
            check_source(self.mutated(self.src, "\tint rc = 0;\n\n\tif (spdk_unlikely(qpair->iau_fast || qpair->iau2)) {\n"
                                      "\t\treturn nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, "
                                      "SPDK_NVME_OPC_WRITE,",
                                      "\tint rc = 0;\n\n\trc = 0;\n\tif (spdk_unlikely(qpair->iau_fast || qpair->iau2)) {\n"
                                      "\t\treturn nvme_iau_hook_rw(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, "
                                      "SPDK_NVME_OPC_WRITE,"), self.src_iau)
        # the fast path's decline: apptag / apptag_mask swapped, metadata dropped, not counted, no tail call (the
        # stock body's result dropped), and a parameter list that is not the copy's
        for old, new in [
            ("return nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,\n"
             "\t\t\t\t\t     apptag_mask, apptag);",
             "return nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,\n"
             "\t\t\t\t\t     apptag, apptag_mask);"),
            ("return nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba,",
             "return nvme_ns_cmd_rw_contig(ns, qpair, buffer, NULL, lba,"),
            ("\t\tiq->st.declined++;\n\t\treturn nvme_ns_cmd_rw_contig(", "\t\treturn nvme_ns_cmd_rw_contig("),
            ("\t\treturn nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba,",
             "\t\t(void)nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba,"),
            ("\t\t uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc, uint32_t io_flags,\n"
             "\t\t uint16_t apptag_mask, uint16_t apptag)\n{",
             "\t\t uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint8_t opc, uint32_t io_flags,\n"
             "\t\t uint16_t apptag_mask, uint16_t apptag)\n{"),
        ]:
            with self.assertRaises(AssertionError):
                check_source(self.src, self.mutated(self.src_iau, old, new))


if __name__ == "__main__":
    unittest.main()
