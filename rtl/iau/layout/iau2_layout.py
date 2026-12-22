#!/usr/bin/env python3
"""IAU2 RTL layout: the one source of every constant shared with software and between RTL blocks (C4.9).

--gen writes rtl/iau/src/iau2_defs.vh (Verilog-2005 localparams and functions, `include`d inside each module) and
rtl/iau/layout/iau2_layout_gen.h (C #define RTL_*); --check regenerates both and diffs them against the committed
files (--rtl DIR: the rtl/iau tree to compare, default this script's). check_layout.c ties the C header
to spdk_internal/iau2_abi.h, iau2_host.h, the C model's state byte and spdk/nvme_spec.h.
Values: design.md sections 1.1, 1.3, 2 (frozen MAS). Bit 0 = byte 0 bit 0, little endian. Bank choice is not here."""
import argparse, difflib, os, sys

# Constant groups: (prefix, Verilog width (0 = integer), [(name, value, paired C symbol or None)]).
# A paired symbol is checked equal by check_layout.c; None = RTL only or between RTL blocks only.
CONSTS = [
    ("OP", 8, [  # descriptor op codes (iau2_abi.h enum iau2_op)
        ("NONE", 0x00, "IAU2_OP_NONE"), ("READ", 0x01, "IAU2_OP_READ"), ("WRITE", 0x02, "IAU2_OP_WRITE"),
        ("FLUSH", 0x03, "IAU2_OP_FLUSH"), ("WRITE_ZEROES", 0x04, "IAU2_OP_WRITE_ZEROES"),
        ("COMPARE", 0x05, "IAU2_OP_COMPARE"), ("VERIFY", 0x06, "IAU2_OP_VERIFY"), ("DSM", 0x07, "IAU2_OP_DSM"),
        ("PASSTHRU", 0x08, "IAU2_OP_PASSTHRU"), ("RETRY", 0x80, "IAU2_OP_RETRY"), ("GIVEUP", 0x81, "IAU2_OP_GIVEUP"),
        ("ABORT", 0x82, "IAU2_OP_ABORT"), ("DRIVE_DOWN", 0x83, "IAU2_OP_DRIVE_DOWN"),
        ("DRIVE_RETRY_ALL", 0x84, "IAU2_OP_DRIVE_RETRY_ALL"), ("DRIVE_GIVEUP_ALL", 0x85, "IAU2_OP_DRIVE_GIVEUP_ALL"),
        ("DETACH", 0x86, "IAU2_OP_DETACH"),
        ("SHUTDOWN", 0x87, None)]),  # RTL only (design.md A-05)
    ("F", 8, [("FUA", 0x01, "IAU2_F_FUA"), ("LIMITED_RETRY", 0x02, "IAU2_F_LIMITED_RETRY"),
              ("LIST", 0x04, "IAU2_F_LIST")]),
    ("FB", 0, [("FUA", 0, None), ("LIMITED_RETRY", 1, None), ("LIST", 2, None)]),  # bit index of each F_ flag
    ("RF", 8, [("VALID", 0x01, "IAU2_RF_VALID"), ("EXC", 0x02, "IAU2_RF_EXC"), ("FETCHED", 0x04, "IAU2_RF_FETCHED"),
               ("LAP", 0x80, "IAU2_RF_LAP")]),
    ("X", 8, [("BUSY", 1, "IAU2_X_BUSY"), ("ERROR", 2, "IAU2_X_ERROR"), ("TIMEOUT", 3, "IAU2_X_TIMEOUT"),
              ("ABORTED", 4, "IAU2_X_ABORTED"), ("LATE", 5, "IAU2_X_LATE"), ("BAD_DESC", 6, "IAU2_X_BAD_DESC")]),
    ("SC", 8, [  # NVMe generic command status codes the tile sends (SUCCESS: cpl's error test, B-098)
        ("SUCCESS", 0x00, "SPDK_NVME_SC_SUCCESS"), ("INVALID_OPCODE", 0x01, "SPDK_NVME_SC_INVALID_OPCODE"), ("INVALID_FIELD", 0x02, "SPDK_NVME_SC_INVALID_FIELD"),
        ("ABORTED_BY_REQUEST", 0x07, "SPDK_NVME_SC_ABORTED_BY_REQUEST"),
        ("INVALID_NAMESPACE_OR_FORMAT", 0x0B, "SPDK_NVME_SC_INVALID_NAMESPACE_OR_FORMAT"),
        ("COMMAND_SEQUENCE_ERROR", 0x0C, "SPDK_NVME_SC_COMMAND_SEQUENCE_ERROR"),
        ("NAMESPACE_NOT_READY", 0x82, "SPDK_NVME_SC_NAMESPACE_NOT_READY")]),
    ("SCT", 3, [("GENERIC", 0, "SPDK_NVME_SCT_GENERIC")]),  # status code type of a success (cpl, B-098)
    ("REG", 16, [  # core face byte addresses (design.md section 2; the testbed's BAR0 base 0x6000 becomes 0)
        ("STRIDE", 64, "IAU2_REG_STRIDE"), ("DESC_ADDR", 0, "IAU2_REG_DESC_ADDR"), ("REC_ADDR", 8, "IAU2_REG_REC_ADDR"),
        ("DESC_LINES", 16, "IAU2_REG_DESC_LINES"), ("REC_LINES", 20, "IAU2_REG_REC_LINES"),
        ("CORE_ID", 24, "IAU2_REG_CORE_ID"), ("DOORBELL", 32, "IAU2_REG_DOORBELL"),
        ("REGISTERED", 40, "IAU2_REG_REGISTERED"),
        ("CORE_BASE", 0x0000, None),
        ("DRV_BASE", 0x0800, None), ("DRV_STRIDE", 32, None), ("DRV_NSID", 0, None), ("DRV_MAX_BLOCKS", 8, None),
        ("DRV_CFG", 16, None), ("DRV_ATTACH", 24, None),
        ("Q_BASE", 0x1000, None), ("Q_STRIDE", 32, None), ("Q_SQ_DB_ADDR", 0, None), ("Q_CQ_DB_ADDR", 8, None),
        ("Q_STATE", 16, None),
        ("TILE_BASE", 0x2000, None), ("TICK_CYC", 0x2000, None), ("HOLD_CYC", 0x2008, None), ("CTRL", 0x2010, None),
        ("CNT_BASE", 0x2040, None), ("CNT_STRIDE", 8, None)]),
    ("CNT", 0, [  # counter i at REG_CNT_BASE + 8i (cnt_inc bit i)
        ("DROPPED", 0, None), ("BUSY", 1, None), ("BAD", 2, None), ("TIMEOUTS", 3, None), ("LATE", 4, None),
        ("QUARANTINED", 5, None), ("STALE", 6, None), ("CORES_DROPPED", 7, None), ("BAD_DOORBELL", 8, None),
        ("SWEEP_OVERRUN", 9, None), ("BAD_DRIVE_REQ", 10, None), ("BAD_CFG", 11, None), ("N", 12, None)]),
    ("", 0, [  # sizes (ABI and must-build values; module parameters may differ in the small build) and face widths
        ("DESC_LINES", 256, "IAU2_DESC_LINES"), ("REC_LINES", 4096, "IAU2_REC_LINES"),
        ("POS", 512, "IAU2_QUEUE_POSITIONS"), ("QPD", 2, "IAU2_QUEUES_PER_DRIVE"), ("GUAR", 256, "IAU2_GUARANTEE"),
        ("CB_TABLE", 256, "IAU2_CB_TABLE"),
        ("CORES_MAX", 32, "IAU2_REG_MAX_CORES"), ("DRIVES_MAX", 64, None), ("QUEUES_MAX", 128, None),
        # the must build (plan section 5) for the replay's trace writers (gen_trace.py, capture.c) and the tile tb
        ("MUST_SLOTS", 16384, "IAU2_SLOTS"), ("MUST_CORES", 16, None), ("MUST_DRIVES", 32, None), ("MUST_PT_N", 16, None),
        ("LINE_W", 512, None), ("LINE_ADDR_W", 58, None), ("MTAG_W", 5, None), ("MTAG_PT", 16, None),
        ("DQ_LEN_W", 13, None), ("DQ_SRC_W", 7, None), ("DQ_TAG_W", 8, None), ("DB_DATA_W", 32, None),
        ("LNW", 32, None), ("QCW", 16, None), ("REG_ADDR_W", 16, None), ("ADDR_W", 64, None),
        ("CPLIN_N", 4, None),  # iau2_cpl input buffer entries (power of two: the pointer wrap)
        ("SKID_N", 2, None),  # iau2_skid entries (output entry + skid entry): the depth of every face crossing buffer
        ("HOLD_W", 16, None),  # HOLD_CYC register field width (design.md section 2), the record writer's timers
        ("TICK_W", 32, None),  # TICK_CYC register field width (design.md section 2), the watchdog's cycle count
        ("CTL_N", 4, None),  # iau2_ctl control queue entries (design.md section 0)
        # sweep reserved share (design.md 0, 5.4): one SUP grant in SWEEP_K arbitration cycles, SWEEP_K_SMALL below
        # SWEEP_K_SMALL_BELOW slots (the small build); the rule is iau2_sweep_k(SLOTS) in iau2_defs.vh
        ("SWEEP_K", 16, None), ("SWEEP_K_SMALL", 2, None), ("SWEEP_K_SMALL_BELOW", 256, None),
        # drive ATTACH validation (design.md B-008, A-09): LBA_SHIFT 9..16, MAX_BLOCKS 1..65,536
        ("LBA_SHIFT_MIN", 9, None), ("LBA_SHIFT_MAX", 16, None), ("MAX_BLOCKS_MAX", 65536, None),
        # intake limits (D-036, D-037): DSM ranges, contiguous transfer 2^21 B (one 4 KiB page list of 512 entries)
        ("DSM_RANGES_MAX", 256, None), ("XFER_MAX_LOG2", 21, None)]),
    ("WIN", 0, [  # IAU window (drive addresses), fixed layout sized for the goal build
        ("QUEUES", 128, "IAU2_WIN_QUEUES"), ("SLOTS", 32768, "IAU2_WIN_SLOTS"),
        ("SQ_ESZ_LOG2", 6, None), ("CQ_ESZ_LOG2", 4, None), ("PAGE_LOG2", 12, None), ("LENT_LOG2", 3, None),
        ("POS_LOG2", 9, None), ("QIDX_W", 7, None), ("QOFF_W", 16, None), ("LOFF_W", 24, None)]),
    ("WR", 2, [("NONE", 0, "IAU2_WR_NONE"), ("SQ", 1, "IAU2_WR_SQ"), ("CQ", 2, "IAU2_WR_CQ"),
               ("LIST", 3, "IAU2_WR_LIST")]),
    ("GATE", 2, [("NEW", 0, None), ("RUN", 1, None), ("DOWN", 2, None), ("FRESH", 3, None)]),  # design.md section 3
    ("UP", 2, [("NO", 0, None), ("ON", 1, None), ("REQ", 2, None)]),  # drive up state (DATT.UP): 0 not up, 1 up, 2 requeue-only up
    ("RQK", 2, [("SLOT", 0, None), ("RESET", 1, None), ("UP", 2, None)]),  # requeue entry kinds
    ("CL", 3, [("FIN", 0, None), ("INT", 1, None), ("CTL", 2, None), ("SWP", 3, None), ("PLR", 4, None)]),  # SUP
    ("PSDT", 2, [("PRP", 0, "SPDK_NVME_PSDT_PRP"), ("SGL_MPTR_CONTIG", 1, "SPDK_NVME_PSDT_SGL_MPTR_CONTIG")]),
    ("SGLT", 4, [("DATA_BLOCK", 0, "SPDK_NVME_SGL_TYPE_DATA_BLOCK"),
                 ("LAST_SEGMENT", 3, "SPDK_NVME_SGL_TYPE_LAST_SEGMENT")]),
    ("NVM_OPC", 8, [  # NVMe I/O opcodes the responder builds (B-086)
        ("FLUSH", 0x00, "SPDK_NVME_OPC_FLUSH"), ("WRITE", 0x01, "SPDK_NVME_OPC_WRITE"),
        ("READ", 0x02, "SPDK_NVME_OPC_READ"), ("COMPARE", 0x05, "SPDK_NVME_OPC_COMPARE"),
        ("WRITE_ZEROES", 0x08, "SPDK_NVME_OPC_WRITE_ZEROES"), ("DSM", 0x09, "SPDK_NVME_OPC_DATASET_MANAGEMENT"),
        ("VERIFY", 0x0C, "SPDK_NVME_OPC_VERIFY")]),
    ("IOF", 32, [("FUA", 0x40000000, "SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS"),  # cdw12 flags (descriptor FUA, LR)
                 ("LR", 0x80000000, "SPDK_NVME_IO_FLAGS_LIMITED_RETRY")]),
    ("DSMA", 32, [("IDR", 0x1, "SPDK_NVME_DSM_ATTR_INTEGRAL_READ"), ("IDW", 0x2, "SPDK_NVME_DSM_ATTR_INTEGRAL_WRITE"),
                  ("AD", 0x4, "SPDK_NVME_DSM_ATTR_DEALLOCATE")]),  # DSM cdw11 attributes (D-036: slba low bits)
    ("", 0, [  # responder data pointers (B-088..B-090): PRP memory page 4 KiB (CC.MPS 0), DSM range and SGL entry size
        ("PRP_PAGE_LOG2", 12, None), ("DSM_RANGE_BYTES", 16, "sizeof(struct spdk_nvme_dsm_range)"),
        ("SGL_DESC_BYTES", 16, "sizeof(struct spdk_nvme_sgl_descriptor)")]),
    ("", 32, [("EXC_SLOT_NONE", 0xFFFFFFFF, "IAU2_NONE")]),  # exception slot of an intake rejection
    ("", 16, [("NONE_SET", 0xFFFF, None)]),  # control entry n: no fresh set
    ("CE_N_DD", 0, [("ATT_LSB", 0, None)]),  # DRIVE_DOWN control entry: bit of n = drive attached at intake (A-21)
    ("XS", 0, [  # iau2_ctl control engine states (xs_q), also read by the tile tb (Env::probe ct_xs)
        ("IDLE", 0, None), ("CRD", 1, None), ("RD", 2, None), ("LD", 3, None), ("OP", 4, None), ("ANS", 5, None),
        ("RST", 6, None), ("MK", 7, None), ("MRD", 8, None), ("WK", 9, None), ("UP", 10, None), ("DET", 11, None)]),
]

# Status words: (name = SC entry, DNR); STATUS(sc, dnr) = sc << 1 | dnr << 15 (vfio_user_iau2_core.c IAU2_STATUS)
STATUS = [("INVALID_OPCODE", 1), ("INVALID_FIELD", 1), ("INVALID_NAMESPACE_OR_FORMAT", 1),
          ("NAMESPACE_NOT_READY", 0), ("COMMAND_SEQUENCE_ERROR", 1), ("ABORTED_BY_REQUEST", 1)]

# Bit layouts: (name, bits, C type or None, [(field, lsb, width, pair)]). pair: a C member of the type
# (offsetof/sizeof), "bf:<member>" a C bitfield (checked by setting it), "mask:<symbol>" a C mask, None RTL only.
# A field that holds other fields (W0, PRP2, CQE STATUS) is a container; only non-containers must not overlap.
LAYOUTS = [
    ("DESC", 256, "struct iau2_desc", [
        ("W0", 0, 64, "w0"),
        ("OP", 0, 8, None), ("FLAGS", 8, 8, None), ("DRIVE", 16, 7, None), ("COUNT", 24, 16, None),
        ("CB_IDX", 40, 8, None), ("NENT", 48, 16, None),
        ("LBA", 64, 64, "lba"), ("BUF", 128, 64, "buf"), ("CB_ARG", 192, 64, "cb_arg")]),
    ("REC", 128, "struct iau2_rec", [
        ("CB_ARG", 0, 64, "cb_arg"), ("CDW0", 64, 32, "cdw0"), ("STATUS", 96, 16, "status"),
        ("CB_IDX", 112, 8, "cb_idx"), ("FLAGS", 120, 8, "flags")]),
    ("EXC", 128, "struct iau2_exc", [
        ("SLOT", 0, 32, "slot"), ("KIND", 32, 8, "kind"), ("DRIVE", 40, 8, "drive"), ("NOTICES", 48, 8, "notices"),
        ("HALF", 56, 8, "half"), ("LINE", 64, 32, "line"), ("TIMEOUTS", 96, 8, "timeouts")]),
    ("CMD", 167, None, [  # command memory word (intake writes, responder reads); FLAGS = descriptor flags [2:0]
        ("OP", 0, 4, None), ("FLAGS", 4, 3, None), ("SLBA", 7, 64, None), ("BUF", 71, 64, None),
        ("NLB", 135, 16, None), ("NENT", 151, 16, None)]),
    ("ST", 8, None, [  # state byte of the state word, the C model's IAU2_RS_* positions
        ("TICK", 0, 2, "mask:IAU2_RS_TICK"), ("PARKED", 2, 1, "mask:IAU2_RS_PARKED"),
        ("POOL", 3, 1, "mask:IAU2_RS_POOL"), ("NOTICE", 4, 1, "mask:IAU2_RS_NOTICE"),
        ("OUT", 5, 1, "mask:IAU2_RS_OUT"), ("CB", 6, 1, "mask:IAU2_RS_CB"), ("WAIT", 7, 1, "mask:IAU2_RS_WAIT")]),
    # state word above its drive field (design.md 1.3): STW = ST_BITS + DW + STX_BITS, field lsb = ST_BITS + DW + LSB
    ("STX", 25, None, [("PEND", 0, 1, None), ("NOTICED", 1, 8, None), ("NOTICES", 9, 8, None),
                       ("TIMEOUTS", 17, 8, None)]),
    # return memory word below its core field (design.md 1.3): RETW = RET_BITS + CW, core at RET_BITS
    ("RET", 72, None, [("CB_ARG", 0, 64, None), ("CB_IDX", 64, 8, None)]),
    ("CQE", 128, "struct spdk_nvme_cpl", [  # dq_wdata and cw_cqe
        ("CDW0", 0, 32, "cdw0"), ("SQHD", 64, 16, "sqhd"), ("SQID", 80, 16, "sqid"), ("CID", 96, 16, "cid"),
        ("STATUS", 112, 16, "status_raw"), ("P", 112, 1, "bf:status.p"), ("SC", 113, 8, "bf:status.sc"),
        ("SCT", 121, 3, "bf:status.sct")]),
    ("NVC", 512, "struct spdk_nvme_cmd", [  # NVMe command
        ("OPC", 0, 8, "bf:opc"), ("FUSE", 8, 2, "bf:fuse"), ("PSDT", 14, 2, "bf:psdt"), ("CID", 16, 16, "cid"),
        ("NSID", 32, 32, "nsid"), ("PRP1", 192, 64, "dptr.prp.prp1"), ("PRP2", 256, 64, "dptr.prp.prp2"),
        ("SGL_LEN", 256, 32, "dptr.sgl1.unkeyed.length"), ("SGL_SUBTYPE", 312, 4, "bf:dptr.sgl1.unkeyed.subtype"),
        ("SGL_TYPE", 316, 4, "bf:dptr.sgl1.unkeyed.type"),
        ("CDW10", 320, 32, "cdw10"), ("CDW11", 352, 32, "cdw11"), ("CDW12", 384, 32, "cdw12"),
        ("CDW13", 416, 32, "cdw13"), ("CDW14", 448, 32, "cdw14"), ("CDW15", 480, 32, "cdw15")]),
    ("DCFG", 64, None, [("LBA_SHIFT", 0, 5, None), ("QUEUES", 8, 2, None)]),  # REG_DRV_CFG word
    ("DMAXB", 64, None, [("MAX_BLOCKS", 0, 17, None)]),  # REG_DRV_MAX_BLOCKS word
    ("DATT", 64, None, [("ATTACHED", 0, 1, None), ("UP", 8, 2, None), ("GATE", 16, 2, None)]),  # REG_DRV_ATTACH read
    ("CTRL", 64, None, [("CLEAR", 0, 1, None), ("SHUT", 1, 1, None)]),  # REG_CTRL (write CLEAR, read SHUT)
    ("RGL", 64, None, [("DESC_LINES", 0, 32, None), ("REC_LINES", 32, 32, None)]),  # REG_DESC_LINES word
    ("WD", 26, None, [("REGION", 0, 2, None), ("INDEX", 2, 15, None), ("ENTRY", 17, 9, None)]),  # iau2_win_decode
    # control entry (intake -> ctl, design.md 1.3) below its core field: CEW = CE_BITS + CW, core at CE_BITS;
    # OP = descriptor op - 0x80
    ("CE", 122, None, [("OP", 0, 3, None), ("DRIVE", 3, 7, None), ("CB_IDX", 10, 8, None), ("ARG", 18, 64, None),
                       ("N", 82, 16, None), ("STATUS", 98, 16, None), ("EP", 114, 8, None)]),
    # requeue entry (ctl -> intake) below drive and slot: RQW = RQ_BITS + DW + SW, drive at RQ_BITS, slot above it
    ("RQ", 26, None, [("KIND", 0, 2, None), ("GEN", 2, 8, None), ("SET", 10, 16, None)]),
]


def const(name):
    for p, _, es in CONSTS:
        for n, v, _ in es:
            if (p + "_" + n if p else n) == name:
                return v
    raise KeyError(name)


WIN_SQ = 1 << 56
WIN_CQ = WIN_SQ + const("WIN_QUEUES") * const("POS") * (1 << const("WIN_SQ_ESZ_LOG2"))
WIN_LIST = WIN_CQ + const("WIN_QUEUES") * const("POS") * (1 << const("WIN_CQ_ESZ_LOG2"))
WIN_END = WIN_LIST + const("WIN_SLOTS") * (1 << const("WIN_PAGE_LOG2"))
CONSTS.append(("WIN", 64, [("SQ", WIN_SQ, "IAU2_WIN_SQ"), ("CQ", WIN_CQ, "IAU2_WIN_CQ"),
                           ("LIST", WIN_LIST, "IAU2_WIN_LIST"), ("END", WIN_END, "IAU2_WIN_END")]))


def check_fields(lname, bits, fields):
    # strictly inside: a union (PRP2 holding SGL_LEN) is a container; two fields at the same bits are an error
    inside = lambda a, b: (a[1], a[2]) != (b[1], b[2]) and b[1] <= a[1] and a[1] + a[2] <= b[1] + b[2]
    leaves = [f for f in fields if not any(inside(g, f) for g in fields)]
    used = {}
    for f in fields:
        assert f[2] > 0 and f[1] + f[2] <= bits, "%s.%s outside %d bits" % (lname, f[0], bits)
    for f in leaves:
        for b in range(f[1], f[1] + f[2]):
            assert b not in used, "%s.%s overlaps %s at bit %d" % (lname, f[0], used[b], b)
            used[b] = f[0]


def validate():
    names = [p + "_" + n if p else n for p, _, es in CONSTS for n, _, _ in es]
    names += ["STATUS_" + n for n, _ in STATUS]
    for ln, bits, _, fs in LAYOUTS:
        check_fields(ln, bits, fs)
        names += [ln + "_BITS"] + [ln + "_" + f[0] + s for f in fs for s in ("_LSB", "_W")]
    dup = {n for n in names if names.count(n) > 1}
    assert not dup, "duplicate names %s" % sorted(dup)
    for p, w, es in CONSTS:
        for n, v, _ in es:
            assert 0 <= v < (1 << w if w else 1 << 31), "%s_%s = %#x does not fit %d bits" % (p, n, v, w)
    # register regions hold the goal build: 32 cores x 64, 64 drives x 32, 128 queues x 32, below the tile words
    assert const("CORES_MAX") * const("REG_STRIDE") <= const("REG_DRV_BASE")
    assert const("REG_DRV_BASE") + const("DRIVES_MAX") * const("REG_DRV_STRIDE") <= const("REG_Q_BASE")
    assert const("REG_Q_BASE") + const("QUEUES_MAX") * const("REG_Q_STRIDE") <= const("REG_TILE_BASE")
    assert const("REG_CTRL") < const("REG_CNT_BASE")
    assert 1 << const("WIN_POS_LOG2") == const("POS") and 1 << const("WIN_QIDX_W") == const("WIN_QUEUES")
    wd = {f[0]: f for f in next(l for l in LAYOUTS if l[0] == "WD")[3]}
    assert 1 << wd["INDEX"][2] == const("WIN_SLOTS") and wd["ENTRY"][2] == const("WIN_POS_LOG2")
    assert const("WIN_PAGE_LOG2") - const("WIN_LENT_LOG2") == wd["ENTRY"][2]
    assert const("WIN_QOFF_W") == const("WIN_QIDX_W") + const("WIN_POS_LOG2")
    assert const("WIN_LOFF_W") == wd["INDEX"][2] + wd["ENTRY"][2]
    assert WIN_SQ % (1 << const("WIN_SQ_ESZ_LOG2")) == 0 and WIN_CQ % (1 << const("WIN_CQ_ESZ_LOG2")) == 0
    assert WIN_LIST % (1 << const("WIN_LENT_LOG2")) == 0
    # cpl copies the state word's notice counts into an exception unchanged (saturating at the field maximum, B-098)
    f = {(l[0], x[0]): x for l in LAYOUTS for x in l[3]}
    assert f[("STX", "NOTICES")][2] == f[("EXC", "NOTICES")][2] and f[("STX", "TIMEOUTS")][2] == f[("EXC", "TIMEOUTS")][2]


def abi_pairs():
    """(RTL C name, C symbol) of every paired constant except the ops (op_pairs) and status words."""
    return [("RTL_" + (p + "_" + n if p else n), a) for p, _, es in CONSTS if p != "OP" for n, _, a in es if a]


def op_pairs():
    return [("RTL_OP_" + n, a) for p, _, es in CONSTS if p == "OP" for n, _, a in es if a]


def field_pairs():
    """(RTL offset name, RTL field prefix, C type, member) of every field paired with a C struct member."""
    return [("RTL_%s_OFF_%s" % (ln, f), "RTL_%s_%s" % (ln, f), t, m) for ln, _, t, fs in LAYOUTS
            for f, _, _, m in fs if m and ":" not in m]


def status_word(sc, dnr):
    return sc << 1 | dnr << 15


HEAD = "Generated by rtl/iau/layout/iau2_layout.py --gen from its tables; do not edit."


def vval(w, v):
    return "%d'h%0*X" % (w, (w + 3) // 4, v)


def render_vh():
    o = ["// " + HEAD,
         "// Included inside each module body (localparams and functions are module scoped): no include guard, since a",
         "// guard would hide it from the second module of one compilation unit, and no `default_nettype, which may not",
         "// appear inside a module (the including file carries it).", ""]
    for p, w, es in CONSTS:
        for n, v, _ in es:
            nm = "IAU2_" + (p + "_" + n if p else n)
            o.append("localparam integer %s = %d;" % (nm, v) if w == 0 else
                     "localparam [%d:0] %s = %s;" % (w - 1, nm, vval(w, v)))
    for n, dnr in STATUS:
        o.append("localparam [15:0] IAU2_STATUS_%s = %s;" % (n, vval(16, status_word(const("SC_" + n), dnr))))
    for ln, bits, _, fs in LAYOUTS:
        o.append("localparam integer IAU2_%s_BITS = %d;" % (ln, bits))
        for f, lsb, w, _ in fs:
            o.append("localparam integer IAU2_%s_%s_LSB = %d;" % (ln, f, lsb))
            o.append("localparam integer IAU2_%s_%s_W = %d;" % (ln, f, w))
    o += ["",
          "// NVMe status field of a generic command status: sc << 1 | dnr << 15, phase bit clear",
          "function [15:0] iau2_status;",
          "    input [7:0] sc;",
          "    input       dnr;",
          "    iau2_status = {dnr, 6'd0, sc, 1'b0};",
          "endfunction",
          "",
          "// Sweep reserved share of a build (design.md 0, 5.4): SWEEP_K_SMALL below SWEEP_K_SMALL_BELOW slots, else SWEEP_K",
          "function integer iau2_sweep_k;",
          "    input integer slots;",
          "    iau2_sweep_k = (slots < IAU2_SWEEP_K_SMALL_BELOW) ? IAU2_SWEEP_K_SMALL : IAU2_SWEEP_K;",
          "endfunction",
          "",
          "// Region of a drive address, as iau2_abi.h iau2_win_decode: {entry, index, region} (IAU2_WD_* fields); index =",
          "// queue or slot, entry = queue position or 8-byte list entry; all zero for IAU2_WR_NONE.",
          "function [IAU2_WD_BITS-1:0] iau2_win_decode;",
          "    input [63:0] addr;",
          "    reg   [IAU2_WIN_QOFF_W-1:0] qs, qc;  // offset in SQ / CQ entries: {queue, position}",
          "    reg   [IAU2_WIN_LOFF_W-1:0] l;       // offset in 8-byte list entries: {slot, entry}",
          "    begin",
          "        // the bases are multiples of the entry sizes, so the low bits of each offset need only the low bits",
          "        qs = addr[IAU2_WIN_SQ_ESZ_LOG2 +: IAU2_WIN_QOFF_W] - IAU2_WIN_SQ[IAU2_WIN_SQ_ESZ_LOG2 +: IAU2_WIN_QOFF_W];",
          "        qc = addr[IAU2_WIN_CQ_ESZ_LOG2 +: IAU2_WIN_QOFF_W] - IAU2_WIN_CQ[IAU2_WIN_CQ_ESZ_LOG2 +: IAU2_WIN_QOFF_W];",
          "        l  = addr[IAU2_WIN_LENT_LOG2 +: IAU2_WIN_LOFF_W] - IAU2_WIN_LIST[IAU2_WIN_LENT_LOG2 +: IAU2_WIN_LOFF_W];",
          "        if (addr >= IAU2_WIN_SQ && addr < IAU2_WIN_CQ)",
          "            iau2_win_decode = {qs[IAU2_WD_ENTRY_W-1:0], {(IAU2_WD_INDEX_W - IAU2_WIN_QIDX_W){1'b0}},",
          "                               qs[IAU2_WIN_QOFF_W-1:IAU2_WD_ENTRY_W], IAU2_WR_SQ};",
          "        else if (addr >= IAU2_WIN_CQ && addr < IAU2_WIN_LIST)",
          "            iau2_win_decode = {qc[IAU2_WD_ENTRY_W-1:0], {(IAU2_WD_INDEX_W - IAU2_WIN_QIDX_W){1'b0}},",
          "                               qc[IAU2_WIN_QOFF_W-1:IAU2_WD_ENTRY_W], IAU2_WR_CQ};",
          "        else if (addr >= IAU2_WIN_LIST && addr < IAU2_WIN_END)",
          "            iau2_win_decode = {l[IAU2_WD_ENTRY_W-1:0], l[IAU2_WIN_LOFF_W-1:IAU2_WD_ENTRY_W], IAU2_WR_LIST};",
          "        else",
          "            iau2_win_decode = {IAU2_WD_BITS{1'b0}};",
          "    end",
          "endfunction", ""]
    return "\n".join(o)


def cval(v):
    return "%d" % v if v < 1 << 31 else "0x%Xu" % v if v < 1 << 32 else "0x%Xull" % v


def xlist(name, rows):
    return ["#define %s(X) \\" % name] + ["\tX(%s) \\" % ", ".join(r) for r in rows] + ["\t/* end */", ""]


def render_h():
    o = ["/* " + HEAD + " */", "#ifndef IAU2_LAYOUT_GEN_H", "#define IAU2_LAYOUT_GEN_H", ""]
    for p, _, es in CONSTS:
        for n, v, _ in es:
            o.append("#define RTL_%s %s" % (p + "_" + n if p else n, cval(v)))
    for n, dnr in STATUS:
        o.append("#define RTL_STATUS_%s %s" % (n, cval(status_word(const("SC_" + n), dnr))))
    for ln, bits, _, fs in LAYOUTS:
        o.append("#define RTL_%s_BITS %d" % (ln, bits))
        for f, lsb, w, m in fs:
            o.append("#define RTL_%s_%s_LSB %d" % (ln, f, lsb))
            o.append("#define RTL_%s_%s_W %d" % (ln, f, w))
            if m and ":" not in m:
                o.append("#define RTL_%s_OFF_%s %d" % (ln, f, lsb // 8))
            elif m and m.startswith("mask:"):
                o.append("#define RTL_%s_%s_MASK 0x%X" % (ln, f, ((1 << w) - 1) << lsb))
    o.append("")
    o += xlist("RTL_ABI_PAIRS", abi_pairs() + [("RTL_%s_%s_MASK" % (ln, f), m[5:]) for ln, _, _, fs in LAYOUTS
                                                for f, _, _, m in fs if m and m.startswith("mask:")])
    o += xlist("RTL_OP_PAIRS", op_pairs())
    sc = {n: a for p, _, es in CONSTS if p == "SC" for n, _, a in es}
    o += xlist("RTL_STATUS_PAIRS", [("RTL_STATUS_" + n, sc[n], str(d)) for n, d in STATUS])
    o += xlist("RTL_FIELD_PAIRS", field_pairs())
    o += xlist("RTL_BIT_PAIRS", [("RTL_%s_%s" % (ln, f), t, m[3:]) for ln, _, t, fs in LAYOUTS
                                 for f, _, _, m in fs if m and m.startswith("bf:")])
    o += ["#endif", ""]
    return "\n".join(o)


def outputs(rtl):
    return [(os.path.join(rtl, "src", "iau2_defs.vh"), render_vh()),
            (os.path.join(rtl, "layout", "iau2_layout_gen.h"), render_h())]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--gen", action="store_true")
    g.add_argument("--check", action="store_true")
    ap.add_argument("--rtl", default=os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
    a = ap.parse_args()
    validate()
    if a.gen:
        for path, text in outputs(a.rtl):
            with open(path, "w") as f:
                f.write(text)
            print("wrote", path)
        return 0
    bad = 0
    for path, text in outputs(a.rtl):
        old = open(path).read() if os.path.exists(path) else ""
        if old != text:
            bad += 1
            sys.stdout.writelines(list(difflib.unified_diff(old.splitlines(True), text.splitlines(True),
                                                            path, "regenerated", n=1))[:40])
    print("LAYOUT CHECK %s (%d of 2 headers differ)" % ("FAIL" if bad else "PASS", bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
