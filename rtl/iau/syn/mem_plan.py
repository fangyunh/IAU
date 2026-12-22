#!/usr/bin/env python3
"""IAU2 bank planner (plan Task 4).

For each SRAM of design.md 4.1 it picks the ASAP7 bank (one type per memory, uniform tiling) with the least total
macro area; memories below 256 words get the generic register array (BANK_D = 0, small build only). The flop
storage of design.md 4.2 is counted for HW-4 (bits only; its area comes from synthesis).

Usage: mem_plan.py --build must|goal|small --banks bank_table.csv --out DIR [--vh PATH]
Writes DIR/plan_<build>.csv (memory, bank, rows, columns, macros, area_um2, bits) and PATH (default
rtl/iau/src/iau2_sram_banks.vh, always from all three builds). Prints one MEM_PLAN line; exits 1 when the
build's memory exceeds HW-4 (2 MB = 2e6 bytes).
"""
import argparse
import csv
import math
import os
import sys

# plan section 5; CTL_N, APP_N, RQB_N, CPLIN_N from design.md section 0
BUILDS = {
    'must': dict(SLOTS=16384, NQ=64, QPD=2, CORES=16, POS=512, PT_N=16, CTL_N=4, APP_N=4, RQB_N=16, CPLIN_N=4),
    'goal': dict(SLOTS=32768, NQ=128, QPD=2, CORES=32, POS=512, PT_N=16, CTL_N=4, APP_N=4, RQB_N=16, CPLIN_N=4),
    'small': dict(SLOTS=4, NQ=2, QPD=2, CORES=2, POS=4, PT_N=1, CTL_N=2, APP_N=2, RQB_N=2, CPLIN_N=4),
}
HW4_BYTES = 2_000_000
VH_DEFAULT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'iau2_sram_banks.vh')


def clog2(n):
    return max(1, (n - 1).bit_length())


def widths(p):
    return clog2(p['SLOTS']), clog2(p['CORES']), clog2(p['NQ'] // p['QPD']), clog2(p['NQ'])


def srams(p):
    """design.md 4.1: (name, depth, width)."""
    sw, cw, dw, _ = widths(p)
    return [('CMD', p['SLOTS'], 167), ('RET', p['SLOTS'], 72 + cw), ('ST', p['SLOTS'], 33 + dw),
            ('ORDER', p['NQ'] * p['POS'], sw), ('FL', p['SLOTS'], sw + 8), ('CANCEL', p['QPD'] * p['POS'], sw)]


def flops(p):
    """design.md 4.2: (name, bits)."""
    sw, cw, dw, qw = widths(p)
    c, q, d = p['CORES'], p['NQ'], p['NQ'] // p['QPD']
    pw, ca, n = clog2(p['POS']), clog2(p['QPD'] * p['POS']), p['CTL_N']
    kw = 4 if p['SLOTS'] >= 256 else 1                     # due count of the sweep share: log2(SWEEP_K), 1 for K = 2
    tick_sweep = 34 + 6 + sw + kw                          # tick count 32, tick 2, sweep flags 6, pointer, due count
    # ctl (T14, T15): tick and sweep; control queue pointers; CANCEL pointers, count, empty, full, read; engine
    # state 4, request, S1, S2, two squash flags, answer, dead form, answer status 2; op slot; ABORT count 16; counter
    # pulses 3; walk count SW + 1; mark-waiting drive, queue, position 16, load flag; ORDER read valid and address;
    # qr valid and drive; rw_reset / det_done pulse and core
    mqw = clog2(p['QPD']) if p['QPD'] > 1 else 1
    ctl = (tick_sweep + 2 * clog2(n) + clog2(n + 1) + 2 * ca + (ca + 1) + 3 + 4 + 9 + sw + 16 + 3 + (sw + 1)
           + (dw + mqw + 16 + 1) + (1 + qw + pw) + (1 + dw) + (1 + cw))
    return [('INUSE', p['SLOTS']), ('ROB', c * 4 * 512), ('STAGING', 4 * c * 128),
            ('PT', p['PT_N'] * (512 + 1 + sw) + 512), ('CTLQ', n * (122 + cw)), ('CTL', ctl),
            ('REQUEUE', p['APP_N'] * (26 + dw + sw)), ('RQB', p['RQB_N'] * 92),
            ('CPLIN', p['CPLIN_N'] * (qw + 1 + sw + 16 + pw + 32) + p['CPLIN_N']),
            ('QTABLE', q * (8 * 16 + 9 + 2 + 1)), ('QDB', q * 128), ('DRIVES', d * 110), ('CORES', c * 596),
            # T2 base 632 and slots prefetch 2 x (SW + 8), less the tick and sweep share now in CTL; recw write A
            # (58 + 512), write B (58 + 64), a, b, mv 3, det CORES, four core pointers, rr 2 (T13, A-18)
            ('TILE', 632 + 2 * (sw + 8) - tick_sweep + 697 + c + 4 * cw),
            # T16 tile top: face skids 2 x (width + valid) on rg, mr, mw, dq, dp, db; rgr (65) and mrr (519) registers;
            # mwh 2 per core (det_done wait for the mw skid); the registered reset
            ('FACE_SKIDS', sum(2 * w + 2 for w in (1 + 16 + 8 + 64, 58 + 5, 58 + 512 + 64, 1 + 64 + 13 + 7 + 8 + 128,
                                                  512 + 8 + 2, 64 + 32))),
            ('FACE_REGS', (1 + 64) + (1 + 5 + 512 + 1)), ('MWH', 2 * c), ('RST_Q', 1)]


def load_banks(path):
    with open(path, newline='') as f:
        return [dict(name=r['name'], words=int(r['words']), bits=int(r['bits']), area=float(r['area_um2']))
                for r in csv.DictReader(f)]


def pick(depth, width, banks):
    """Least-area uniform tiling; ties go to fewer macros, then the name."""
    if depth < 256:
        return dict(bank='generic', words=0, bits=0, rows=0, cols=0, macros=0, area=0.0)
    best = None
    for b in banks:
        rows, cols = math.ceil(depth / b['words']), math.ceil(width / b['bits'])
        key = (rows * cols * b['area'], rows * cols, b['name'])
        if best is None or key < best[0]:
            best = (key, dict(bank=b['name'], words=b['words'], bits=b['bits'], rows=rows, cols=cols,
                              macros=rows * cols, area=rows * cols * b['area']))
    return best[1]


def sram_plan(build, banks):
    return [dict(memory=n, depth=d, width=w, **pick(d, w, banks)) for n, d, w in srams(BUILDS[build])]


def vh_text(banks):
    plans = {b: sram_plan(b, banks) for b in BUILDS}
    used = sorted({(m['words'], m['bits'], m['bank']) for ms in plans.values() for m in ms if m['words']})
    out = ['// Generated by rtl/iau/syn/mem_plan.py from bank_table.csv; do not edit.',
           '// Included inside a module body, so no `default_nettype. Two parts:',
           '// - with IAU2_SRAM_BANK_CASE defined (iau2_sram_sp only): the generate case over the bank types the',
           '//   plans use, keyed BANK_D * 1000 + BANK_W, on the per-bank nets bsel, brd, bwr, baddr, bwd, bdo;',
           '// - otherwise: BANK_D and BANK_W of every SRAM per build (0, 0 = generic register array).',
           '`ifdef IAU2_SRAM_BANK_CASE',
           'case (BANK_D * 1000 + BANK_W)']
    for words, bits, name in used:
        out += ['    %d: begin : g_bank' % (words * 1000 + bits),
                '        %s u_bank (.clk(clk), .ADDRESS(baddr), .wd(bwd), .banksel(bsel), .read(brd), .write(bwr),' % name,
                '            .dataout(bdo));',
                '    end']
    out += ['    default: begin : g_bank',
            '        iau2_sram_sp_error_bank_type_not_planned u_bank ();  // elaboration fails: rerun mem_plan.py',
            '    end',
            'endcase',
            '`else']
    for b, ms in plans.items():
        for m in ms:
            for k in ('D', 'W'):
                out.append('localparam integer IAU2_BANK_%s_%s_%s = %d;' % (k, m['memory'], b.upper(),
                                                                          m['words' if k == 'D' else 'bits']))
    out += ['`endif', '']
    return '\n'.join(out)


def run(build, banks, out_dir, vh_path):
    p = BUILDS[build]
    rows = [dict(memory=m['memory'], bank=m['bank'], rows=m['rows'], columns=m['cols'], macros=m['macros'],
                 area_um2='%.2f' % m['area'] if m['macros'] else '', bits=m['depth'] * m['width'])
            for m in sram_plan(build, banks)]
    rows += [dict(memory=n, bank='flops', rows='', columns='', macros=0, area_um2='', bits=bits)
             for n, bits in flops(p)]
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'plan_%s.csv' % build), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['memory', 'bank', 'rows', 'columns', 'macros', 'area_um2', 'bits'])
        w.writeheader()
        w.writerows(rows)
    with open(vh_path, 'w') as f:
        f.write(vh_text(banks))
    sram_bits = sum(r['bits'] for r in rows if r['bank'] != 'flops')
    flop_bits = sum(r['bits'] for r in rows if r['bank'] == 'flops')
    total = (sram_bits + flop_bits) / 8
    return dict(macros=sum(r['macros'] for r in rows), macros_um2=sum(float(r['area_um2'] or 0) for r in rows),
                sram_bits=sram_bits, flop_bits=flop_bits, mib=total / 2**20, mb=total / 1e6,
                hw4=total <= HW4_BYTES)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--build', required=True, choices=sorted(BUILDS))
    ap.add_argument('--banks', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--vh', default=VH_DEFAULT)
    a = ap.parse_args()
    t = run(a.build, load_banks(a.banks), a.out, a.vh)
    print('MEM_PLAN %s macros=%d macros_um2=%.0f sram_bits=%d flop_bits=%d total_MiB=%.3f total_MB=%.3f HW4_2MB=%s'
          % (a.build, t['macros'], t['macros_um2'], t['sram_bits'], t['flop_bits'], t['mib'], t['mb'],
             'PASS' if t['hw4'] else 'FAIL'))
    return 0 if t['hw4'] else 1


if __name__ == '__main__':
    sys.exit(main())
