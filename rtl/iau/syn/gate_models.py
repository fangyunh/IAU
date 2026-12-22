#!/usr/bin/env python3 -I
"""Gate replay helpers (plan Task 26).
  gate_models.py cells OUT.v NETLIST LIBDIR   zero-delay Verilog models of the ASAP7 cells NETLIST uses, written from the
      liberty `function` strings of LIBDIR/*.lib (the vendor .v of SIMPLE and INVBUF are not in .build/asap7). Idea from the
      archive (strip specify, hand-written DFF): flops are written here (QN = ~D at posedge CLK, power-up value GATE_FF_INIT,
      default 1'bx: a 4-state replay), combinational cells are continuous assigns, so X pessimism is the Verilog operators'.
  gate_models.py ports PORTS OUTDIR NETLIST   PORTS (tile_tb --dump) -> OUTDIR/ports.hex (one packed word per cycle, {in,out}, ncyc,
      widths from the netlist's port declarations) and OUTDIR/tb_gate_ports.vh (the declarations, the dut instance, the
      unpack and compare statements). PORTS must end with the recorder's footer "# end <cycles>" (else it is truncated),
      NETLIST must be flat (one module) with [N:0] port ranges, and the cycles must fit NMAX."""
import glob
import re
import sys


def used_cells(net):
    return sorted(set(re.findall(r'\b([A-Za-z0-9]+_ASAP7_75t_R)\b', open(net).read())))


def lib_cell(txt, name):
    m = re.search(r'\bcell\s*\(\s*%s\s*\)\s*\{' % re.escape(name), txt)
    if not m:
        return None
    i, d = m.end(), 1
    while d:
        c = txt[i]
        d += (c == '{') - (c == '}')
        i += 1
    return txt[m.end():i]


def conv(fn):
    return fn.replace('!', '~').replace('*', '&').replace('+', '|')


def cells(out, net, libdir):
    libs = [open(f).read() for f in sorted(glob.glob(libdir + '/*.lib'))]
    res = ['`timescale 1ns/1ps', '`ifndef GATE_FF_INIT\n`define GATE_FF_INIT 1\'bx\n`endif']
    for n in used_cells(net):
        if n.startswith('DFFHQN'):
            res.append('module %s (QN, D, CLK);\n output QN; input D, CLK;\n reg q = `GATE_FF_INIT;\n'
                       ' always @(posedge CLK) q <= ~D;\n assign QN = q;\nendmodule' % n)
            continue
        body = next((lc for lc in (lib_cell(t, n) for t in libs) if lc), None)
        if body is None:
            sys.exit('gate_models: cell %s not in %s' % (n, libdir))
        ins, outs = [], []
        for pm in re.finditer(r'\bpin\s*\(\s*(\w+)\s*\)\s*\{', body):
            blk = body[pm.end():pm.end() + 400]
            if re.search(r'direction\s*:\s*"?output', blk):
                f = re.search(r'\bfunction\s*:\s*"([^"]*)"', body[pm.end():pm.end() + 3000])
                outs.append((pm.group(1), f.group(1)))
            elif re.search(r'direction\s*:\s*"?input', blk):
                ins.append(pm.group(1))
        res.append('module %s (%s);\n input %s;\n output %s;\n%s\nendmodule' % (
            n, ', '.join([o for o, _ in outs] + ins), ', '.join(ins), ', '.join(o for o, _ in outs),
            '\n'.join(' assign %s = %s;' % (o, conv(f)) for o, f in outs)))
    open(out, 'w').write('\n'.join(res) + '\n')
    print('gate_models: %d cells -> %s' % (len(used_cells(net)), out))


# payload output -> its valid (compared only while the recorded valid is 1)
VALID = {'rg_rdata': 'rg_rvalid', 'mr_line': 'mr_valid', 'mr_tag': 'mr_valid', 'mw_line': 'mw_valid', 'mw_data': 'mw_valid',
         'mw_be': 'mw_valid', 'dp_data': 'dp_valid', 'dp_tag': 'dp_valid', 'dp_last': 'dp_valid', 'dp_err': 'dp_valid',
         'db_addr': 'db_valid', 'db_data': 'db_valid'}


NMAX = 32768  # player memory depth (cycles)


def ports(pf, outdir, net):
    txt = open(net).read()
    mods = re.findall(r'^module\s+(\w+)', txt, re.M)
    assert len(mods) == 1, 'netlist %s has %d modules, the replay needs a flat one' % (net, len(mods))
    top = mods[0]
    w, d = {}, {}
    for m in re.finditer(r'^\s*(input|output)\s*(?:\[(\d+):(\d+)\])?\s*(\w+);', txt, re.M):
        assert m.group(3) in (None, '0'), 'port %s range [%s:%s] is not [N:0]' % (m.group(4), m.group(2), m.group(3))
        w[m.group(4)] = int(m.group(2)) + 1 if m.group(2) else 1
        d[m.group(4)] = m.group(1)
    lines = open(pf).read().split('\n')
    ins, outs = lines[0].split()[2:], lines[1].split()[2:]
    for n in ins + outs:
        assert n in w, 'port %s not in netlist' % n
    for n in w:
        assert n == 'clk' or n in ins or n in outs, 'netlist port %s not recorded' % n
    wi, wo = sum(w[n] for n in ins), sum(w[n] for n in outs)
    digits = (wi + wo + 3) // 4
    body = [ln for ln in lines[2:] if ln]
    assert body and body[-1] == '# end %d' % (len(body) - 1), 'ports file %s: no "# end %d" footer (truncated?)' % (pf, len(body) - 1)
    assert len(body) - 1 <= NMAX, 'ports file %s: %d cycles, the player holds %d' % (pf, len(body) - 1, NMAX)
    cyc = 0
    assert ins[0] == 'rst_n'
    with open(outdir + '/ports.hex', 'w') as fo:
        for ln in body[:-1]:
            a, b = ln.split('|')
            fa, fb = a.split(), b.split()
            assert len(fa) == len(ins) and len(fb) == len(outs)
            v = 0
            for n, x in zip(ins + outs, fa + fb):
                v = (v << w[n]) | int(x, 16)
                assert int(x, 16) >> w[n] == 0, (n, x)
            fo.write('%0*x\n' % (digits, v))
            cyc += 1
    v = ['localparam NMAX = %d, WI = %d, WO = %d;' % (NMAX, wi, wo)]  # cycles come from +ncyc: one compiled model serves every run
    v.append('reg [WI+WO-1:0] pm [0:NMAX-1];')
    for n in ins:
        v.append('reg %s%s;' % ('[%d:0] ' % (w[n] - 1) if w[n] > 1 else '', n))
    for n in outs:
        v.append('wire %s o_%s;' % ('[%d:0]' % (w[n] - 1) if w[n] > 1 else '', n))
        v.append('wire %s e_%s;' % ('[%d:0]' % (w[n] - 1) if w[n] > 1 else '', n))
    v.append('wire [WO-1:0] o_all = {%s};' % ', '.join('o_' + n for n in outs))
    v.append('wire [WO-1:0] e_all = pm[cyc][WO-1:0];')
    v.append('assign {%s} = e_all;' % ', '.join('e_' + n for n in outs))
    v.append('task drive; begin {%s} = pm[cyc][WI+WO-1:WO]; end endtask' % ', '.join(ins))  # procedural read: a wire would lag a delta
    v.append('%s dut (.clk(clk)%s);' % (top, ''.join(', .%s(%s%s)' % (n, 'o_' if d[n] == 'output' else '', n) for n in ins + outs)))
    v.append('task cmp; begin')
    for n in outs:
        q = VALID.get(n)
        if q:  # payload: a valid/ready contract leaves it free while invalid; an X there is only counted
            v.append("  if (e_%s !== 1'b1) begin if (^o_%s === 1'bx) xinv = xinv + 1; end else" % (q, n))
        v.append('  if (o_%s !== e_%s) begin nbad = nbad + 1; if (nbad <= 10) $display("MISMATCH cycle=%%0d %s gate=%%h rtl=%%h", cyc, o_%s, e_%s);'
                 ' if (^o_%s === 1\'bx) xs = xs + 1; end' % (n, n, n, n, n, n))
    v.append('end endtask')
    open(outdir + '/ncyc', 'w').write('%d\n' % cyc)
    open(outdir + '/tb_gate_ports.vh', 'w').write('\n'.join(v) + '\n')
    print('gate_models: %d cycles, %d in bits, %d out bits' % (cyc, wi, wo))


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == 'cells':
        cells(*sys.argv[2:])
    elif len(sys.argv) == 5 and sys.argv[1] == 'ports':
        ports(*sys.argv[2:])
    else:
        sys.exit(__doc__)
