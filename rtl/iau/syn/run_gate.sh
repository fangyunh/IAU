#!/usr/bin/env bash
# Gate-level port replay (plan Task 26): run_gate.sh --tag <netlist tag> --ports FILE [--vcd-window A-B [--period PS]]
# Replays results/iau_rtl/syn/<tag>/netlist.v (zero-delay cell models from the liberty functions, SRAM bank .v models,
# 4-state, flops start X) against a tile_tb --dump recording. Work in results/iau_rtl/gate/<tag>/<run>/, run = ports file
# basename; VCD of cycles A-B at results/iau_rtl/gate/<tag>/<run>.vcd (scope tb/dut), its time axis rescaled to PS (default:
# the tag's numeric suffix; no suffix and no --period fails). One compiled model per tag (gate.vvp, about 17 min), rebuilt when
# the hash of its inputs (gate.key) changes; one run per tag at a time (gate.lock).
# Last line: GATE PASS|FAIL <run> ...; exit 0 only on GATE PASS.
set -euo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
usage() { echo "usage: $0 --tag <tag> --ports FILE [--vcd-window A-B [--period PS]]" >&2; exit 2; }
tag=""; ports=""; win=""; per=""
while [ $# -gt 0 ]; do
    [ $# -ge 2 ] || usage
    case $1 in --tag) tag=$2 ;; --ports) ports=$2 ;; --vcd-window) win=$2 ;; --period) per=$2 ;; *) usage ;; esac
    shift 2
done
[[ $tag =~ ^[A-Za-z0-9._-]+$ ]] && [ -f "$ports" ] || usage
[ -z "$win" ] || [[ $win =~ ^[0-9]+-[0-9]+$ ]] || usage
run=$(basename "$ports" .ports)
if [ -n "$win" ]; then
    [ -n "$per" ] || per=${tag##*_}
    [[ $per =~ ^[0-9]+$ ]] || { echo "GATE FAIL $run: --vcd-window needs --period (tag $tag has no numeric suffix)"; exit 1; }
fi
net=results/iau_rtl/syn/$tag/netlist.v
[ -f "$net" ] || { echo "GATE FAIL $run: no $net"; exit 1; }
g=results/iau_rtl/gate/$tag; w=$g/$run
mkdir -p "$w"
exec 9> "$g/gate.lock"
flock -n 9 || { echo "GATE FAIL $run: another run_gate.sh holds $g/gate.lock"; exit 1; }
python3 -I rtl/iau/syn/gate_models.py cells "$w/cells.v" "$net" .build/asap7/tt || { echo "GATE FAIL $run: cell models"; exit 1; }
python3 -I rtl/iau/syn/gate_models.py ports "$ports" "$w" "$net" || { echo "GATE FAIL $run: ports file $ports"; exit 1; }
srams=$(grep -oE 'srambank_[0-9]+x4x[0-9]+_6t122' "$net" | sort -u | sed 's#.*#.build/asap7/sram/v/&.v#')
vvp_f=$g/gate.vvp
key=$(sha256sum "$net" rtl/iau/tb/gate/tb_gate_player.v rtl/iau/syn/gate_models.py "$w/cells.v" "$w/tb_gate_ports.vh" $srams | awk '{print $1}' | sha256sum | cut -c1-64)
if [ ! -f "$vvp_f" ] || [ "$(cat "$g/gate.key" 2>/dev/null)" != "$key" ]; then
    rm -f "$g/gate.key"
    /usr/bin/time -v -o "$g/iverilog.time" iverilog -g2005 -I "$w" -s tb -o "$vvp_f.tmp" rtl/iau/tb/gate/tb_gate_player.v "$net" "$w/cells.v" $srams \
        2> "$g/iverilog.err" || { echo "GATE FAIL $run: iverilog (see $g/iverilog.err)"; exit 1; }
    mv "$vvp_f.tmp" "$vvp_f"
    echo "$key" > "$g/gate.key"
fi
args=(+hex="$w/ports.hex" +run="$run" +ncyc="$(cat "$w/ncyc")")
[ -z "$win" ] || args+=(+ws="${win%-*}" +we="${win#*-}" +vcd="$g/$run.vcd")
vvp "$vvp_f" "${args[@]}" > "$w/gate.log" 2>&1 || { echo "GATE FAIL $run: vvp crashed (see $w/gate.log)"; exit 1; }
# OpenSTA's VCD reader has no $dumpon / $dumpoff: the window starts as a $dumpvars block and the file ends before the final $dumpoff
# x block. The replay clock is 10 ns; the time axis is rescaled (1 fs units, exact) to the netlist's period so that report_power
# sees the clock the netlist was synthesized for. Exactly one "1ps" timescale line must be rewritten.
if [ -n "$win" ]; then
    awk -v per="$per" '/^\$dumpon/ {print "$dumpvars"; next} /^\$dumpoff/ {exit} /^\t1ps$/ {print "\t1fs"; ts++; next}
        /^#[0-9]+$/ {printf "#%d\n", substr($0, 2) * per / 10 + 0.5; next} {print} END {exit ts != 1}' "$g/$run.vcd" > "$g/$run.vcd.tmp" \
        || { echo "GATE FAIL $run: VCD rescale (not exactly one 1ps timescale line in $g/$run.vcd)"; exit 1; }
    mv "$g/$run.vcd.tmp" "$g/$run.vcd"
fi
grep -E 'MISMATCH|^GATE INFO' "$w/gate.log" | head -11 || true
res=$(grep -E '^GATE (PASS|FAIL) ' "$w/gate.log" | tail -1 || true)
echo "${res:-GATE FAIL $run: no result line (see $w/gate.log)}"
[[ $res == "GATE PASS "* ]] || exit 1
