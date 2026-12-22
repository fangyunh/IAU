#!/usr/bin/env bash
# Synthesis (plan section 8): run_syn.sh --top <m> --build must|goal|block --period <ps> --tag <tag> [--params "K=V ..."]
# Output results/iau_rtl/syn/<tag>/{netlist.v,area.rpt,yosys.log,syn.pass}; last line: SYN <tag> cells_um2= macros_um2= macros= flops= mem_cells=0
# Env IAU2_SYN_HIER=1: non-flat netlist (names only; APPLIED_PARAMS prints mode=hier, area.rpt is a flattened copy's stat)
set -euo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
usage() { echo "usage: [IAU2_SYN_HIER=1] $0 --top <m> --build must|goal|block --period <ps> --tag <tag> [--params \"K=V ...\"]" >&2; exit 2; }
top=""; build=""; period=""; tag=""; params=""
while [ $# -gt 0 ]; do
    [ $# -ge 2 ] || usage
    case $1 in
        --top) top=$2 ;; --build) build=$2 ;; --period) period=$2 ;; --tag) tag=$2 ;; --params) params=$2 ;;
        *) usage ;;
    esac
    shift 2
done
[ -n "$top" ] && [ -n "$period" ] && [ -n "$tag" ] || usage
[[ $tag =~ ^[A-Za-z0-9._-]+$ ]] || { echo "SYN FAIL: bad tag '$tag'" >&2; exit 2; }
ASAP7_DIR=${ASAP7_DIR:-.build/asap7}
case $build in   # plan section 5
    block) bparams="" ;;
    must) bparams="SLOTS=16384 NQ=64 QPD=2 CORES=16 POS=512 GUAR=256 DESC_LINES=256 REC_LINES=4096 FETCH_TILE=16 FETCH_CORE=4 PT_N=16" ;;
    goal) bparams="SLOTS=32768 NQ=128 QPD=2 CORES=32 POS=512 GUAR=256 DESC_LINES=256 REC_LINES=4096 FETCH_TILE=16 FETCH_CORE=4 PT_N=16" ;;
    *) usage ;;
esac
out=results/iau_rtl/syn/$tag
rm -rf "$out"; mkdir -p "$out"
ASAP7_DIR=$ASAP7_DIR TOP=$top BPARAMS="$bparams" PARAMS="$params" PERIOD_PS=$period TAG=$tag OUT=$out \
    yosys -q -l "$out/yosys.log" -c rtl/iau/syn/synth.tcl >/dev/null || { echo "SYN FAIL $tag (see $out/yosys.log)"; exit 1; }
# area.rpt: "<count> <area> <cell>" rows; macros are the srambank_ cells, flops the DFF* cells
# macro area: instance count x the lib area (stat prints 2 significant digits only)
macros=0
while read -r n b; do
    a=$(grep -m1 -oE 'area : [0-9.]+' "$ASAP7_DIR/sram/lib/$b.lib" | grep -oE '[0-9.]+')
    macros=$(awk -v m="$macros" -v n="$n" -v a="$a" 'BEGIN{printf "%.2f", m + n*a}')
done < <(awk '$3 ~ /^srambank_/ {print $1, $3}' "$out/area.rpt")
read -r cells _ nmac flops < <(awk '
    $3 ~ /^srambank_/ { n += $1; next }
    $3 ~ /^[A-Za-z0-9_]+_ASAP7_75t_R$/ { c += $2; if ($3 ~ /^DFF|^DHL|^DLL/) f += $1 }
    END { printf "%.2f %.2f %d %d\n", c, m, n, f }' "$out/area.rpt")
# one module section only: the row sums below would count a per-module (non-flat) report twice
[ "$(grep -c 'Chip area' "$out/area.rpt")" -eq 1 ] && awk -v c="$cells" 'BEGIN{exit !(c+0>0)}' \
    || { echo "SYN FAIL $tag: area report without exactly one Chip area line, or cells_um2=0"; exit 1; }
grep -h APPLIED_PARAMS "$out/yosys.log"
echo "SYN $tag cells_um2=$cells macros_um2=$macros macros=$nmac flops=$flops mem_cells=0" | tee "$out/syn.pass"
