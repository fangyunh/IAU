#!/usr/bin/env bash
# STA (plan section 8): run_sta.sh --tag <tag> --corner tt|ss|ff --period <ps> [--vcd <file> --scope <s>] [--spef <f>] [--sdc <f>]
# Reads results/iau_rtl/syn/<tag>/netlist.v, writes sta_<corner>.log and the pass lines (STA, STA_GROUPS, STA_CHECK) to sta_<corner>.pass beside it.
# With --vcd the log and pass lines go to power_<corner>.{log,pass} instead; sta_<corner>.{log,pass} (timing only) are never touched.
# Env IAU2_STA_TOP=<module>: the top of a non-flat netlist (IAU2_SYN_HIER=1); required when the netlist has more than one module.
# --spef (P&R sign-off, plan 2026-12-02): propagated clock, SPEF annotation, clock skew, FF bank derate; the STA line gains
# spef_unannotated=<n> skew_ps=<s>; it needs --sdc (the pre-CTS iau2.sdc carries skew in its uncertainty). --sdc replaces
# rtl/iau/syn/iau2.sdc and passes env IAU2_UNC_SETUP (default 20, as iau2_pnr.sdc) to it; STA_CHECK gains unc_setup_ps=<ps>
# (with --spef: fails unless report_clock_skew shows that uncertainty). Without either, every output is as before. Only these options select
# a branch of sta.tcl: SPEF, SDC, DERATE_FF, VCD, SCOPE, IAU2_UNC_SETUP of the caller's environment are dropped.
set -euo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
usage() { echo "usage: $0 --tag <tag> --corner tt|ss|ff --period <ps> [--vcd <file> --scope <s>] [--spef <f>] [--sdc <f>]" >&2; exit 2; }
tag=""; corner=""; period=""; vcd=""; scope=""; spef=""; sdc=""
while [ $# -gt 0 ]; do
    [ $# -ge 2 ] || usage
    case $1 in --tag) tag=$2 ;; --corner) corner=$2 ;; --period) period=$2 ;; --vcd) vcd=$2 ;; --scope) scope=$2 ;;
        --spef) spef=$2 ;; --sdc) sdc=$2 ;; *) usage ;; esac
    shift 2
done
[ -z "$vcd" ] || [ -n "$scope" ] || { echo "STA FAIL: --vcd needs --scope" >&2; exit 2; }
[ -z "$spef" ] || [ -n "$sdc" ] || usage
[[ $tag =~ ^[A-Za-z0-9._-]+$ ]] || { echo "STA FAIL: bad tag" >&2; exit 2; }
[ -n "$tag" ] && [ -n "$period" ] && [[ $corner =~ ^(tt|ss|ff)$ ]] || usage
out=results/iau_rtl/syn/$tag
[ -f "$out/netlist.v" ] || { echo "STA FAIL $tag: no $out/netlist.v"; exit 1; }
if [ -z "${IAU2_STA_TOP:-}" ] && [ "$(grep -m2 -cE '^module ' "$out/netlist.v")" -gt 1 ]; then
    echo "STA FAIL $tag: netlist has more than one module (non-flat), set IAU2_STA_TOP"; exit 1
fi
top=${IAU2_STA_TOP:-$(grep -m1 -oE '^module +[^ (]+' "$out/netlist.v" | awk '{print $2}')}
derate=$(awk -F, '$1=="ss"{s=$6} $1=="tt"{t=$6} END{printf "%.4f", s/t}' results/iau_rtl/lib/corners.csv)
for f in $spef $sdc; do [ -f "$f" ] || { echo "STA FAIL $tag: no file $f"; exit 1; }; done
# FF bank timing = TT x FF/TT DFF clock-to-Q (D4), sign-off (--spef) only
dff=""; [ -z "$spef" ] || dff=$(awk -F, '$1=="ff"{f=$6} $1=="tt"{t=$6} END{printf "%.4f", f/t}' results/iau_rtl/lib/corners.csv)
# setup uncertainty for iau2_pnr.sdc (D3: 20 sign-off, 50 sensitivity), named on STA_CHECK
unc=""; [ -z "$sdc" ] || unc=${IAU2_UNC_SETUP:-20}
[[ -z $sdc || $unc =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "STA FAIL: IAU2_UNC_SETUP '$unc' is not a number" >&2; exit 2; }
kind=sta; [ -z "$vcd" ] || kind=power
log=$out/${kind}_$corner.log; pass=${log%.log}.pass
rm -f "$log" "$pass"
env -u SPEF -u SDC -u DERATE_FF -u VCD -u SCOPE -u IAU2_UNC_SETUP \
    TAG=$tag TOP=$top CORNER=$corner PERIOD_PS=$period OUT=$out DERATE_SS=$derate ${vcd:+VCD=$vcd SCOPE=$scope} \
    ${spef:+SPEF=$spef DERATE_FF=$dff} ${sdc:+SDC=$sdc IAU2_UNC_SETUP=$unc} \
    ${STA:-/home/fangy6/tools/OpenSTA/build/sta} -no_init -no_splash -exit rtl/iau/syn/sta.tcl >"$log" 2>&1 \
    || { echo "STA FAIL $tag $corner (see $log)"; exit 1; }
val() { grep -m1 -E "$1" "$log" | grep -oE -- '-?[0-9]+\.?[0-9]*(e[-+]?[0-9]+)?$' | head -1; }
wns=$(val '^worst slack max'); tns=$(val '^tns max'); whs=$(val '^worst slack min')
# empty or INF slack = no paths: fail (no design here legitimately lacks setup or hold paths)
[[ $wns =~ ^-?[0-9] && $tns =~ ^-?[0-9] && $whs =~ ^-?[0-9] ]] || { echo "STA FAIL $tag $corner: no slack value (wns='$wns' tns='$tns' whs='$whs'), see $log"; exit 1; }
setup=$(sed -n '/== check_setup/,/== end check_setup/p' "$log")
uncon=$(grep -ciE 'unconstrained' <<<"$setup" || true); unclk=$(grep -ciE 'unclocked|no clock' <<<"$setup" || true)
extra=""
if [ -n "$vcd" ]; then
    pw=$(awk '/^Total/ {printf "%.4f", $5*1000; exit}' "$log")
    an=$(sed -n '/== activity/,/== power/p' "$log" | awk '$1=="vcd" {v=$2} $1=="unannotated" {u=$2} END {if (v+u > 0) printf "%.2f", 100*v/(v+u)}')  # report_activity_annotation prints counts, not a percentage
    [ -n "$pw" ] && [ -n "$an" ] || { echo "STA FAIL $tag $corner: no power or annotation figure, see $log"; exit 1; }
    extra=" power_mw=$pw annotated_pct=$an"
fi
if [ -n "$spef" ]; then
    # report_parasitic_annotation: unannotated plus partially unannotated drivers; report_clock_skew: the setup skew
    un=$(sed -n '/== spef/,/== end spef/p' "$log" | awk '/^Found [0-9]+ (unannotated|partially unannotated) drivers/ {n += $2; k++} END {if (k == 2) print n}')
    # report_clock_skew adds the clock uncertainty into its "setup skew": take it out (latency difference and CRPR only)
    # (NA when the design has no register-to-register clock path)
    sk=$(sed -n '/== skew/,/== end skew/p' "$log" | awk 'NF>=3 && $2=="clock" && $3=="uncertainty" {u=$1}
        NF>=2 && $(NF-1)=="setup" && $NF=="skew" {printf "%.2f", $1-u; exit} /No launch\/capture paths found/ {print "NA"; exit}')
    # unc_setup_ps names what the SDC applied, not only what was passed to it
    su=$(sed -n '/== skew/,/== end skew/p' "$log" | awk 'NF>=3 && $2=="clock" && $3=="uncertainty" {print $1; exit}')
    [ -z "$su" ] || awk -v a="$su" -v b="$unc" 'BEGIN {exit !(a + 0 == b + 0)}' \
        || { echo "STA FAIL $tag $corner: the SDC applied clock uncertainty $su ps, run_sta.sh passed $unc, see $log"; exit 1; }
    bs=$(awk '$1=="bank_clk_slew_max_ps" {print $2; exit}' "$log")
    [ -n "$un" ] && [ -n "$sk" ] && [ -n "$bs" ] || { echo "STA FAIL $tag $corner: no annotation, skew or bank clk slew figure (un='$un' skew='$sk' slew='$bs'), see $log"; exit 1; }
    extra="$extra spef_unannotated=$un skew_ps=$sk"
fi
sline="STA $tag $corner $period wns_ps=${wns:-NA} tns_ps=${tns:-NA} whs_ps=${whs:-NA} unconstrained=$uncon unclocked=$unclk$extra"
# a netlist with SRAM banks whose STA sees none would time the macros as unknown cells
nsram=$(awk '$1=="sram_cells" {print $2; exit}' "$log")
[[ $nsram =~ ^[0-9]+$ ]] || { echo "STA FAIL $tag $corner: no sram_cells line, see $log"; exit 1; }
if [ "$nsram" -eq 0 ] && grep -q -m1 srambank_ "$out/netlist.v"; then echo "STA FAIL $tag $corner: sram_cells 0 but the netlist has srambank_ instances"; exit 1; fi
# per path class (sta.tcl "== groups"): blocks are judged on reg2reg, in2reg, reg2out >= 0; in2out by its delay
grp() { sed -n '/== groups/,/== end groups/p' "$log" | awk -v g="$1" '$1=="group" && $2==g {print $3; exit}'; }
g=""
for k in reg2reg in2reg reg2out in2out in2out_delay_ps; do
    v=$(grp $k)
    [ -n "$v" ] || { [ "$k" = in2out_delay_ps ] && [ "$(grp in2out)" = NA ] && v=NA; }
    [ -n "$v" ] || { echo "STA FAIL $tag $corner: no group value for $k, see $log"; exit 1; }
    g="$g $k=$v"
done
printf '%s\n' "$sline" "STA_GROUPS $tag $corner $period$g" "STA_CHECK $tag $corner $period sram_cells=$nsram${spef:+ bank_clk_slew_ps=$bs}${sdc:+ unc_setup_ps=$unc}" | tee "$pass"
