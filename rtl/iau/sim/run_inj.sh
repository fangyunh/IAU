#!/usr/bin/env bash
# Forced-violation fire proofs of the tile invariants (plan Task 19): run_inj.sh [--out DIR] [--no-build] [case ...]
# Builds the must tile tb with sim/iau2_inj.sv (build.sh --inj) into DIR (default .build/iau_rtl/sim/inj), then runs
# every case below (or the named ones): case "none" must end in SCEN PASS with no assertion firing; every other case
# must print its INJ forced line, fire the named assertion after it and end in SCEN FAIL. A named case that is not in
# the table, or a run of no case, fails. Prints INJ PASS|FAIL <case> per case with every assertion that fired (first
# one first), then INJ ALL PASS <n> or INJ FAIL.
set -uo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
out=.build/iau_rtl/sim/inj; build=1; only=()
while [ $# -gt 0 ]; do
    case $1 in
        --out) [ $# -ge 2 ] || exit 2; out=$2; shift 2 ;;
        --no-build) build=0; shift ;;
        -*) echo "usage: $0 [--out DIR] [--no-build] [case ...]" >&2; exit 2 ;;
        *) only+=("$1"); shift ;;
    esac
done
# case | the assertion that must fire (instance path below TOP.iau2_tile) | tile_tb arguments
cases=$(cat <<'EOF'
none        | -                              | --scen smoke
slot_cons   | u_tile_sva.a_slot_cons         | --scen smoke
count       | u_sl.u_slots_sva.a_count       | --scen smoke
quar        | u_tile_sva.a_quar_iu           | --scen smoke
take_inuse  | u_sl.u_slots_sva.a_take_free   | --scen smoke
free_unused | u_sl.u_slots_sva.a_free_used   | --scen smoke
sq_bound    | u_qt.u_qtable_sva.g_q[0].a_sq_bound | --scen smoke
cq_bound    | u_qt.u_qtable_sva.g_q[0].a_cq_bound | --scen smoke
rg_hold     | u_tile_sva.a_rg_hold           | --scen smoke
dq_hold     | u_tile_sva.a_dq_hold           | --scen smoke
mr_hold     | u_tile_sva.a_mr_hold           | --scen smoke --mr-bp 50
dp_hold     | u_tile_sva.a_dp_hold           | --scen smoke --dp-bp 50
db_hold     | u_tile_sva.a_db_hold           | --scen smoke --db-bp 50
fl_wrb      | u_sl.u_slots_sva.a_fl_wrb      | --scen smoke
cn_wrb      | u_ct.u_ctl_sva.a_cn_wrb        | --scen f8_abort
cmd_rd      | u_st.u_store_sva.a_cmd_rd      | --scen smoke
ord_rd      | u_st.u_store_sva.a_ord_rd      | --scen smoke
rs_use      | u_st.u_store_sva.a_rs_use      | --scen smoke
js_legal    | u_in.u_intake_sva.a_js_legal   | --scen smoke
rr_legal    | u_rw.u_recw_sva.a_rr_legal     | --scen smoke
xs_legal    | u_ct.u_ctl_sva.a_xs_legal      | --scen smoke
up_run      | u_qt.u_qtable_sva.g_d[0].a_up_run | --scen smoke
mem_phase   | u_tile_sva.a_mem_phase         | --scen smoke
mem_client  | u_tile_sva.a_mem_phase         | --scen smoke
ph_agree    | u_tile_sva.a_ph_agree          | --scen smoke
st_rr_legal | u_st.u_store_sva.a_rr_legal    | --scen smoke
fetch_tile  | u_fe.u_fetch_sva.a_tile        | --scen smoke --cores 16 --ios 16000 --mem-lat-ns 2000 +inj_win=20000
rd_pq       | u_sl.u_slots_sva.a_rd_pq       | --scen smoke
gcnt        | u_sl.u_slots_sva.g_gc[0].a_gcnt | --scen smoke
free_pc     | u_sl.u_slots_sva.a_free_pc     | --scen smoke
det_exec    | u_ct.u_ctl_sva.a_det           | --scen smoke
EOF
)
# a named case must be a row of the table (a misspelt name would otherwise run nothing and pass)
names=$(awk -F'|' '{gsub(/ /, "", $1); print $1}' <<< "$cases")
for c in ${only[@]+"${only[@]}"}; do
    grep -qx -- "$c" <<< "$names" || { echo "INJ FAIL unknown case $c (cases: $(echo $names))"; exit 2; }
done
mkdir -p "$out"
if [ "$build" = 1 ]; then
    bash rtl/iau/sim/build.sh --build must --inj --out "$out" > "$out.build.log" 2>&1 || { tail -5 "$out.build.log"; echo "INJ FAIL build ($out.build.log)"; exit 1; }
fi
tb=$out/tile_tb
mkdir -p results/iau_rtl/inj
n=0; bad=0
while IFS='|' read -r name want args; do
    name=$(echo $name); want=$(echo $want); args=$(echo $args)
    if [ ${#only[@]} -gt 0 ] && [[ ! " ${only[*]} " =~ " $name " ]]; then continue; fi
    log=results/iau_rtl/inj/$name.log
    rc=0
    # shellcheck disable=SC2086
    timeout 300 "$tb" --mode scen $args --seed 1 +inj=$name > "$log" 2>&1 || rc=$?
    fired=$(grep -oE 'Assertion failed in TOP\.iau2_tile\.[^:]+' "$log" | sed 's/Assertion failed in TOP\.iau2_tile\.//' | awk '!s[$0]++' | tr '\n' ' ')
    sline=$(grep -E '^SCEN (PASS|FAIL)' "$log" | tail -1)
    ok=0
    if [ "$name" = none ]; then
        [ "$rc" = 0 ] && [ -z "$fired" ] && echo "$sline" | grep -q '^SCEN PASS' && ok=1
    else
        # the named assertion's first firing must come after the force (line numbers of one log, in output order)
        lf=$(grep -n -m1 "^INJ forced $name at " "$log" | cut -d: -f1)
        la=$(grep -nF -m1 "Assertion failed in TOP.iau2_tile.$want:" "$log" | cut -d: -f1)
        [ -n "$lf" ] && [ -n "$la" ] && [ "$la" -gt "$lf" ] &&
            echo "$sline" | grep -q '^SCEN FAIL' && [ "$rc" != 0 ] && ok=1
    fi
    if [ "$ok" = 1 ]; then echo "INJ PASS $name rc=$rc fired: ${fired:-none} | ${sline%% seed=*}"
    else echo "INJ FAIL $name rc=$rc want=$want fired: ${fired:-none} | ${sline:-no SCEN line} ($log)"; bad=$((bad + 1)); fi
    n=$((n + 1))
done <<< "$cases"
[ "$n" -gt 0 ] || { echo "INJ FAIL no case ran"; exit 1; }
[ "$bad" = 0 ] && echo "INJ ALL PASS $n" || { echo "INJ FAIL $bad of $n"; exit 1; }
