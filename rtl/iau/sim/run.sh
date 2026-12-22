#!/usr/bin/env bash
# Seed loop of the C++ tile testbench: run.sh --out DIR [--seeds A-B] [--tag NAME] [tile_tb flags...]
# Default (no flags): the plain smoke for the FIRST seed only (its latencies are fixed by design, so other seeds would repeat the
# identical run), then the randomized smoke (tag <tag>_rand; latency ranges and back-pressure) for EVERY seed.
# Logs go to results/iau_rtl/sim/<tag>_s<seed>.log; stops at the first failing seed. A nonzero exit with no SCEN line in the
# log (a crash) is reported as "SCEN FAIL ... (no summary in log)".
set -euo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
usage() { echo "usage: $0 --out DIR [--seeds A-B] [--tag NAME] [tile_tb flags...]" >&2; exit 2; }
out=""; seeds=1-3; tag=smoke
while [ $# -gt 0 ]; do
    case $1 in
        --out) [ $# -ge 2 ] || usage; out=$2; shift 2 ;;
        --seeds) [ $# -ge 2 ] || usage; seeds=$2; shift 2 ;;
        --tag) [ $# -ge 2 ] || usage; tag=$2; shift 2 ;;
        *) break ;;
    esac
done
[ -x "$out/tile_tb" ] || usage
mkdir -p results/iau_rtl/sim
# no flags: the plain smoke (first seed only), then a randomized smoke per seed, logs <tag>_s<seed> and <tag>_rand_s<seed>
rand=(--mode scen --scen smoke --mem-lat-ns 50,200 --ssd-lat-ns 1000,3000 --mr-bp 20 --mw-bp 20 --dp-bp 20 --db-bp 20)
run_one() {  # vtag seed flags...
    local vt=$1 s=$2 log rc=0
    shift 2
    log=results/iau_rtl/sim/${vt}_s$s.log
    "$out/tile_tb" "$@" --seed "$s" >"$log" 2>&1 || rc=$?
    grep -E '^(SCEN|SBTEST|SB events checked)' "$log" | sed "s/^/[$vt] /" || true
    if [ "$rc" != 0 ]; then
        grep -q '^SCEN' "$log" || echo "SCEN FAIL $vt seed=$s rc=$rc (no summary in log)"
        tail -5 "$log"
        echo "RUN FAIL seed=$s exit=$rc ($log)"
        exit 1
    fi
}
for s in $(seq "${seeds%-*}" "${seeds#*-}"); do
    if [ $# -gt 0 ]; then
        run_one "$tag" "$s" "$@"
    else
        [ "$s" = "${seeds%-*}" ] && run_one "$tag" "$s" --mode scen --scen smoke
        run_one "${tag}_rand" "$s" "${rand[@]}"
    fi
done
