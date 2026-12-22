#!/usr/bin/env bash
# cl_camp.sh POINTS CAMPAIGN [VAR=VALUE ...]: one harness campaign on the node, then check_l --expect-md (the CL4 run_camp.sh, IAU2 edition).
# CL_OSC = the OS core CPUs (tools, rpc.py, check_l, the profile recorder run there, off the measuring CPUs).
set -uo pipefail
cd /home/fangy6/SimpleSSD_Gem5_simulation
: "${CL_OSC:?set CL_OSC to the OS core CPUs, e.g. 0,72}"
export RC_TOOL_CPUS="$CL_OSC" PERFDIAG_REC_CPUS="$CL_OSC" RC_PERF_TOOL="${RC_PERF_TOOL:-$(command -v perf)}" PERFDIAG_PERF="${PERFDIAG_PERF:-$(command -v perf)}"
ulimit -n 65536
pts=$1 c=$2; shift 2
for kv in "$@"; do export "$kv"; done
echo "CL_CAMPAIGN $c start $(date -u -Is) $(env | grep -E '^(RC_|PERFDIAG|STAGE_MAP)' | sort | tr '\n' ' ')"
scripts/realcore/campaign.sh "$pts" "$c"
taskset -c "$CL_OSC" python3 scripts/realcore/inv/check_l.py "results/realcore/$c" --expect-md --out "results/realcore/$c/check_l.csv" 2>&1 |
  tee "results/realcore/$c/check_l.txt" | tail -1
echo "CL_CAMPAIGN $c end $(date -u -Is)"
