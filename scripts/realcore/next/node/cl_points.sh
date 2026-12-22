#!/usr/bin/env bash
# cl_points.sh TOPO OUTDIR [REPEATS=5] [KS=1,4,8] [KCAP=14]: layouts and points CSVs for the IAU2 CloudLab run (Task 25). No campaign runs.
# TOPO = `lscpu -p=CPU,CORE,SOCKET,NODE` of the node. Writes OUTDIR/layout.txt, OUTDIR/{head,prof}/..., OUTDIR/points/<campaign>.csv:
#   r1c_smoke_k<k>  nzq4d128, 1 repeat, S0n + IAU2 (every k: the first run of each k is its smoke)
#   r1c_head_k<k>   Task 17 cells (nzq4d32, nzq4d128, g6q16n1024k1, bigg5x8; per-core controllers scale with k, a cell over 64 drives is
#                   skipped), arms S0n and IAU2 (IAU2i<k> for k > 1), n = REPEATS interleaved repeats
#   r1c_prof        stage profile, nzq4d128 at k = 1 (run with RC_CAMPAIGN_PERF_STAT=2 PERFDIAG=lbr, see the plan)
# Needs the repository at the lab path or any checkout (relative to this script). Python on CPUs given by CL_PY_CPUS if set.
# CL_CELLS = head cells CSV (r2: cells/r2_cells.csv, no r1 prof campaign), CL_ARMS = arms CSV (default scripts/realcore/next/arms/r1_arms.csv; every mode-7 arm gets i<k> for k > 1), CL_TAG = campaign
# prefix (default r1c): CL_ARMS=.../r1_cd_arms.csv CL_TAG=r1c_cd writes r1c_cd_head_k<k>, r1c_cd_smoke_k<k>, r1c_cd_prof.
set -euo pipefail
R=$(cd "$(dirname "$0")/../../../.." && pwd); T=${1:?TOPO}; O=${2:?OUTDIR}; REP=${3:-5}; KS=${4:-1,4,8}; KCAP=${5:-14}
C=$R/scripts/realcore/next; A=${CL_ARMS:-$C/arms/r1_arms.csv}; TAG=${CL_TAG:-r1c}; PY="${CL_PY_CPUS:+taskset -c $CL_PY_CPUS} python3 -I"
mkdir -p "$O/points"
$PY $C/cl_layout.py emit --topo "$T" --cells "${CL_CELLS:-$C/cells/r1_head_cells.csv}" --arms "$A" --outdir "$O/head" --ks "$KS" --kcap "$KCAP" > "$O/layout.txt"
[ -n "${CL_CELLS:-}" ] || $PY $C/cl_layout.py emit --topo "$T" --cells $C/cells/r1_head_prof_cells.csv --arms "$A" --outdir "$O/prof" --ks 1 --kcap 1 > /dev/null
gen() { $PY $R/scripts/realcore/inv/gen_inv_points.py --arms "$1" --cells "$2" --repeats "$3" --prefix "$4"; }
for f in "$O"/head/cells_k*.csv; do
  k=${f##*cells_k}; k=${k%.csv}
  gen "$O/head/arms_k$k.csv" "$f" "$REP" "${TAG}_head_k$k" > "$O/points/${TAG}_head_k$k.csv"
  { head -1 "$f"; grep -E '^nzq4d128(c[0-9]+)?(k[0-9]+)?,' "$f" || true; } > "$O/head/smoke_cells_k$k.csv"
  [ "$(wc -l < "$O/head/smoke_cells_k$k.csv")" -gt 1 ] && gen "$O/head/arms_k$k.csv" "$O/head/smoke_cells_k$k.csv" 1 "${TAG}_smoke_k$k" > "$O/points/${TAG}_smoke_k$k.csv" || true
done
[ -n "${CL_CELLS:-}" ] || gen "$O/prof/arms_k1.csv" "$O/prof/cells_k1.csv" "$REP" "${TAG}_prof" > "$O/points/${TAG}_prof.csv"
cat "$O/layout.txt"; wc -l "$O"/points/*.csv
