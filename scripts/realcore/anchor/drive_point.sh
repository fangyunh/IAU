#!/usr/bin/env bash
# One spdk_nvme_perf point against the given transport IDs, with a CPU-wide perf stat window on the app
# core (P7 F17). The same script measures a real PCIe drive (run as root, drive bound to vfio-pci) and the
# vfio-user testbed (target started by start_target.sh), so both get identical counters.
# Usage: drive_point.sh --out DIR --tag TAG [--env 'K=V;K=V'] [--cpu 0] [--qd 128] [--qpairs 2] [--time 20]
#                       [--warmup 5] [--mem '-s 2048'] [--events cycles,instructions] [--profile [--rec-cpus 8-15]]
#                       [--sudo] [--harness-env] -- -r TRID [-r TRID ...]
# Opt-in (IAU2 fxd): --profile = the harness's PERFDIAG=lbr window (perfdiag.sh: process-scoped perf stat of
# cycles,instructions,task-clock,ref-cycles into perfwin_TAG.txt plus the LBR record into perfwin_TAG.rec.data, recorder on
# --rec-cpus) instead of the -C stat, and the window opens WARMUP+1 s after "Initialization complete"; --sudo = run the perf
# app and the perf tool as root (real drive bound to vfio-pci; sudo -n) and chown the outputs back; --harness-env = the
# harness's host env (scrub SPDK_IAU*/SPDK_UNCORE*/SPDK_DB_COST*/SPDK_SQ_COPY, SPDK_COMPUTE_PER_IO=0 PERF_QPAIR_ORDERED=1
# SPDK_IO_CYCLE_ENABLE=0). With all three off the behaviour is unchanged.
# Prints: DRIVE_POINT tag=... iops=... ns_per_io=... db_per_cpl=... cycles_per_io=... ipc=... <event>_per_io=...
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PERF_BIN="${PERF_BIN:-/mydata/iau/.build/spdk-host-nx-p11a/src/spdk/build/bin/spdk_nvme_perf}"
PERF_TOOL="${PERF_TOOL:-perf}"
OUT=""; TAG=""; ENV_SPEC=""; CPU=0; QD=128; QPAIRS=2; TIME=20; WARMUP=5; MEM="-s 2048"; EVENTS="cycles,instructions"
PROFILE=0; REC_CPUS="${PERFDIAG_REC_CPUS:-8-15}"; SUDO=0; HENV=0
while [ $# -gt 0 ]; do
  case "$1" in
    --out) OUT="$2"; shift 2 ;; --tag) TAG="$2"; shift 2 ;; --env) ENV_SPEC="$2"; shift 2 ;;
    --cpu) CPU="$2"; shift 2 ;; --qd) QD="$2"; shift 2 ;; --qpairs) QPAIRS="$2"; shift 2 ;;
    --time) TIME="$2"; shift 2 ;; --warmup) WARMUP="$2"; shift 2 ;; --mem) MEM="$2"; shift 2 ;;
    --events) EVENTS="$2"; shift 2 ;; --profile) PROFILE=1; shift ;; --rec-cpus) REC_CPUS="$2"; shift 2 ;;
    --sudo) SUDO=1; shift ;; --harness-env) HENV=1; shift ;; --) shift; break ;;
    *) echo "unknown arg $1" >&2; exit 2 ;;
  esac
done
[ -n "$OUT" ] && [ -n "$TAG" ] && [ $# -gt 0 ] || { echo "need --out, --tag and -- -r TRID" >&2; exit 2; }
mkdir -p "$OUT"
ENVS=(); IFS=';' read -r -a ENVS <<< "$ENV_SPEC"
if [ "$HENV" = 1 ]; then
  UNS=()
  while IFS= read -r n; do
    case "$n" in SPDK_IAU_*|SPDK_IAU2*|SPDK_UNCORE_*|SPDK_DB_COST_*|SPDK_SQ_COPY) UNS+=(-u "$n") ;; esac
  done < <(compgen -e)
  ENVS=("${UNS[@]}" "${ENVS[@]}" SPDK_COMPUTE_PER_IO=0 PERF_QPAIR_ORDERED=1 SPDK_IO_CYCLE_ENABLE=0)
fi
SU=(); [ "$SUDO" = 1 ] && SU=(sudo -n)
PERF_REAL=""; [ "$PROFILE" = 1 ] && PERF_REAL="$(command -v "$PERF_TOOL")"
# shellcheck disable=SC2206
CMD=(env "${ENVS[@]}" "$PERF_BIN" "$@" -w randread -o 4096 -q "$QD" -t "$TIME" --warmup-time "$WARMUP"
     -c "$(printf '0x%x' $((1 << CPU)))" -P "$QPAIRS" -L --transport-stats -Q 1 $MEM)
[ "$PROFILE" = 1 ] && CMD=(stdbuf -oL "${CMD[@]}")   # perf prints "Initialization complete" to a pipe/file only at exit otherwise
printf '%q ' "${CMD[@]}" > "$OUT/cmd_$TAG.txt"; echo >> "$OUT/cmd_$TAG.txt"
# the pid file gives the perf app's own pid (bash execs into it under timeout/sudo), which perf stat -p needs; timeout bounds the wait below
rm -f "$OUT/pid_$TAG"
"${SU[@]}" timeout -k 10 "$((WARMUP + TIME + 60))" bash -c 'echo $$ > "$1"; shift; exec "$@"' _ "$OUT/pid_$TAG" "${CMD[@]}" \
  > "$OUT/run_$TAG.log" 2>&1 < /dev/null &
PID=$!
for _ in $(seq 100); do [ -s "$OUT/pid_$TAG" ] && break; sleep 0.1; done
APID=$(cat "$OUT/pid_$TAG" 2>/dev/null || echo "$PID")
if [ "$PROFILE" = 1 ]; then   # every IO qpair is up once perf prints this (the harness waits for the target's qpair count)
  for _ in $(seq 1200); do grep -q "Initialization complete" "$OUT/run_$TAG.log" && break; [ -e "/proc/$APID" ] || break; sleep 0.1; done
fi
sleep "$((WARMUP + 1))"
WIN=$((TIME - 2))
if [ "$PROFILE" = 1 ]; then
  STAT="$OUT/perfwin_$TAG.txt"
  "${SU[@]}" env PERFDIAG=lbr PERFDIAG_REC_CPUS="$REC_CPUS" PERFDIAG_PERF="$PERF_REAL" "$HERE/../next/perfdiag.sh" \
    stat -x ';' -e cycles,instructions,task-clock -p "$APID" -o "$STAT" -- sleep "$WIN" > /dev/null 2> "$OUT/perfwin_$TAG.err" \
    || echo "WARN perf stat window failed" >&2
else
  STAT="$OUT/perfstat_$TAG.txt"
  "${SU[@]}" "$PERF_TOOL" stat -x ';' -C "$CPU" -e "$EVENTS" -o "$STAT" -- sleep "$WIN" > /dev/null 2>&1 \
    || echo "WARN perf stat failed" >&2
fi
RC=0; wait "$PID" || RC=$?
if [ "$PROFILE" = 1 ]; then   # the recorder finishes its file after the window
  for _ in $(seq 300); do pgrep -f -- "-o $OUT/perfwin_$TAG.rec.data" > /dev/null || break; sleep 0.1; done
fi
if [ "$SUDO" = 1 ]; then
  for f in "$OUT/perfwin_$TAG.txt" "$OUT/perfwin_$TAG.rec.data" "$OUT/pid_$TAG"; do
    [ -e "$f" ] && sudo -n chown "$(id -u):$(id -g)" "$f"
  done
fi
[ "$RC" = 0 ] || { echo "spdk_nvme_perf failed; see $OUT/run_$TAG.log" >&2; tail -5 "$OUT/run_$TAG.log" >&2; exit 1; }
python3 -I - "$HERE/.." "$OUT/run_$TAG.log" "$STAT" "$WIN" "$TAG" <<'EOF' | tee "$OUT/point_$TAG.txt"
import sys
sys.path.insert(0, sys.argv[1])
from make_row import parse_iops, parse_transport, parse_pct
log, stat, win, tag = open(sys.argv[2]).read(), sys.argv[3], float(sys.argv[4]), sys.argv[5]
iops = parse_iops(log)
if not iops:
    sys.exit("no Total line")
tot, _, _ = parse_transport(log)
kv = {"tag": tag, "iops": "%.0f" % iops, "ns_per_io": "%.2f" % (1e9 / iops),
      "db_per_cpl": "%.4f" % ((tot["sq_mmio"] + tot["cq_mmio"]) / max(tot["completions"], 1))}
p50, p99 = parse_pct(log, "50.00000%"), parse_pct(log, "99.00000%")
if p50:
    kv["p50_us"] = "%.3f" % (sum(p50) / len(p50))
if p99:
    kv["p99_us"] = "%.3f" % max(p99)
# idle poll share: the S2 poll groups report their own (IAU_S2_PG_END), the stock path the PCIE transport block
import re
pg = re.findall(r"IAU_S2_PG_END .*?polls=(\d+) idle_polls=(\d+)", log)
pl = [(int(a), int(b)) for a, b in pg] or list(zip(map(int, re.findall(r"^\s*polls:\s*(\d+)", log, re.M)),
                                                   map(int, re.findall(r"^\s*idle_polls:\s*(\d+)", log, re.M))))
if pl:
    kv["idle_poll_frac"] = "%.4f" % (sum(b for _, b in pl) / max(sum(a for a, _ in pl), 1))
ev = {}
for line in open(stat):
    f = line.strip().split(";")
    if len(f) > 2 and f[0] and f[0][0].isdigit():
        ev[f[2].split(":")[0]] = float(f[0])
ios = iops * win
for k, v in ev.items():
    kv[("cycles" if k == "cycles" else k.replace(".", "_")) + "_per_io"] = "%.3f" % (v / ios)
if ev.get("cycles"):
    kv["ipc"] = "%.3f" % (ev.get("instructions", 0) / ev["cycles"])
print("DRIVE_POINT " + " ".join("%s=%s" % i for i in kv.items()))
EOF
