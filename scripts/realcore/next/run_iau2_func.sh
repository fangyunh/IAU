#!/usr/bin/env bash
# run_iau2_func.sh: Task 16b function rows F4, F7, F8, F9, F11 with the iau2_func program (build it first with
# scripts/realcore/next/build_iau2_func.sh for both host variants). One live run at a time: per run a fresh target
# (start_target.sh, 1 controller, dev CPUs 2-5, mode 7 engines 6+7), the program on app CPU 0 (F11: 0-1), stop_target.sh.
# Arms: IAU2 = host nx-r1k (SPDK_IAU2=1) + target nx-r1k mode 7; S0n = host upstream-harness-p14 + target nx-p14a mode 0,
# or target nx-r1k mode 0 where the row needs the drive's hold knob (IAU_DEV_FAULT_HOLD_*, new in nx-r1k).
# Usage: scripts/realcore/next/run_iau2_func.sh --out DIR [--runs "f4 f7cb ..."] [--arms "S0n IAU2"]
# Output: DIR/<run>_<arm>.log (program stdout+stderr), DIR/<run>_<arm>.tgt.log, DIR/summary.txt (every IAU2_FUNC line,
# then IAU2_FUNC_CMP lines: each check's status of the two arms side by side).
set -uo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/../lib.sh"
OUT=""; ARMS="S0n IAU2"; RUNS="f4 f7cb f7nocb f8 f9 f9retry f11share f11detach"   # mixrf, mixrd (Task 20 timed throughput) are named explicitly
IAU2_HOST=${IAU2_HOST:-nx-r1k}; IAU2_TGT=${IAU2_TGT:-nx-r1k}; S0N_HOST=upstream-harness-p14; S0N_TGT=nx-p14a; HOLD_TGT=${HOLD_TGT:-nx-r1k}   # env override: IAU2_HOST IAU2_TGT HOLD_TGT
while [ $# -gt 0 ]; do
  case "$1" in
    --out) OUT="$2"; shift 2 ;;
    --runs) RUNS="$2"; shift 2 ;;
    --arms) ARMS="$2"; shift 2 ;;
    *) rc_die "unknown argument $1" ;;
  esac
done
[ -n "$OUT" ] || rc_die "--out DIR required"
mkdir -p "$OUT"
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && rc_die "a campaign is running (one live run at a time)"
TICK="IAU2_TICK_NS=100000000"   # 100 ms watchdog tick (mode 7 only; native F7/F11 register a 100 ms host timer)
# run -> program row, hold ms (0: no hold knob), target env (mode 7 adds TICK where named), host env, app CPUs
spec() {
  case "$1" in
    f4)        echo "f4 0 - - 0" ;;
    f7cb)      echo "f7cb 1500 tick - 0" ;;
    f7nocb)    echo "f7nocb 4000 tick - 0" ;;
    f8)        echo "f8 1000 - - 0" ;;
    f9)        echo "f9 1500 - - 0" ;;
    f9retry)   echo "f9 1500 - SPDK_IAU2_RESET=retry 0" ;;
    f11share)  echo "f11share 0 - - 0-1" ;;
    f11detach) echo "f11detach 1500 tick - 0-1" ;;
    mixrf)     echo "mix 0 - - 0 rf" ;;
    mixrd)     echo "mix 0 - - 0 rd" ;;
    *) return 1 ;;
  esac
}
for run in $RUNS; do
  read -r prow hold tick henv cpus mixn <<< "$(spec "$run")" || rc_die "unknown run $run"
  for arm in $ARMS; do
    [ "$arm" = S0n ] && [ "$run" = f9retry ] && continue   # SPDK_IAU2_RESET is an IAU2 knob
    case "$arm" in
      IAU2) host=$IAU2_HOST; tgt=$IAU2_TGT; mode=7; eng=(--engine-cpus 6,7)
            hspec="SPDK_PERF_WORKER_GROUP=1;SPDK_DB_COST_NS=130;SPDK_DB_COST_IAU_NS=130" ;;
      S0n)  host=$S0N_HOST; tgt=$S0N_TGT; [ "$hold" = 0 ] || tgt=$HOLD_TGT; mode=0; eng=()
            hspec="SPDK_PERF_WORKER_GROUP=1;SPDK_DB_COST_NS=130" ;;
      *) rc_die "unknown arm $arm" ;;
    esac
    [ "$henv" = - ] || hspec="$hspec;$henv"
    bin="$RC_ROOT/.build/iau2_func/$host${IAU2_FUNC_TAG:-}/iau2_func"   # IAU2_FUNC_TAG=-mix: the Task 20 build (new program, same host library)
    [ -x "$bin" ] || rc_die "no $bin (scripts/realcore/next/build_iau2_func.sh $host)"
    log="$OUT/${run}_$arm.log"
    (
      rc_scrub_host_env
      export IAU_DEV_CHANNELS=64 IAU_DEV_MODEL=ctrlr
      [ "$hold" = 0 ] || export IAU_DEV_FAULT_HOLD_EVERY=1 IAU_DEV_FAULT_HOLD_MS="$hold"
      [ "$tick" = - ] || [ "$mode" != 7 ] || export "$TICK"
      RC_VARIANT="$tgt" "$RC_LIB_DIR/start_target.sh" --dev-cpus 2-5 --mode "$mode" --controllers 1 "${eng[@]}" \
        > "$OUT/${run}_$arm.start.log" 2>&1 || { echo "IAU2_FUNC_RUN run=$run arm=$arm target_start=FAIL"; exit 1; }
      unset IAU_DEV_CHANNELS IAU_DEV_MODEL IAU_DEV_FAULT_HOLD_EVERY IAU_DEV_FAULT_HOLD_MS IAU2_TICK_NS
      rc_host_mode_env "$mode"
      rc_export_inv_env "$hspec" "$mode" || exit 2
      export IAU2_FUNC_ARM="$arm"
      { echo "run=$run arm=$arm host=$host tgt=$tgt mode=$mode hold_ms=$hold cpus=$cpus"
        env | grep -E '^(SPDK_|IAU2_FUNC)' | sort; } > "$log"
      mask=$(rc_cpuset_to_mask "$cpus")
      timeout 180 taskset -c "$cpus" "$bin" -r "trtype:VFIOUSER traddr:$(rc_vfu_dir 0) subnqn:$(rc_nqn 0)" -c "$mask" \
        -H "$hold" ${mixn:+-m "$mixn" -d "${MIX_DEPTH:-32}" -T "${MIX_SECS:-10}"} "$prow" >> "$log" 2>&1 < /dev/null
      prc=$?
      RC_VARIANT="$tgt" "$RC_LIB_DIR/stop_target.sh" > /dev/null 2>&1
      cp -f "$RC_TGT_LOG" "$OUT/${run}_$arm.tgt.log"
      echo "IAU2_FUNC_RUN run=$run arm=$arm host=$host tgt=$tgt mode=$mode rc=$prc"
    )
  done
done | tee -a "$OUT/runs.txt"
# Side by side: the key is row, case (F9: none, the native run has one case) and what (phase=, cid=, api= dropped).
python3 -I - "$OUT" <<'PY' > "$OUT/summary.txt"
import glob, os, re, sys
d = sys.argv[1]
rows = {}
for f in sorted(glob.glob(os.path.join(d, "*.log"))):
    if f.endswith((".tgt.log", ".start.log")):
        continue
    for x in open(f, errors="replace"):
        if not x.startswith("IAU2_FUNC "):
            continue
        print(x.rstrip())
        kv = dict(re.findall(r"(\w+)=(\S+)", x))
        what = re.sub(r"\s*(?:phase|cid|api)=\S+", "", x.split(" case=")[1].split(" arm=")[0].split(" ", 1)[-1])
        key = (kv["row"], "" if kv["row"] == "F9" else kv["case"], what)
        st = "/".join(kv.get(k, "-") for k in ("sct", "sc", "dnr", "cdw0"))
        rows.setdefault(key, []).append((kv["arm"], kv["case"], st, kv["ok"]))
# IAU2 evidence per run (the check_l check_iau2 rules that hold without a perf point; hold and short-tick runs are fault
# cells, so the slow-path counters may move): one IAU2_STATS per attachment, nothing on the stock path (cb_fallback,
# declined, xinst 0), no bad descriptor, dropped CQ entry, foreign CQ entry, host doorbell or list refusal, nothing
# left quarantined, records host == engine, engine lines = host lines + at most one count-only line per core, engine cmds
# == drive cmds.
def tot(lines, tag):
    n, t = 0, {}
    for x in lines:
        m = re.search(r"\b" + tag + r" (.*)$", x)
        if m:
            n += 1
            for k, v in re.findall(r"(\w+)=(\d+)\b(?!\.)", m.group(1)):
                t[k] = t.get(k, 0) + int(v)
    return n, t
for f in sorted(glob.glob(os.path.join(d, "*_IAU2.log"))):
    h = open(f, errors="replace").read().splitlines()
    tl = open(f[:-4] + ".tgt.log", errors="replace").read().splitlines() if os.path.exists(f[:-4] + ".tgt.log") else []
    ns, hs = tot(h, "IAU2_STATS")
    na = sum(1 for x in h if x.startswith("IAU2_ATTACH "))
    ne, es = tot(tl, "IAU2_ENGINE")
    nd, ds = tot(tl, "IAU2_DRIVE")
    bad = []
    if ns == 0 or ns != na:
        bad.append("IAU2_STATS %d != attachments %d" % (ns, na))
    if ne != 1 or nd != 1:
        bad.append("IAU2_ENGINE/IAU2_DRIVE lines %d/%d" % (ne, nd))
    bad += ["%s=%d" % (k, v) for k, v in ((k, hs.get(k, 0)) for k in ("cb_fallback", "declined", "xinst")) if v]
    bad += ["%s=%d" % (k, v) for k, v in ((k, es.get(k, 0)) for k in ("bad", "dropped", "quarantined")) if v]
    bad += ["%s=%d" % (k, v) for k, v in ((k, ds.get(k, 0)) for k in ("list_bad", "host_db_ignored", "cpl_foreign")) if v]
    if hs.get("records") != es.get("records"):
        bad.append("records host %s != engine %s" % (hs.get("records"), es.get("records")))
    if not 0 <= es.get("lines", -1) - hs.get("lines", 0) <= ns:
        bad.append("lines host %s engine %s" % (hs.get("lines"), es.get("lines")))
    if es.get("cmds") != ds.get("cmds"):
        bad.append("cmds engine %s != drive %s" % (es.get("cmds"), ds.get("cmds")))
    print("IAU2_FUNC_EVID run=%s stats=%d records=%s cmds=%s cpls=%s ok=%d%s" % (os.path.basename(f)[:-9], ns,
          es.get("records"), es.get("cmds"), es.get("cpls"), not bad, (" reasons=" + ";".join(bad)) if bad else ""))
for key, v in rows.items():
    nat = [s for a, c, s, o in v if a == "S0n"]
    for a, c, s, o in v:
        if a != "S0n" and nat:
            print("IAU2_FUNC_CMP row=%s case=%s %s native=%s iau2=%s same=%d iau2_ok=%s" % (key[0], c, key[2], nat[0], s,
                  s == nat[0], o))
PY
grep -c '^IAU2_FUNC_CMP' "$OUT/summary.txt" | sed 's/^/IAU2_FUNC_CMP_LINES=/'
grep '^IAU2_FUNC_EVID' "$OUT/summary.txt"
grep -c '^IAU2_FUNC .* ok=0' "$OUT/summary.txt" | sed 's/^/IAU2_FUNC_NOT_OK=/'
grep -h '^IAU2_FUNC_END' "$OUT"/*.log | sort | uniq -c
