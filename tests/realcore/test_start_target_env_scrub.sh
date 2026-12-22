#!/usr/bin/env bash
# Hermetic (IAU-next P4.6): the nvmf_tgt that start_target.sh launches never sees an SPDK_IAU_* variable, even when
# the caller exported SPDK_IAU_TILE=1 (and other tile host knobs): nvmf_tgt links libspdk_nvme, whose selector
# constructor reads SPDK_IAU_* at load and aborts on a bad combination. The target's own knobs (IAU_DEV_*,
# IAU_ENG_FAULT_*, IAU_UNCORE_MODE, IAU_ENGINE_CPUS in mode 5) still reach it. As test_start_target_init_fail.sh: lib.sh,
# start_target.sh and stop_target.sh are copied into a temp root; nvmf_tgt is a stub (a python process whose cmdline
# carries "nvmf_tgt") that writes its environment to $STUB_ENV_OUT, binds the RPC socket and sleeps; rpc.py is a stub.
# The only processes ever signalled are the stubs this test started.
set -u
SRC="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)"
T="$(mktemp -d /tmp/stx.XXXXXX)"   # short on purpose: the stub binds AF_UNIX sockets under $T (108-byte path limit)
cleanup() {
  pkill -TERM -f "$T/.build/spdk-host-stub/src/spdk/build/bin/nvmf_tgt" 2>/dev/null
  rm -rf "$T"
}
trap cleanup EXIT
mkdir -p "$T/scripts/realcore"
cp "$SRC/lib.sh" "$SRC/start_target.sh" "$SRC/stop_target.sh" "$T/scripts/realcore/"
unset RC_RUNTIME RC_TGT_EXTRA
export RC_VARIANT=stub
B="$T/.build/spdk-host-stub/src/spdk"
mkdir -p "$B/build/bin" "$B/scripts"
cat > "$B/build/bin/nvmf_tgt" <<'PY'
#!/usr/bin/env python3
import os, socket, sys, time
with open(os.environ["STUB_ENV_OUT"], "w") as f:
    f.write("".join("%s=%s\n" % kv for kv in sorted(os.environ.items())))
s = socket.socket(socket.AF_UNIX)
s.bind(sys.argv[sys.argv.index("-r") + 1])
s.listen(1)
time.sleep(120)
PY
cat > "$B/scripts/rpc.py" <<'PY'
import os, shlex, socket, sys
a = sys.argv[1:]
i = a.index("-s")
for c in ([a[i + 2:]] if len(a) > i + 2 else [shlex.split(l) for l in sys.stdin if l.strip()]):
    if c[0] == "spdk_kill_instance":
        sys.exit(1)
    if c[0] == "nvmf_subsystem_add_listener":
        socket.socket(socket.AF_UNIX).bind(os.path.join(c[c.index("-a") + 1], "cntrl"))
PY
chmod +x "$B/build/bin/nvmf_tgt"
ST="$T/scripts/realcore/start_target.sh"
fail=0
launch() {   # name, env assignments..., -- start_target args...: start, record the target's env in $T/env_<name>, stop
  local n="$1"; shift
  local -a envs=()
  while [ "$1" != -- ]; do envs+=("$1"); shift; done; shift
  env STUB_ENV_OUT="$T/env_$n" "${envs[@]}" "$ST" --dev-cpus 4 "$@" > "$T/out" 2> "$T/err" < /dev/null; local rc=$?
  if [ "$rc" -ne 0 ] || ! grep -q TARGET_READY "$T/out" || [ ! -s "$T/env_$n" ]; then
    echo "FAIL $n: rc=$rc out=$(tr '\n' ' ' < "$T/out") err=$(tr '\n' ' ' < "$T/err")"; fail=1
  fi
  "$T/scripts/realcore/stop_target.sh" > /dev/null 2>&1
}
has() { grep -qx "$2" "$T/env_$1" || { echo "FAIL $1: target env lacks $2"; fail=1; }; }
lacks() { ! grep -q "$2" "$T/env_$1" || { echo "FAIL $1: target env has $(grep "$2" "$T/env_$1" | tr '\n' ' ')"; fail=1; }; }
TILEENV=(SPDK_IAU_TILE=1 SPDK_IAU_ENGINE=1 SPDK_IAU_GROUP=1 SPDK_IAU_DESC_STRIDE=48 SPDK_IAU_RINGS=2 SPDK_IAU_FUTURE_KNOB=1
       IAU_DEV_CHANNELS=64 IAU_ENG_FAULT_ERR_EVERY=9 SPDK_INV_THIN=0)
for m in 0 4; do
  launch "m$m" "${TILEENV[@]}" -- --mode "$m"
  lacks "m$m" '^SPDK_IAU_'
  has "m$m" "IAU_UNCORE_MODE=$m"; has "m$m" IAU_DEV_CHANNELS=64; has "m$m" IAU_ENG_FAULT_ERR_EVERY=9
  lacks "m$m" '^IAU_ENGINE_CPUS='
done
# mode 5: the target of a mode 6 point (run_point.sh maps 6 -> 5, the host alone gets SPDK_IAU_TILE=1)
launch m5 "${TILEENV[@]}" -- --mode 5 --engine-cpus 6
lacks m5 '^SPDK_IAU_'
has m5 IAU_UNCORE_MODE=5; has m5 IAU_ENGINE_CPUS=6; has m5 IAU_DEV_CHANNELS=64; has m5 SPDK_INV_THIN=0
# mode 7 (IAU2, Task 13): SPDK_IAU2 / SPDK_IAU2_* never reach nvmf_tgt either; the target gets IAU_UNCORE_MODE=7 and its engine CPUs
launch m7 "${TILEENV[@]}" SPDK_IAU2=1 SPDK_IAU2_DB_BATCH=8 IAU2_SLOTS=4 -- --mode 7 --engine-cpus 6
lacks m7 '^SPDK_IAU'
has m7 IAU_UNCORE_MODE=7; has m7 IAU_ENGINE_CPUS=6; has m7 IAU2_SLOTS=4
# control: no SPDK_IAU_* exported at all (an empty scrub list) still launches
launch none -- --mode 5 --engine-cpus 6
lacks none '^SPDK_IAU_'
has none IAU_UNCORE_MODE=5
[ "$fail" -eq 0 ] && echo "PASS start_target env scrub" || exit 1
