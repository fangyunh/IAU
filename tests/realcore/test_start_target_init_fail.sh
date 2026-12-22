#!/usr/bin/env bash
# Hermetic: start_target.sh must stop the target it started when any setup step after the launch fails
# (framework init, nvmf_create_transport, bdev create, subsystem create/add_ns/add_listener, the vfio-user
# socket), and must refuse, with exit 2 and before any side effect, an inherited IAU_DEV_FASTPATH(_C<k>) that
# contradicts --bdev or an IAU_DEV_<KEY>_C<k> naming a controller k >= --controllers. No real target: lib.sh, start_target.sh and stop_target.sh are copied into a temp root, so RC_ROOT,
# RC_RUNTIME, RC_BIN and RC_RPC_PY all resolve under it; nvmf_tgt is a stub (a python process whose cmdline
# carries "nvmf_tgt", as stop_target.sh requires) that binds the RPC socket and sleeps; rpc.py is a stub that
# fails the method named by FAKE_RPC_FAIL. The only process ever signalled is the stub this test started.
set -u
SRC="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)"
T="${TMPDIR:-/tmp}/sti.$$"; mkdir -p "$T"
cleanup() {   # stubs left behind by a FAILing case: ours by construction (their cmdline carries this test's $T)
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
import socket, sys, time
sock = sys.argv[sys.argv.index("-r") + 1]
s = socket.socket(socket.AF_UNIX)
s.bind(sock)
s.listen(1)
time.sleep(120)
PY
cat > "$B/scripts/rpc.py" <<'PY'
import os, shlex, socket, sys
a = sys.argv[1:]
i = a.index("-s")
calls = [a[i + 2:]] if len(a) > i + 2 else [shlex.split(l) for l in sys.stdin if l.strip()]   # stdin = rpc.py's script mode
if os.environ.get("FAKE_RPC_LOG"):
    open(os.environ["FAKE_RPC_LOG"], "a").write("%d\n" % len(calls))
for c in calls:
    method = c[0]
    if method == os.environ.get("FAKE_RPC_FAIL") or method == "spdk_kill_instance":
        print("stub rpc: %s failed" % method, file=sys.stderr)
        sys.exit(1)
    if method == "nvmf_subsystem_add_listener" and os.environ.get("FAKE_NO_CNTRL") != "1":
        socket.socket(socket.AF_UNIX).bind(os.path.join(c[c.index("-a") + 1], "cntrl"))
PY
chmod +x "$B/build/bin/nvmf_tgt"
ST="$T/scripts/realcore/start_target.sh"
PIDF="$T/.build/run/nvmf_tgt.pid"
fail=0
alive() { [ -n "$1" ] && kill -0 "$1" 2>/dev/null; }
case_fail() {   # description, env assignments..., -- start_target args...
  local d="$1"; shift
  local -a envs=()
  while [ "$1" != -- ]; do envs+=("$1"); shift; done; shift
  env "${envs[@]}" "$ST" --dev-cpus 4 "$@" > "$T/out" 2> "$T/err" < /dev/null; local rc=$?
  local pid; pid="$(grep -o 'pid=[0-9]*' "$T/out" | cut -d= -f2)"
  [ -n "$pid" ] || pid="$(cat "$PIDF" 2>/dev/null || true)"
  if [ "$rc" -eq 0 ] || [ -e "$PIDF" ] || grep -q TARGET_READY "$T/out"; then
    echo "FAIL $d: rc=$rc pidfile=$([ -e "$PIDF" ] && echo left || echo gone) out=$(tr '\n' ' ' < "$T/out")"; fail=1
  fi
  if ! grep -q "realcore: " "$T/err"; then echo "FAIL $d: no realcore error message"; fail=1; fi
  # the stub's pid is gone with the pidfile; any stub still alive under $T is a leaked target
  if pgrep -f "$T/.build/spdk-host-stub/src/spdk/build/bin/nvmf_tgt" > /dev/null; then
    echo "FAIL $d: stub target still running"; fail=1
    pkill -TERM -f "$T/.build/spdk-host-stub/src/spdk/build/bin/nvmf_tgt"
  fi
}
# control: the whole sequence passes and the target is left running for the caller
"$ST" --dev-cpus 4 --controllers 2 > "$T/out" 2> "$T/err" < /dev/null; rc=$?
pid="$(cat "$PIDF" 2>/dev/null || true)"
if [ "$rc" -ne 0 ] || ! grep -q "TARGET_READY .*controllers=2" "$T/out" || ! alive "$pid"; then
  echo "FAIL control: rc=$rc out=$(tr '\n' ' ' < "$T/out") err=$(tr '\n' ' ' < "$T/err")"; fail=1
fi
"$T/scripts/realcore/stop_target.sh" > /dev/null 2>&1
if alive "$pid"; then echo "FAIL control: stop_target left the stub running"; fail=1; fi
# batching: framework_wait_init, nvmf_create_transport and one script holding all 3 controllers' 4 calls
FAKE_RPC_LOG="$T/rpclog" "$ST" --dev-cpus 4 --controllers 3 > "$T/out" 2> "$T/err" < /dev/null
[ "$(tr '\n' ' ' < "$T/rpclog")" = "1 1 12 " ] || { echo "FAIL batching: rpc.py calls per process $(tr '\n' ' ' < "$T/rpclog")"; fail=1; }
"$T/scripts/realcore/stop_target.sh" > /dev/null 2>&1; rm -f "$T/rpclog"
for m in framework_wait_init nvmf_create_transport bdev_null_create nvmf_create_subsystem nvmf_subsystem_add_ns \
         nvmf_subsystem_add_listener; do
  case_fail "$m" FAKE_RPC_FAIL="$m" -- --controllers 2
done
case_fail "add_ns names the call" FAKE_RPC_FAIL=nvmf_subsystem_add_ns -- --controllers 2
grep -q 'nvmf_subsystem_add_ns' "$T/err" || { echo "FAIL setup error does not name the failing call: $(tr '\n' ' ' < "$T/err")"; fail=1; }
case_fail "bdev_delay_create" FAKE_RPC_FAIL=bdev_delay_create -- --bdev delay
case_fail "nvmf_set_config (mode 5)" FAKE_RPC_FAIL=nvmf_set_config -- --mode 5 --engine-cpus 6
case_fail "framework_start_init (mode 5)" FAKE_RPC_FAIL=framework_start_init -- --mode 5 --engine-cpus 6
case_fail "nvmf_set_config (mode 7)" FAKE_RPC_FAIL=nvmf_set_config -- --mode 7 --engine-cpus 6
case_fail "framework_start_init (mode 7)" FAKE_RPC_FAIL=framework_start_init -- --mode 7 --engine-cpus 6
case_fail "vfio-user socket missing" FAKE_NO_CNTRL=1 -- --controllers 1

STUB="$B/build/bin/nvmf_tgt"
case_ok() {   # description, env assignments..., -- start_target args...: the start succeeds, then is stopped
  local d="$1"; shift
  local -a envs=()
  while [ "$1" != -- ]; do envs+=("$1"); shift; done; shift
  env "${envs[@]}" "$ST" --dev-cpus 4 "$@" > "$T/out" 2> "$T/err" < /dev/null; local rc=$?
  if [ "$rc" -ne 0 ] || ! grep -q TARGET_READY "$T/out"; then
    echo "FAIL ok $d: rc=$rc err=$(tr '\n' ' ' < "$T/err")"; fail=1
  fi
  "$T/scripts/realcore/stop_target.sh" > /dev/null 2>&1
}
# Rejections run against a runtime that records a running target (a stub this test starts): a refusal must
# not stop it, must not touch the runtime dir, and must not start another target.
REJ="$T/rej"; mkdir -p "$REJ"
"$STUB" -r "$REJ/tgt.sock" > /dev/null 2>&1 < /dev/null &
SENTINEL=$!; echo "$SENTINEL" > "$REJ/nvmf_tgt.pid"
for _ in $(seq 1 50); do [ -S "$REJ/tgt.sock" ] && break; sleep 0.1; done
touch "$REJ/marker"
case_reject() {   # description, env assignments..., -- start_target args...: exit 2, no side effect
  local d="$1"; shift
  local -a envs=()
  while [ "$1" != -- ]; do envs+=("$1"); shift; done; shift
  local before; before="$(ls -la --time-style=+%s.%N "$REJ")"
  env RC_RUNTIME="$REJ" "${envs[@]}" "$ST" --dev-cpus 4 "$@" > "$T/out" 2> "$T/err" < /dev/null; local rc=$?
  if [ "$rc" -ne 2 ] || grep -q TARGET_READY "$T/out"; then
    echo "FAIL reject $d: rc=$rc (want 2) out=$(tr '\n' ' ' < "$T/out")"; fail=1
  fi
  grep -q "realcore: " "$T/err" || { echo "FAIL reject $d: no realcore error message"; fail=1; }
  alive "$SENTINEL" || { echo "FAIL reject $d: the recorded target was stopped"; fail=1; }
  [ "$(ls -la --time-style=+%s.%N "$REJ")" = "$before" ] || { echo "FAIL reject $d: runtime dir changed"; fail=1; }
  [ "$(pgrep -fc "$STUB")" -eq 1 ] || { echo "FAIL reject $d: a target was started"; fail=1; }
}
case_reject "FASTPATH=0 vs bdev fastpath" IAU_DEV_FASTPATH=0 --
case_reject "FASTPATH=1 vs bdev null" IAU_DEV_FASTPATH=1 -- --bdev null
case_reject "FASTPATH_C0=1 vs bdev delay" IAU_DEV_FASTPATH_C0=1 -- --bdev delay
case_reject "FASTPATH_C1=0 vs bdev fastpath" IAU_DEV_FASTPATH_C1=0 -- --controllers 2
case_reject "FASTPATH=yes" IAU_DEV_FASTPATH=yes --
case_reject "TMAX_C2 with 2 controllers" IAU_DEV_TMAX_C2=5 -- --controllers 2
case_reject "CHANNELS_C1 with 1 controller" IAU_DEV_CHANNELS_C1=8 --
case_reject "LMIN_NS_C10 with 4 controllers" IAU_DEV_LMIN_NS_C10=1 -- --controllers 4
kill -TERM "$SENTINEL" 2>/dev/null; wait "$SENTINEL" 2>/dev/null
case_ok "FASTPATH=1 with bdev fastpath" IAU_DEV_FASTPATH=1 --
case_ok "FASTPATH=0 with bdev null" IAU_DEV_FASTPATH=0 -- --bdev null
case_ok "FASTPATH_C1=0 with bdev delay" IAU_DEV_FASTPATH_C1=0 -- --bdev delay --controllers 2
case_ok "empty FASTPATH with bdev null" IAU_DEV_FASTPATH= -- --bdev null
case_ok "TMAX_C1 with 2 controllers" IAU_DEV_TMAX_C1=5 -- --controllers 2
[ "$fail" -eq 0 ] && echo "PASS start_target init_fail" || exit 1
