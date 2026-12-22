#!/usr/bin/env bash
# run_point.sh must reject bad workload knob combinations with exit 2 before any side effect
# (no results dir, no host check, no target). RC_RESULTS points at an empty temp dir to prove it.
set -u
RP="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/run_point.sh"
T="${TMPDIR:-/tmp}/rpa.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
export RC_RESULTS="$T/results"
fail=0
chk() {   # expected-rc description args...
  local want="$1" d="$2"; shift 2
  "$RP" --tag rpa_test --time 5 "$@" > "$T/out" 2> "$T/err" < /dev/null; local rc=$?
  if [ "$rc" -ne "$want" ] || [ -e "$RC_RESULTS" ]; then echo "FAIL $d rc=$rc (want $want) results_exists=$([ -e "$RC_RESULTS" ] && echo y || echo n)"; fail=1; fi
}
chk 2 "default trace + randwrite" --workload randwrite
chk 2 "randread rwmix 50" --trace none --workload randread --rwmix 50
chk 2 "io-size 1000" --trace none --io-size 1000
chk 2 "bogus workload" --trace none --workload bogus
chk 2 "rwmix 101" --trace none --workload randrw --rwmix 101
chk 2 "rwmix non-numeric" --trace none --workload randrw --rwmix x
chk 2 "io-size too big" --trace none --io-size 1049088
chk 2 "default trace + io-size 8192" --io-size 8192
chk 2 "mode 7" --mode 7
chk 2 "mode 5 without engine cpus" --mode 5
# IAU-next P4.6 mode 6 (target mode 5 + host SPDK_IAU_TILE=1): refused for its own reason (the message), not as a bad mode
chk_msg() {   # message description args...: exit 2, no side effect, the message on stderr
  local msg="$1"; shift
  chk 2 "$@"
  grep -qF -- "$msg" "$T/err" || { echo "FAIL $1: stderr lacks '$msg': $(tr '\n' ' ' < "$T/err")"; fail=1; }
}
chk_msg "--mode 6 needs --engine-cpus" "mode 6 without engine cpus" --mode 6
chk_msg "overlaps --app-cpus/--dev-cpus" "mode 6 engine cpus overlap dev" --mode 6 --dev-cpus 4,5 --engine-cpus 5,6
chk_msg "is set by the mode" "env SPDK_IAU_TILE (the mode sets it)" --mode 6 --engine-cpus 6 --env SPDK_IAU_TILE=1
chk_msg "is set by the mode" "env SPDK_IAU_ENGINE (the mode sets it)" --mode 5 --engine-cpus 6 --env SPDK_IAU_ENGINE=1
chk_msg "env entry not allowed: SPDK_IAU_BOGUS=1" "env unknown SPDK_IAU_ name" --mode 6 --engine-cpus 6 --env SPDK_IAU_BOGUS=1
chk 2 "engine cpus overlap dev" --mode 5 --dev-cpus 4,5 --engine-cpus 5,6
chk 2 "engine cpus overlap app" --mode 5 --app-cpus 0 --engine-cpus 0
chk 2 "engine cpus malformed" --mode 5 --engine-cpus 6x
[ "$fail" -eq 0 ] && echo "PASS run_point args" || exit 1
