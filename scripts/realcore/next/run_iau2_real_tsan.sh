#!/usr/bin/env bash
# run_iau2_real_tsan.sh [--variant ut-<name>] [--ios N] [--roles 2|3] [--instances 1|2]: ThreadSanitizer run of
# test_iau2_real_model (the IAU2 host driver against the real model core and glue,
# spdk/test/unit/lib/nvme/nvme_pcie_common.c/nvme_iau2_ut.c);
# --roles 3 (UT_IAU2_ROLES=3, Task 14d step 2): the engine as submit, finisher and record writer on 3 threads (default 2).
# --instances 2 (UT_IAU2_INSTANCES=2, Task 14d step 4; 2 roles only): two models on 2 engine threads each, the host's
# two qpairs in two groups (core i, drive i, SPDK_IAU2_INSTANCES = 2); each configuration's slots halved (per instance);
# free and discfree drain only qp[1]'s group (group 0's IOs run on). 9 configurations either way.
# The tree is .build/spdk-host-ut-<name> (default ut-r1t8, built by scripts/image/build_spdk_host.sh --variant
# ut-<name>): the ut's own compile and link commands (make -n in its directory) are rerun with -O1 -fsanitize=thread
# -DUT_IAU2_REAL_ONLY (the suite then registers that test alone) into .build/tmp/iau2_real_tsan, in the CUnit image on
# CPUs 8-15,24-31, the tree mounted read-only. Then one run per configuration (TSAN_OPTIONS=halt_on_error=1, a 1 s
# watchdog tick: TSan slows normal IOs, which must not time out; 9 configurations, a few minutes):
#   busy   UT_IAU2_SLOTS=20 UT_IAU2_DEPTH=22 UT_IAU2_NOHOLD=1   (slots short: BUSY and resends)
#   hold   UT_IAU2_SLOTS=32 UT_IAU2_DEPTH=22                    (withheld completions: timeouts, late, give-ups)
#   plain  UT_IAU2_SLOTS=64 UT_IAU2_DEPTH=24 UT_IAU2_NOHOLD=1
#   storm  UT_IAU2_SLOTS=64 UT_IAU2_DEPTH=64                    (the default run's BUSY storm, withheld completions)
#   rgiveup UT_IAU2_SLOTS=32 UT_IAU2_DEPTH=22 UT_IAU2_RESET=giveup  (Task 12c: drive 1's controller reset halfway,
#                                                                    the IOs given up; withheld completions)
#   rretry UT_IAU2_SLOTS=32 UT_IAU2_DEPTH=22 UT_IAU2_RESET=retry   (the same reset, the IOs sent again)
#   dead   UT_IAU2_SLOTS=64 UT_IAU2_DEPTH=24 UT_IAU2_RESET=dead    (drive 1's controller fails halfway)
#   free   UT_IAU2_SLOTS=64 UT_IAU2_DEPTH=24 UT_IAU2_NOHOLD=1 UT_IAU2_RESET=free (qp[1] freed halfway: a drain)
#   discfree UT_IAU2_SLOTS=64 UT_IAU2_DEPTH=24 UT_IAU2_RESET=discfree (drive 1's reset starts halfway and qp[1] is freed
#                                                                    before any reconnect: given up, DNR)
# Output per configuration: IAU2_REAL_TSAN cfg=<c> rc=<exit> <the test's IAU2_REAL line, or the TSan summary>; the
# last line: IAU2_REAL_TSAN pass=<X> fail=<Y>. Exit 0 only when every configuration passed; 2 usage / no tree / no
# image; 75 while a campaign runs.
set -u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
V=ut-r1t8; IOS=20000; ROLES=2; INST=1
while [ $# -gt 0 ]; do
  case "$1" in
    --variant) V="${2:-}"; shift 2 || shift ;;
    --ios) IOS="${2:-}"; shift 2 || shift ;;
    --roles) ROLES="${2:-}"; shift 2 || shift ;;
    --instances) INST="${2:-}"; shift 2 || shift ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
[[ "$V" =~ ^ut-[a-z0-9-]+$ ]] && [[ "$IOS" =~ ^[0-9]+$ ]] && [[ "$ROLES" =~ ^[23]$ ]] && [[ "$INST" =~ ^[12]$ ]] &&
  { [ "$INST" = 1 ] || [ "$ROLES" = 2 ]; } ||
  { echo "usage: $0 [--variant ut-<name>] [--ios N] [--roles 2|3] [--instances 1|2] (3 roles: 1 instance)" >&2; exit 2; }
if pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null; then echo "WAIT: a campaign is running" >&2; exit 75; fi
S="$ROOT/.build/spdk-host-$V/src/spdk"; D=test/unit/lib/nvme/nvme_pcie_common.c
[ -x "$S/$D/nvme_pcie_common_ut" ] || { echo "no ut tree $S (build_spdk_host.sh --variant $V)" >&2; exit 2; }
IMAGE="realcore-spdk-ut:22.04"
docker image inspect "$IMAGE" >/dev/null 2>&1 || { echo "no image $IMAGE" >&2; exit 2; }
OUT="$ROOT/.build/tmp/iau2_real_tsan"; mkdir -p "$OUT"
DR=(docker run --rm --network none --user "$(id -u):$(id -g)" --cpuset-cpus "8-15,24-31" -v "$S":/spdk:ro -v "$OUT":/out)

# the ut's compile and link commands, rewritten: TSan, the real-model test alone, outputs in /out
"${DR[@]}" -w "/spdk/$D" "$IMAGE" make -n -B V=1 2>/dev/null | grep -E '^echo "  (CC|LINK)' | sed 's/^echo "[^"]*"; //' \
  > "$OUT/cmds.txt"
[ "$(wc -l < "$OUT/cmds.txt")" -eq 2 ] || { echo "IAU2_REAL_TSAN cannot read the ut's build commands" >&2; exit 2; }
{
  echo "set -e"
  sed -n 1p "$OUT/cmds.txt" | sed -e 's/ -MMD -MP -MF [^ ]*//' -e 's/ && mv -f .*$//' \
    -e 's# -o nvme_pcie_common_ut\.o# -o /out/ut_tsan.o#' -e 's# -O0# -O1 -fsanitize=thread -DUT_IAU2_REAL_ONLY#'
  sed -n 2p "$OUT/cmds.txt" | sed -e 's# -o nvme_pcie_common_ut # -o /out/ut_tsan -fsanitize=thread #' \
    -e 's# nvme_pcie_common_ut\.o# /out/ut_tsan.o#' -e 's# -O0# -O1#'
} > "$OUT/build.sh"
if ! "${DR[@]}" -w "/spdk/$D" "$IMAGE" bash /out/build.sh > "$OUT/build.log" 2>&1; then
  echo "IAU2_REAL_TSAN build failed (see $OUT/build.log)"; tail -5 "$OUT/build.log"; exit 1
fi

pass=0; fail=0
run() {  # $1 = name, then the test's env
  local c="$1" rc line; shift
  local envs=(-e TSAN_OPTIONS=halt_on_error=1 -e UT_IAU2_TICK_MS=1000 -e "UT_IAU2_IOS=$IOS" -e "UT_IAU2_ROLES=$ROLES"
              -e "UT_IAU2_INSTANCES=$INST")
  for e in "$@"; do envs+=(-e "$e"); done
  timeout 1800 "${DR[@]}" "${envs[@]}" -w /spdk "$IMAGE" /out/ut_tsan > "$OUT/$c.log" 2>&1; rc=$?
  line="$(grep -m1 -E '^IAU2_REAL ios=' "$OUT/$c.log" || grep -m1 'SUMMARY: ThreadSanitizer' "$OUT/$c.log" || echo none)"
  if [ "$rc" -eq 0 ] && ! grep -q 'WARNING: ThreadSanitizer' "$OUT/$c.log"; then pass=$((pass + 1)); else fail=$((fail + 1)); fi
  echo "IAU2_REAL_TSAN cfg=$c roles=$ROLES instances=$INST rc=$rc $line"
}
s() { echo "UT_IAU2_SLOTS=$(($1 / INST))"; }	# slots per instance: the same pressure in total
run busy "$(s 20)" UT_IAU2_DEPTH=22 UT_IAU2_NOHOLD=1
run hold "$(s 32)" UT_IAU2_DEPTH=22
run plain "$(s 64)" UT_IAU2_DEPTH=24 UT_IAU2_NOHOLD=1
run storm "$(s 64)" UT_IAU2_DEPTH=64
run rgiveup "$(s 32)" UT_IAU2_DEPTH=22 UT_IAU2_RESET=giveup
run rretry "$(s 32)" UT_IAU2_DEPTH=22 UT_IAU2_RESET=retry
run dead "$(s 64)" UT_IAU2_DEPTH=24 UT_IAU2_RESET=dead
run free "$(s 64)" UT_IAU2_DEPTH=24 UT_IAU2_NOHOLD=1 UT_IAU2_RESET=free
run discfree "$(s 64)" UT_IAU2_DEPTH=24 UT_IAU2_RESET=discfree
echo "IAU2_REAL_TSAN roles=$ROLES instances=$INST pass=$pass fail=$fail"
[ "$fail" -eq 0 ]
