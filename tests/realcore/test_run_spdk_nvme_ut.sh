#!/usr/bin/env bash
# test_run_spdk_nvme_ut.sh: verdict rules of scripts/realcore/next/run_spdk_nvme_ut.sh on fake ut trees (no docker,
# no SPDK build). Hermetic: UT_RUNNER_LOCAL=1 runs the runner's inner script with local bash, UT_BUILD_ROOT points at
# a temp dir, and stubs first on PATH answer `docker image inspect` (any other docker call fails, rc 97) and `pgrep`.
# Process hygiene: the test re-executes itself pinned to CPUs 8-15 as the leader of its own session/process group;
# every runner call is bounded by `timeout 120`; the fake hang ends by itself after 30 s; on exit the test kills the
# rest of its process group and every process whose cwd is inside its temp tree (GNU timeout puts each ut in a
# process group of its own), then removes the tree.
set -u
if [ "${UT_TEST_SESSION:-0}" != 1 ]; then UT_TEST_SESSION=1 exec setsid -w taskset -c 8-15 bash "$0" "$@"; fi
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"; R="$ROOT/scripts/realcore/next/run_spdk_nvme_ut.sh"; fail=0
T="$(mktemp -d)"
cleanup() {
  local p c pass
  trap '' TERM
  [ "$(ps -o pgid= -p $$ | tr -d ' ')" = "$$" ] && pkill -TERM -g $$ 2>/dev/null   # only a group this test leads
  for pass in 1 2; do
    for p in /proc/[0-9]*; do
      c="$(readlink "$p/cwd" 2>/dev/null)" || continue
      case "$c" in "$T"|"$T"/*) [ "${p#/proc/}" != $$ ] && kill -KILL "${p#/proc/}" 2>/dev/null ;; esac
    done
  done
  rm -rf "$T"
}
trap cleanup EXIT
mkdir -p "$T/bin"
printf '%s\n' '#!/bin/sh' \
  'if [ "$1 $2" = "image inspect" ]; then echo "${STUB_IMAGE_ID:-sha256:fakeimage}"; exit 0; fi' \
  'echo "STUB docker called: $*" >&2; exit 97' > "$T/bin/docker"
printf '%s\n' '#!/bin/sh' 'exit "${STUB_PGREP_RC:-1}"' > "$T/bin/pgrep"
chmod +x "$T/bin/docker" "$T/bin/pgrep"
export PATH="$T/bin:$PATH" UT_RUNNER_LOCAL=1 UT_BUILD_ROOT="$T/build" UT_TIMEOUT=2 UT_KILL_AFTER=1
V=ut-fake; OUT="$T/build/spdk-host-$V"; U="$OUT/src/spdk/test/unit/lib/nvme"
EXPECTED=(nvme nvme_ctrlr nvme_ctrlr_cmd nvme_ctrlr_ocssd_cmd nvme_ns nvme_ns_cmd nvme_ns_ocssd_cmd nvme_pcie
          nvme_poll_group nvme_qpair nvme_quirks nvme_tcp nvme_transport nvme_io_msg nvme_pcie_common nvme_fabric
          nvme_opal)
# cunit S_TOT S_RAN S_FAIL T_TOT T_RAN T_PASS T_FAIL A_TOT A_PASS A_FAIL: CUnit basic-mode text
cunit() {
  printf 'Suite: s\n  Test: good ...passed\n'
  [ "$7" -gt 0 ] && printf '  Test: bad ...FAILED\n    1. fake.c:12  - rc == 0\n'
  printf '\nRun Summary:    Type  Total    Ran Passed Failed Inactive\n'
  printf '              suites %6s %6s    n/a %6s        0\n' "$1" "$2" "$3"
  printf '               tests %6s %6s %6s %6s        0\n' "$4" "$5" "$6" "$7"
  printf '             asserts %6s %6s %6s %6s      n/a\n' "$8" "$8" "$9" "${10}"
}
CLEAN=(1 1 0 3 3 3 0 10 10 0)
mk() {   # name, shell lines run after the output is printed, then cunit args or "-" (no summary)
  local d="$1" tail="$2"; shift 2; mkdir -p "$U/$d.c"
  if [ "$1" = - ]; then printf 'Suite: s\n  Test: t ...' > "$U/$d.c/out.txt"; else cunit "$@" > "$U/$d.c/out.txt"; fi
  printf '#!/bin/sh\ncat "$(dirname "$0")/out.txt"\n%s\n' "$tail" > "$U/$d.c/${d}_ut"; chmod +x "$U/$d.c/${d}_ut"
}
fp() {   # fingerprint as build_spdk_host.sh writes it; $1 = ut_make_rc
  { echo "variant=$V"; echo "kind=unit-test-tree not_a_measurement_snapshot=1"; echo "repo_head=fake"
    echo "image=realcore-spdk-ut:22.04 image_id=sha256:fakeimage"; echo "ut_make_rc=${1:-0} ut_built=17"
    for f in "$U"/*/*_ut; do echo "sha256_$(basename "$f")=$(sha256sum "$f" | cut -d' ' -f1)"; done
  } > "$OUT/fingerprint.txt"
}
run() { out="$(timeout -k 5 120 "$R" "$@" 2>"$T/err")"; rc=$?; [ -n "${UT_TEST_DEBUG:-}" ] && printf "%s\n" "$out" >&2; last="$(printf '%s\n' "$out" | tail -1)"; }
want_rc() { [ "$rc" -eq "$1" ] || { echo "FAIL [$2] rc=$rc want=$1: $(tail -2 "$T/err")"; fail=1; }; }
want_line() { printf '%s\n' "$out" | grep -qE "$1" || { echo "FAIL [$2] no line /$1/"; fail=1; }; }
want_last() { [[ "$last" =~ $1 ]] || { echo "FAIL [$2] last line '$last' !~ /$1/"; fail=1; }; }

# --- run 1: one fake per verdict rule
rm -rf "$T/build"
mk nvme 'exit 0' "${CLEAN[@]}"
mk nvme_ctrlr 'exit 0' 1 1 0 3 3 2 1 10 9 1                   # rc 0 but a failed test
mk nvme_ctrlr_cmd 'exit 0' 1 1 1 3 3 3 0 10 10 0              # failed suite
mk nvme_ctrlr_ocssd_cmd 'exit 1' "${CLEAN[@]}"                # rc 1, clean summary
mk nvme_ns 'exit 0' -                                         # no summary
mk nvme_ns_cmd 'kill -SEGV $$' "${CLEAN[@]}"                  # crash after the summary
mk nvme_ns_ocssd_cmd 'cat >/dev/null; exit 0' "${CLEAN[@]}"   # reads stdin: must get EOF, not the runner's script
mk nvme_pcie 'trap "" TERM; i=0; while [ $i -lt 30 ]; do sleep 1; i=$((i+1)); done' "${CLEAN[@]}"   # hangs (30 s cap), ignores SIGTERM
#    nvme_poll_group: no binary -> MISSING
mk nvme_qpair 'exit 0' "${CLEAN[@]}"                          # sha256 differs from the fingerprint
mk nvme_quirks 'exit 0' 1 1 0 0 0 0 0 0 0 0                   # zero tests
mk nvme_tcp 'exit 0' 1 1 0 5 3 3 0 10 10 0                    # partial run (Ran < Total)
mk nvme_transport 'exit 0' "${CLEAN[@]}"                      # 3 tests, baseline says 5
for d in nvme_io_msg nvme_pcie_common nvme_fabric nvme_opal; do mk "$d" 'exit 0' "${CLEAN[@]}"; done
mk nvme_rdma 'exit 1' -                                       # outside EXPECTED: printed EXTRA, not run or counted
fp 0
sed -i 's/^sha256_nvme_qpair_ut=.*/sha256_nvme_qpair_ut=0000/' "$OUT/fingerprint.txt"
printf '%s\n' 'UT nvme PASS rc=0 suites=1/0 tests=3/3/0 asserts=10/10/0' \
  'UT nvme_transport PASS rc=0 suites=1/0/1 tests=5/5/0/5 asserts=10/10/0/10' > "$T/base.txt"
run --variant "$V" --baseline "$T/base.txt"
want_rc 1 "mixed"
for d in nvme nvme_ns_ocssd_cmd nvme_io_msg nvme_pcie_common nvme_fabric nvme_opal; do want_line "^UT $d PASS rc=0 " "pass $d"; done
for d in nvme_ctrlr nvme_ctrlr_cmd nvme_ctrlr_ocssd_cmd nvme_ns nvme_ns_cmd nvme_pcie nvme_qpair nvme_quirks nvme_tcp \
         nvme_transport; do want_line "^UT $d FAIL " "fail $d"; done
want_line '^UT nvme_poll_group MISSING$' "missing"
want_line '^UT nvme_ns FAIL rc=0 summary=none why=no_summary$' "no summary"
want_line '^UT nvme_ns_cmd FAIL rc=139 .*why=rc$' "crash after summary"
want_line '^UT nvme_rdma EXTRA' "extra"
want_line '^UT nvme_ctrlr_ocssd_cmd FAIL rc=1 ' "rc1"
want_line '^UT nvme_pcie FAIL rc=137 ' "hang killed"
want_line '^UT nvme_qpair FAIL .*sha256' "sha"
want_line '^UT nvme_transport FAIL .*baseline' "baseline"
want_line '^UT nvme_tcp FAIL .*tests=3/3/0/5' "partial shows total"
want_last '^SPDK_NVME_UT pass=6 fail=10 missing=1 n=17 failed=nvme_ctrlr,nvme_ctrlr_cmd,nvme_ctrlr_ocssd_cmd,nvme_ns,nvme_ns_cmd,nvme_pcie,nvme_poll_group,nvme_qpair,nvme_quirks,nvme_tcp,nvme_transport$' "mixed final"
run --variant "$V"                                            # no baseline: nvme_transport passes
want_rc 1 "no baseline"; want_line '^UT nvme_transport PASS ' "no baseline transport"
want_last '^SPDK_NVME_UT pass=7 fail=9 missing=1 n=17 ' "no baseline final"

# --- run-level refusals and guards
fp 2; run --variant "$V"; want_rc 1 "ut_make_rc"; want_last '^SPDK_NVME_UT_REFUSED ' "ut_make_rc last"
fp 0; sed -i '/^kind=/d' "$OUT/fingerprint.txt"; run --variant "$V"; want_rc 1 "kind"; want_last '^SPDK_NVME_UT_REFUSED ' "kind last"
rm -f "$OUT/fingerprint.txt"; run --variant "$V"; want_rc 1 "no fingerprint"; want_last '^SPDK_NVME_UT_REFUSED ' "no fp last"
fp 0; STUB_IMAGE_ID=sha256:other run --variant "$V"; want_rc 1 "image id"; want_last '^SPDK_NVME_UT_REFUSED ' "image last"
STUB_PGREP_RC=0 run --variant "$V"; want_rc 75 "campaign running"
run --variant "$V" --baseline "$T/nonexistent"; want_rc 2 "bad baseline"
run --variant ut-Bad_Name; want_rc 2 "usage"
run --variant ut-absent; want_rc 2 "no tree"

# --- run 3: everything passes (EXTRA still printed, not counted)
rm -rf "$T/build"
for d in "${EXPECTED[@]}"; do mk "$d" 'exit 0' "${CLEAN[@]}"; done
mk nvme_rdma 'exit 0' "${CLEAN[@]}"; fp 0
printf '%s\n' 'UT nvme PASS rc=0 suites=1/0 tests=2/2/0 asserts=10/10/0' \
  'UT nvme_transport PASS rc=0 suites=1/0/1 tests=3/3/0/3 asserts=10/10/0/10' > "$T/base3.txt"
run --variant "$V" --baseline "$T/base3.txt" --logs "$T/logs"
want_rc 0 "all pass"; want_line '^UT nvme_rdma EXTRA' "extra all pass"
[ "$last" = "SPDK_NVME_UT pass=17 fail=0 missing=0 n=17" ] || { echo "FAIL [all pass final] '$last'"; fail=1; }
want_line '^UT nvme_transport PASS ' "baseline equal is fine"; want_line '^UT nvme PASS ' "baseline above is fine"
[ -f "$T/logs/nvme_opal.log" ] || { echo "FAIL [logs] no per-ut log"; fail=1; }
grep -q 'STUB docker called' "$T/err" && { echo "FAIL docker used beyond image inspect"; fail=1; }
[ "$fail" -eq 0 ] && echo "test_run_spdk_nvme_ut OK"; exit "$fail"
