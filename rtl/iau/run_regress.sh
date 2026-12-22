#!/usr/bin/env bash
# IAU2 RTL regression (plan Tasks 18, 20): run_regress.sh --quick|--full [--scen-only|--rand-only] [--sim-dir DIR]
#   --quick      lint all (must, goal, small), run_unit.sh all --seeds 1-3, sim/run_inj.sh (the Task 19 fire proofs), the
#                Python tests of the scripts (rtl/iau/tests), then
#                every registered directed scenario on the must build of the C++ tile testbench (seeds 1-3 where the
#                scenario is randomized, once otherwise), plus smoke; then the rand stage: seeds 1-10 at 20,000 IOs.
#   --full       the --quick stages, with the rand stage at seeds 1-200 (20,000 IOs) plus the F12 soak, seeds 201-203 at
#                200,000 IOs and 1 % errors (V5.21; plan Task 20); then the coverage stage: the must --cov build in
#                <sim-dir>_cov, every scenario run and seeds 1-200 again, each writing a coverage.dat (and its log) to
#                results/iau_rtl/sim/cov/<basename of --sim-dir>/ (results/iau_rtl/sim/cov emptied first), then
#                cov/report.py on results/iau_rtl/sim/cov with cov/exclusions.txt (it fails while a hole is left).
#   --timeout S  per scenario run (default 600 s); exit 124 is reported as SCEN FAIL <name> seed=<n> timeout.
#   --scen-only  only the scenario stage; --rand-only only the rand stage (both build the testbench in --sim-dir, default
#                .build/iau_rtl/sim/must); --cov-only only the coverage stage (with --full); at most one of the three.
# Rand seeds run 8 at a time (xargs -P 8, under the caller's taskset -c 8-15), one log each in
# results/iau_rtl/sim/rand/<basename of --sim-dir>/, emptied before the stage (no stale seed from another run);
# a seed passes only with exit 0, "RAND PASS seed=<s> ios=<n> errors=0" and no SVA line in its log.
# Replay stage (Task 22, replay/run_replay.sh, after rand): --quick replays the generated function rows but f7_timeout (388 s of
# TIME steps alone; --full has it), exhaust, the probes and seeds 1-5 at 1,000 IOs (seed 5 timed), at least 15,000 records;
# --full the whole set, --capture --gen --all (seeds 1-50 at 5,000 IOs and the testbed captures, at least 1,000,000 records);
# outputs results/iau_rtl/replay/regress_{quick,full}_<basename of --sim-dir>/ (its tile tb build log <sim-dir>.replay_build.log);
# a --timeout given here is also each replayer's (else run_replay.sh's 7,200 s); it passes only with REPLAY PASS (mismatches=0).
#   --clean-tree run everything from a fresh `git archive HEAD` export (Gate 5, V5.2) in .build/iau_rtl/clean/<short-hash>: rtl/iau,
#                spdk/include, spdk/lib/nvmf/vfio_user_iau2* and vfio_user_text_pad.h (the capture replay builds vfio_user_iau2.c), tests/realcore;
#                ASAP7_DIR is made absolute (default <repo>/.build/asap7); every build and result dir lies inside the export.
#                Refused when those paths are dirty in the working tree, unless --allow-dirty (the export is then HEAD, not the tree).
#   --replay     only the replay stage (excludes --scen-only, --rand-only, --cov-only).
# Prints REGRESS PASS, or REGRESS FAIL <what> and exits nonzero. The exhaustive check (Task 23) is no stage: its seven
# configurations take about 2 h each, so it is its own command (rtl/iau/exh/build.sh, then exh --config E1|E1b|E2..E6 and
# exh --seed e1_resend|e5_reset|e6_cp6); the flag is accepted and says so.
#   --repro list|<id>|<group>|all [--from-results]  the results table (plan Task 29, S6.15; rtl/iau/repro.py): list the ids with
#                their groups and estimated wall; else rerun each named group's producing step once and print
#                REPRO <id> <value> <unit> source=<file>, or with --from-results only extract from the stored result files.
set -uo pipefail
cd "$(dirname "$0")/../.."
# before the guard: --from-results and list run nothing; repro.py sources the guard before any rerun
[ "${1:-}" = --repro ] && { shift; exec python3 -I rtl/iau/repro.py "$@"; }
source rtl/iau/scripts/guard.sh
usage() { echo "usage: $0 --quick|--full [--scen-only|--rand-only|--cov-only] [--sim-dir DIR] [--timeout SECONDS] [--replay|--exhaustive] [--clean-tree [--allow-dirty]] | --repro list|<id>|<group>|all [--from-results]" >&2; exit 2; }
CLEAN_PATHS=(rtl/iau spdk/include spdk/lib/nvmf/vfio_user_iau2.c spdk/lib/nvmf/vfio_user_iau2.h spdk/lib/nvmf/vfio_user_iau2_core.c spdk/lib/nvmf/vfio_user_iau2_core.h spdk/lib/nvmf/vfio_user_text_pad.h tests/realcore)
clean=0; allow_dirty=0; args=("$@")
for a in "$@"; do case $a in --clean-tree) clean=1 ;; --allow-dirty) allow_dirty=1 ;; esac; done
if [ "$clean" = 1 ] && [ -z "${IAU2_IN_CLEAN:-}" ]; then
    repo=$PWD
    [ "$allow_dirty" = 1 ] || [ -z "$(git status --porcelain -- "${CLEAN_PATHS[@]}")" ] || { echo "REFUSED: --clean-tree with a dirty tree under the exported paths (commit, or --allow-dirty)" >&2; exit 2; }
    hash=$(git rev-parse --short HEAD); ex=$repo/.build/iau_rtl/clean/$hash
    rm -rf "$ex"; mkdir -p "$ex"
    git archive HEAD -- "${CLEAN_PATHS[@]}" | tar -x -C "$ex" || { echo "REGRESS FAIL export" >&2; exit 1; }
    echo "REGRESS clean-tree: HEAD $hash exported to $ex ($(find "$ex" -type f | wc -l) files)"
    rest=(); for a in "$@"; do case $a in --clean-tree|--allow-dirty) ;; *) rest+=("$a") ;; esac; done
    cd "$ex" && mkdir -p .build/iau_rtl results
    IAU2_IN_CLEAN=1 ASAP7_DIR=${ASAP7_DIR:-$repo/.build/asap7} exec bash rtl/iau/run_regress.sh "${rest[@]}"
fi
quick=0; full=0; scen_only=0; rand_only=0; cov_only=0; replay_only=0; sim=.build/iau_rtl/sim/must; TMO=600; tmo_set=0
while [ $# -gt 0 ]; do
    case $1 in
        --quick) quick=1; shift ;;
        --full) full=1; quick=1; shift ;;
        --scen-only) scen_only=1; shift ;;
        --rand-only) rand_only=1; shift ;;
        --cov-only) cov_only=1; shift ;;
        --sim-dir) [ $# -ge 2 ] || usage; sim=$2; shift 2 ;;
        --timeout) [ $# -ge 2 ] || usage; TMO=$2; tmo_set=1; shift 2 ;;
        --replay) replay_only=1; shift ;;
        --clean-tree|--allow-dirty) shift ;;
        --exhaustive) echo "exhaustive check: its own command, rtl/iau/exh (Task 23, about 2 h per configuration)"; shift ;;
        *) usage ;;
    esac
done
[ "$quick" = 1 ] || usage
[ $((scen_only + rand_only + cov_only + replay_only)) -le 1 ] || { echo "--scen-only, --rand-only, --cov-only and --replay exclude each other" >&2; usage; }
[ "$cov_only" = 0 ] || [ "$full" = 1 ] || { echo "--cov-only needs --full" >&2; usage; }
only=$((scen_only + rand_only + cov_only + replay_only))
rname=$(basename "$sim")
case $rname in ''|.|..|/) echo "--sim-dir needs a named directory" >&2; usage ;; esac
fail() { echo "REGRESS FAIL $*"; exit 1; }

if [ "$only" = 0 ]; then
    for b in must goal small; do
        bash rtl/iau/run_lint.sh all --build "$b" > ".build/iau_rtl/regress_lint_$b.log" 2>&1 || fail "lint all --build $b (.build/iau_rtl/regress_lint_$b.log)"
        echo "lint all --build $b: $(grep -c '^LINT PASS' ".build/iau_rtl/regress_lint_$b.log") modules pass"
    done
    bash rtl/iau/run_unit.sh all --seeds 1-3 > .build/iau_rtl/regress_unit.log 2>&1 || fail "unit all (.build/iau_rtl/regress_unit.log)"
    echo "unit all: $(grep -c '^TB PASS' .build/iau_rtl/regress_unit.log) passes"
    bash rtl/iau/sim/run_inj.sh > .build/iau_rtl/regress_inj.log 2>&1 || fail "inj (.build/iau_rtl/regress_inj.log)"
    echo "inj: $(tail -1 .build/iau_rtl/regress_inj.log)"
    python3 -I -m unittest discover -s rtl/iau/tests > .build/iau_rtl/regress_tests.log 2>&1 || fail "tests (.build/iau_rtl/regress_tests.log)"
    echo "tests: $(grep -E '^Ran ' .build/iau_rtl/regress_tests.log) $(tail -1 .build/iau_rtl/regress_tests.log)"
fi

mkdir -p "$sim" results/iau_rtl/sim
listf=rtl/iau/sim/scen.list
# scen_runs TB COVDIR: every registered scenario (seeds 1-3 or once) plus smoke; with COVDIR each run writes
# COVDIR/scen_<name>_s<seed>.{dat,log}, else its log is results/iau_rtl/sim/regress_<name>_s<seed>.log; SCEN_N = the runs
SCEN_N=0
scen_runs() {
    local tb=$1 cdir=$2 n=0 want=1 name seeds nseeds s log rc line cflag  # want: smoke
    while read -r name seeds; do
        [ "$seeds" = 3 ] && want=$((want + 3)) || want=$((want + 1))
    done < <(grep -vE '^\s*(#|$)' "$listf")
    while read -r name seeds; do
        nseeds=1; [ "$seeds" = 3 ] && nseeds=3
        for s in $(seq 1 "$nseeds"); do
            log="results/iau_rtl/sim/regress_${name}_s$s.log"; cflag=()
            [ -n "$cdir" ] && log="$cdir/scen_${name}_s$s.log" && cflag=(--cov-file "$cdir/scen_${name}_s$s.dat")
            rc=0
            timeout "$TMO" "$tb" --mode scen --scen "$name" --seed "$s" "${cflag[@]}" > "$log" 2>&1 || rc=$?
            if [ "$rc" = 124 ]; then
                echo "SCEN FAIL $name seed=$s timeout (${TMO}s, $log)"
                fail "scenario $name seed $s timed out"
            fi
            line=$(grep -E '^SCEN (PASS|FAIL)' "$log" | tail -1)
            echo "${line:-SCEN FAIL $name seed=$s (no summary, rc=$rc)}"
            [ "$rc" = 0 ] && echo "$line" | grep -q '^SCEN PASS' || fail "scenario $name seed $s ($log)"
            grep -qE '^%Error|Assertion failed|SVA assertion' "$log" && fail "SVA firing in $log"
            n=$((n + 1))
        done
    done < <(grep -vE '^\s*(#|$)' "$listf"; echo "smoke 1")
    echo "scenarios${cdir:+ (coverage)}: $n runs (expected $want from $listf)"
    [ "$n" = "$want" ] || fail "scenario runs $n, expected $want"
    SCEN_N=$n
}
# ---- rand stage (Task 20): a job file of "<seed> <ios> <timeout s> [tile_tb flags]" lines, 8 seeds at a time
# rand_jobs JOBS TB DIR: logs DIR/rand_s<seed>.log (DIR emptied by the caller)
rand_jobs() {
    local jobs=$1 tb=$2 dir=$3 t0=$SECONDS bad=0 n=0 s ios tmo rest log line rc
    # shellcheck disable=SC2016
    xargs -P 8 -L 1 bash -c 'tb=$1 d=$2 s=$3 n=$4 t=$5; shift 5
        timeout "$t" "$tb" --mode rand --seed "$s" --ios "$n" "$@" > "$d/rand_s$s.log" 2>&1; echo "rc=$?" >> "$d/rand_s$s.log"' \
        _ "$tb" "$dir" < "$jobs"
    while read -r s ios tmo rest; do
        log=$dir/rand_s$s.log
        n=$((n + 1))
        line=$(grep -E '^RAND (PASS|FAIL) ' "$log" 2>/dev/null | tail -1)
        rc=$(sed -n 's/^rc=//p' "$log" 2>/dev/null | tail -1)
        if [ "$rc" = 0 ] && echo "$line" | grep -qE "^RAND PASS seed=$s ios=$ios errors=0( |\$)" && ! grep -qE '^%Error|Assertion failed|SVA assertion' "$log"; then
            continue
        fi
        [ "$rc" = 124 ] && line="timeout after ${tmo} s"
        echo "RAND FAIL seed=$s rc=${rc:-missing} ${line:-no RAND line (crash or missing log)} ($log)"
        bad=$((bad + 1))
    done < "$jobs"
    echo "rand: $((n - bad)) of $n seeds RAND PASS (seeds $(cut -d' ' -f1 "$jobs" | sort -n | sed -n '1p;$p' | paste -sd- -), wall $((SECONDS - t0)) s, logs $dir)"
    [ "$bad" = 0 ] || fail "rand: $bad of $n seeds failed"
}

if [ "$cov_only" = 0 ] && [ "$replay_only" = 0 ]; then
bash rtl/iau/sim/build.sh --build must --out "$sim" > "$sim.build.log" 2>&1 || fail "testbench build ($sim.build.log)"
tb="$sim/tile_tb"
# the registered set must equal the checked-in list (a --list that fails, or differs, fails the regression)
rc=0; "$tb" --list > "$sim.list" 2> "$sim.list.err" || rc=$?
if [ "$rc" != 0 ]; then
    cat "$sim.list" "$sim.list.err"
    fail "tile_tb --list exited $rc (output above)"
fi
if [ "$rand_only" = 0 ]; then
# names and seeds: scen.list seeds 3 = a randomized scenario (--list 1), 1 = deterministic (--list 0)
want_sorted=$(grep -vE '^\s*(#|$)' "$listf" | awk '{print $1 ":" ($2 == 3 ? 1 : 0)}' | sort)
have_sorted=$(awk '{print $1 ":" $2}' "$sim.list" | sort)
miss=$(comm -23 <(echo "$want_sorted") <(echo "$have_sorted") | tr '\n' ' ')
extra=$(comm -13 <(echo "$want_sorted") <(echo "$have_sorted") | tr '\n' ' ')
[ -z "$miss$extra" ] || fail "tile_tb --list differs from $listf (name:randomized): in the list only: ${miss:-none} in the testbench only: ${extra:-none}"
scen_runs "$tb" ""
fi

if [ "$scen_only" = 0 ]; then
    rdir=results/iau_rtl/sim/rand/$rname
    rm -rf "$rdir" && mkdir -p "$rdir"
    jobs=$sim.rand_jobs
    : > "$jobs"
    if [ "$full" = 1 ]; then
        # F12 soak first (the longest jobs); timeouts about 10 x the longest dev-pass seed (166 s at 20,000 IOs, 6.2 M cycles soak)
        for s in 201 202 203; do echo "$s 200000 7200 --err-pct 1" >> "$jobs"; done
        seq 1 200 | sed 's/$/ 20000 1800/' >> "$jobs"
    else
        seq 1 10 | sed 's/$/ 20000 1800/' >> "$jobs"
    fi
    rand_jobs "$jobs" "$tb" "$rdir"
fi
fi

# ---- replay stage (Task 22): C model against the RTL on generated and (--full) captured traces
if [ "$scen_only" = 0 ] && [ "$rand_only" = 0 ] && [ "$cov_only" = 0 ]; then
    if [ "$full" = 1 ]; then
        mode=full; rargs=(--capture --gen --all --min-records 1000000)
    else
        mode=quick; rargs=(--gen --all --seeds 1-5 --ios 1000 --drop f7_timeout --min-records 15000)
    fi
    [ "$tmo_set" = 0 ] || rargs+=(--timeout "$TMO")
    rpd=results/iau_rtl/replay/regress_${mode}_$rname
    mkdir -p results/iau_rtl/replay
    t0=$SECONDS
    bash rtl/iau/replay/run_replay.sh "${rargs[@]}" --dir "$rpd" --sim-dir "$sim" > "$rpd.log" 2>&1
    rc=$?
    line=$(grep -E '^REPLAY (PASS|FAIL)' "$rpd.log" | tail -1)
    echo "replay ($mode): ${line:-no REPLAY line (rc=$rc)}, wall $((SECONDS - t0)) s, log $rpd.log"
    [ "$rc" = 0 ] && echo "$line" | grep -q '^REPLAY PASS' || fail "replay ($rpd.log)"
fi

# ---- coverage stage (Task 20b, --full): the must --cov build, all scenario runs and seeds 1-200 with a coverage.dat each
if [ "$full" = 1 ] && [ "$scen_only" = 0 ] && [ "$rand_only" = 0 ] && [ "$replay_only" = 0 ]; then
    csim=${sim}_cov
    cdir=results/iau_rtl/sim/cov/$rname
    mkdir -p "$csim"
    bash rtl/iau/sim/build.sh --build must --cov --out "$csim" > "$csim.build.log" 2>&1 || fail "coverage build ($csim.build.log)"
    rm -rf results/iau_rtl/sim/cov && mkdir -p "$cdir"
    t0=$SECONDS
    scen_runs "$csim/tile_tb" "$cdir"
    jobs=$csim.rand_jobs
    # same 1,800 s timeout: the --cov build ran seed 1 in 89 s against 49 s (1.8 x, Task 20b)
    for s in $(seq 1 200); do echo "$s 20000 1800 --cov-file $cdir/rand_s$s.dat"; done > "$jobs"
    rand_jobs "$jobs" "$csim/tile_tb" "$cdir"
    python3 -I rtl/iau/cov/report.py results/iau_rtl/sim/cov --exclusions rtl/iau/cov/exclusions.txt \
        --expect-files $((SCEN_N + $(wc -l < "$jobs"))) > "$cdir.report.txt" 2>&1
    rc=$?
    grep -E '^(LINE|BLOCK|TOGGLE|EXPR|COVER|COV) ' "$cdir.report.txt"
    echo "coverage stage: wall $((SECONDS - t0)) s, report $cdir.report.txt"
    case $rc in
        0) ;;
        1) fail "coverage holes ($cdir.report.txt)" ;;
        2) fail "coverage report: bad input, COV ERROR above ($cdir.report.txt)" ;;
        *) fail "coverage report crashed (rc=$rc, traceback in $cdir.report.txt)" ;;
    esac
fi
echo "REGRESS PASS"
