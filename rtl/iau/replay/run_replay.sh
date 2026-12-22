#!/usr/bin/env bash
# Trace replay against the testbed C model (plan Task 22): run_replay.sh [--gen] [--capture] [--all] [--seeds A-B] [--ios N]
#   [--drop NAME[,NAME]] [--dir DIR] [--sim-dir DIR] [--timeout S] [--min-records N]
#   --gen      write the traces (replay/gen_trace.py: function rows, exhaust, probes, random seeds A-B, default 1-50, of --ios
#              IOs, default 5,000) into DIR/traces (default results/iau_rtl/replay), emptied first
#   --capture  the testbed's own streams (Task 22b): tests/realcore/test_iau2_{glue,drive}.c built with replay/capture.c and
#              the -Wl,--wrap= list WRAPS (no change under spdk/ or tests/), run with the CAPTURE_* picks below; every picked
#              instance becomes DIR/traces/cap_<name>.trace (old cap_* traces removed first), the logs DIR/capture/; each pick
#              must be its case (CAP_CASE: the instance's cfg, and the case's own output line after its CAPTURE_INSTANCE mark)
#   --drop     remove those generated traces before the run (run_regress.sh --quick: f7_timeout, its 388 s of TIME steps);
#              needs --gen
#   --all      check every DIR/traces/*.trace (cmp_replay.py --check), build replay/model_replay.c on the testbed C model
#              (spdk/lib/nvmf/vfio_user_iau2_core.c, unchanged) and the must tile tb (sim/build.sh into --sim-dir, default
#              .build/iau_rtl/sim/replay); replay every trace through both, 8 at a time, each under timeout --timeout S
#              (default 7200), outputs DIR/out/<name>.{model,rtl}.{out,log,rc} (rc: the exit code); then cmp_replay.py
#              prints REPLAY PASS|FAIL traces=<n> records=<r> cmds=<c> lst=<l> cnt=<k> attributed=<a> mismatches=<m>
#              excluded=<x> wall=<s> (exit 0 only with PASS; a replayer exit code other than 0 fails its trace; PASS needs at
#              least --min-records records, default 1,000,000 with --capture --gen, else 0). Captured traces (cap_*) are
#              judged by their own last line (capture.c, so a run without --capture judges stale ones alike): INVALID fails
#              the run, DEVIATION (design.md 8) is excluded by name and not replayed; "# S3 queue <q> k <k>" lines (the
#              testbed's wrong SGL lists) make it run with --sb-tolerate S3, and the RTL replay's S3 failures must name
#              exactly those commands; with captured traces at least one run_threads stream (cap_drive_t*) must be compared
# EXCLUDE names every trace left out of the compare with its deviation (design.md 8, RTL against the C model); TOLERATE every
# probe trace whose bench scoreboard class (S2, S3) the RTL replay tolerates (tile_tb --sb-tolerate; that class must fire),
# for that trace only. A name of either list that is no trace fails the run.
set -uo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
usage() { echo "usage: $0 [--gen] [--capture] [--all] [--seeds A-B] [--ios N] [--drop NAME[,NAME]] [--dir DIR] [--sim-dir DIR] [--timeout S]" >&2; exit 2; }
gen=0; all=0; cap=0; seeds=1-50; ios=5000; drop=""; dir=results/iau_rtl/replay; sim=.build/iau_rtl/sim/replay; TMO=7200; minrec=""
# "name=deviation"; the generator keeps clear of design.md's listed deviations (PT_N bound, SHUTDOWN, queue STATE: gen_trace.py rules)
EXCLUDE=("f8_abort_batch=D-RC-17 announce timing: an ABORT behind its own IOs in one batch; C announces after the glue's fetch pass, the RTL per admission")
# "name=classes=why": bench scoreboard limits the probe traces show (gen_trace.py header rules); records and commands compare
TOLERATE=("probe_pt_rewrite=S2,S3=the scoreboard expects the pass-through command from the page as the drive reads it (S3) and so has no IO for its completion (S2); the tile sends the 64 bytes intake read"
          "probe_orphan_resend=S3=the scoreboard released the orphan at its core's DETACH and matches no IO to its RETRY_ALL resend")
# capture picks per test: "<instance ordinal>:<name>[:<max IOs>]" (DIR/capture/<test>.capture.log lists every instance and its
# cfg). drive: 4 run_ops, 5-9 run_threads (1, 2, 3 engine threads, then 2 and 3 at the exact slot limit); glue: 1 run_mailbox,
# 19-22 run_io (1, 2, 3 threads, 2 with CLDEMOTE), the first 250,000 of their 1,000,000 IOs each (1,000,000 records without
# the run_threads streams); a pass-through beyond PT_N held is left out of the trace (capture.c, D-RC-9)
declare -A CAP_PICK=([drive]="4:drive_ops,5:drive_t1,6:drive_t2,7:drive_t3,8:drive_t2_exact,9:drive_t3_exact"
                     [glue]="1:glue_mailbox,19:glue_io_t1:250000,20:glue_io_t2:250000,21:glue_io_t3:250000,22:glue_io_t2_cld:250000")
# each pick's case: "<INSTANCE cfg>|<ERE of a line the case prints after its CAPTURE_INSTANCE mark, before the next>" (empty:
# the case prints none; its cfg alone tells it from its neighbours)
C1="cores 1 guar 256 drives 2 qpd 2 pos 512 hold 128 tick 60000000000"; C2="cores 2 guar 256 drives 2 qpd 2 pos 512 hold 128 tick 60000000000"
C3="cores 1 guar 384 drives 2 qpd 2 pos 512 hold 128 tick 60000000000"
declare -A CAP_CASE=([drive_ops]="slots 64 cores 1 guar 64 drives 1 qpd 2 pos 512 hold 0 tick 0 roles 2|^drive ops="
    [drive_t1]="slots 16384 $C1 roles 2|^drive threads=1 slots=16384 " [drive_t2]="slots 16384 $C1 roles 2|^drive threads=2 slots=16384 "
    [drive_t3]="slots 16384 $C1 roles 3|^drive threads=3 slots=16384 " [drive_t2_exact]="slots 384 $C3 roles 2|^drive threads=2 slots=384 "
    [drive_t3_exact]="slots 384 $C3 roles 3|^drive threads=3 slots=384 "
    [glue_mailbox]="slots 1024 cores 1 guar 256 drives 1 qpd 2 pos 512 hold 0 tick 0 roles 2|"
    [glue_io_t1]="slots 16384 $C2 roles 2|^glue threads=1 cldemote=0 " [glue_io_t2]="slots 16384 $C2 roles 2|^glue threads=2 cldemote=0 "
    [glue_io_t3]="slots 16384 $C2 roles 3|^glue threads=3 cldemote=0 " [glue_io_t2_cld]="slots 16384 $C2 roles 2|^glue threads=2 cldemote=1 ")
WRAPS=(iau2_admit iau2_reject_push iau2_drive_read_sq iau2_drive_read_list iau2_drive_write_cpl iau2_watchdog iau2_line_ready
       iau2_control_poll iau2_drive_attach)
while [ $# -gt 0 ]; do
    case $1 in
        --gen) gen=1; shift ;;
        --all) all=1; shift ;;
        --capture) cap=1; shift ;;
        --seeds) [ $# -ge 2 ] || usage; seeds=$2; shift 2 ;;
        --ios) [ $# -ge 2 ] || usage; ios=$2; shift 2 ;;
        --drop) [ $# -ge 2 ] || usage; drop=$2; shift 2 ;;
        --dir) [ $# -ge 2 ] || usage; dir=$2; shift 2 ;;
        --sim-dir) [ $# -ge 2 ] || usage; sim=$2; shift 2 ;;
        --timeout) [ $# -ge 2 ] || usage; TMO=$2; shift 2 ;;
        --min-records) [ $# -ge 2 ] || usage; minrec=$2; shift 2 ;;
        *) usage ;;
    esac
done
[ $((gen + all + cap)) -ge 1 ] || usage
[ -z "$drop" ] || [ "$gen" = 1 ] || { echo "--drop needs --gen" >&2; usage; }
[ -n "$minrec" ] || { [ "$cap" = 1 ] && [ "$gen" = 1 ] && minrec=1000000 || minrec=0; }
fail() { echo "REPLAY FAIL $*"; exit 1; }
tr=$dir/traces; out=$dir/out; cdir=$dir/capture
if [ "$gen" = 1 ]; then
    rm -rf "$tr" && mkdir -p "$tr"
    python3 -I rtl/iau/replay/gen_trace.py --out "$tr" --func --seeds "$seeds" --ios "$ios" || fail "gen_trace.py"
    for n in ${drop//,/ }; do
        [ -f "$tr/$n.trace" ] || fail "--drop names no generated trace: $n"
        rm "$tr/$n.trace"
    done
fi
if [ "$cap" = 1 ]; then
    mkdir -p "$tr" .build/iau_rtl/replay/cap
    rm -rf "$cdir" "$tr"/cap_*.trace && mkdir -p "$cdir"
    wl=$(printf ',--wrap=%s' "${WRAPS[@]}")
    for t in drive glue; do
        # as tests/realcore/run_c_tests.sh builds iau2glue / iau2drive (-O2), plus the capture object and the wraps
        gcc -std=gnu11 -D_GNU_SOURCE -Wall -Wextra -Werror -O2 -I spdk/include -I spdk/lib/nvmf -I rtl/iau/layout \
            spdk/lib/nvmf/vfio_user_iau2_core.c spdk/lib/nvmf/vfio_user_iau2.c "tests/realcore/test_iau2_$t.c" \
            rtl/iau/replay/capture.c "-Wl,${wl#,}" -o ".build/iau_rtl/replay/cap/test_iau2_$t" 2> "$cdir/$t.build.log" ||
            fail "capture build of test_iau2_$t ($cdir/$t.build.log)"
        CAPTURE_DIR=$tr CAPTURE_TAG=$t CAPTURE_PICK=${CAP_PICK[$t]} timeout "$TMO" ".build/iau_rtl/replay/cap/test_iau2_$t" \
            > "$cdir/$t.out" 2>&1
        rc=$?
        [ "$rc" = 0 ] && grep -q "^test_iau2_$t: ALL PASS" "$cdir/$t.out" || fail "test_iau2_$t under capture rc=$rc ($cdir/$t.out)"
        mv "$tr/$t.capture.log" "$cdir/"
        for p in ${CAP_PICK[$t]//,/ }; do
            o=${p%%:*}; nm=$(echo "$p" | cut -d: -f2); n=cap_$nm
            line=$(grep "^CAPTURE $n " "$cdir/$t.capture.log") || fail "no capture of $n ($cdir/$t.capture.log)"
            echo "REPLAY CAPTURED ${line#CAPTURE }"
            want=${CAP_CASE[$nm]:-}
            [ -n "$want" ] || fail "CAP_CASE has no entry for $nm"
            grep -qxF "INSTANCE $t $o cfg=${want%%|*} pick $n" "$cdir/$t.capture.log" ||
                fail "pick $o:$nm is not that case: $(grep "^INSTANCE $t $o " "$cdir/$t.capture.log"), want cfg=${want%%|*}"
            re=${want#*|}
            if [ -n "$re" ]; then
                awk -v o="$o" '/^CAPTURE_INSTANCE /{on = ($2 == o); next} on' "$cdir/$t.out" | grep -qE "$re" ||
                    fail "pick $o:$nm is not that case: no line /$re/ after CAPTURE_INSTANCE $o in $cdir/$t.out"
            fi
        done
    done
fi
[ "$all" = 1 ] || exit 0
ls "$tr"/*.trace > /dev/null 2>&1 || fail "no traces in $tr (run --gen or --capture)"
python3 -I rtl/iau/replay/cmp_replay.py --traces "$tr" --check | tail -3
[ "${PIPESTATUS[0]}" = 0 ] || fail "malformed traces in $tr (cmp_replay.py --check)"
skip=" "   # captured DEVIATION traces: excluded, not replayed
tol=""     # name=classes for tile_tb --sb-tolerate
declare -A S3N=()  # captured trace -> wrong SGL lists the RTL replay's S3 failures must name
ncap=0; nthr=0
for f in "$tr"/cap_*.trace; do
    [ -e "$f" ] || continue
    n=$(basename "$f" .trace); ncap=$((ncap + 1))
    last=$(tail -1 "$f")
    case $last in
        "# CAPTURE OK "*) ;;
        "# CAPTURE DEVIATION "*) EXCLUDE+=("$n=${last#* why=}"); skip+="$n "; continue ;;
        *) fail "capture $n: ${last:-no last line} ($f)" ;;
    esac
    case $n in cap_drive_t*) nthr=$((nthr + 1)) ;; esac
    k=$(grep -c '^# S3 ' "$f")
    if [ "$k" -gt 0 ]; then
        S3N[$n]=$k
        tol+=" $n=S3"
        echo "REPLAY TOLERATED $n S3 x$k the testbed's wrong SGL lists (its drive answers them with an error): the bench SSD flags each, by command"
    fi
done
[ "$ncap" = 0 ] || [ "$nthr" -gt 0 ] || fail "no run_threads stream (cap_drive_t*) is compared"
for x in "${TOLERATE[@]}"; do
    n=${x%%=*}; r=${x#*=}
    [ -f "$tr/$n.trace" ] || fail "TOLERATE names no trace: $n"
    echo "REPLAY TOLERATED $n ${r%%=*} ${r#*=}"
    tol+=" $n=${r%%=*}"
done
mkdir -p .build/iau_rtl/replay "$(dirname "$sim")"
gcc -std=gnu11 -D_GNU_SOURCE -Wall -Wextra -Werror -O2 -I spdk/include -I spdk/lib/nvmf -I rtl/iau/layout \
    rtl/iau/replay/model_replay.c spdk/lib/nvmf/vfio_user_iau2_core.c -o .build/iau_rtl/replay/model_replay || fail "model_replay build"
bash rtl/iau/sim/build.sh --build must --out "$sim" > "$sim.replay_build.log" 2>&1 || fail "tile tb build ($sim.replay_build.log)"
rm -rf "$out" && mkdir -p "$out"
t0=$SECONDS
# biggest traces first: the long ones start early
ls -S "$tr"/*.trace | xargs -P 8 -I{} bash -c 'f=$1; n=$(basename "$f" .trace); o=$2/$n; st=""
    case "$6" in *" $n "*) exit 0 ;; esac
    for x in $5; do [ "${x%%=*}" = "$n" ] && st="--sb-tolerate ${x#*=}"; done
    timeout "$4" .build/iau_rtl/replay/model_replay "$f" "$o.model.out" 2> "$o.model.log"; echo $? > "$o.model.rc"
    timeout "$4" "$3" --mode replay --trace "$f" --out "$o.rtl.out" $st > "$o.rtl.log" 2>&1; echo $? > "$o.rtl.rc"' \
    _ {} "$out" "$sim/tile_tb" "$TMO" "$tol" "$skip"
wall=$((SECONDS - t0))
echo "replay: $(ls "$tr"/*.trace | wc -l) traces, $(echo $skip | wc -w) not replayed (excluded captures), wall $wall s, outputs $out"
for n in "${!S3N[@]}"; do  # a captured trace's S3 failures are exactly its wrong SGL lists, by command (queue, k)
    got=$(grep -o 'tolerated: .*' "$out/$n.rtl.log" 2>/dev/null | grep -o 'S3=[0-9]*' | cut -d= -f2)
    want=$(grep -o '^# S3 queue [0-9]* k [0-9]*' "$tr/$n.trace" | cut -d' ' -f3- | sort)
    seen=$(grep -o '^SB S3 @[0-9]*: queue [0-9]* k [0-9]*' "$out/$n.rtl.log" 2>/dev/null | sed 's/^SB S3 @[0-9]*: //' | sort)
    [ "${got:-none}" = "${S3N[$n]}" ] && [ "$want" = "$seen" ] ||
        fail "$n: tolerated S3 failures ${got:-none} are not its ${S3N[$n]} wrong SGL lists: $(diff <(echo "$want") <(echo "$seen") | grep '^[<>]' | head -4 | tr '\n' ' ')($out/$n.rtl.log)"
done
xa=(); for x in "${EXCLUDE[@]}"; do xa+=(--exclude "$x"); done
python3 -I rtl/iau/replay/cmp_replay.py --traces "$tr" --out "$out" --wall "$wall" --min-records "$minrec" "${xa[@]}"
