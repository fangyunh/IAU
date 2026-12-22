#!/bin/bash
# P&R runner (plan 2026-12-02 section 8): run_pnr.sh --tag pnr_<t> --netlist <syn tag> --top <m> --period <ps>
#   [--to prep|floorplan|place|cts|route|finish] [--resume] [--levers <file>]
# prep (Task 3): legal LEFs, netlist prep, prep LEC, OpenROAD link check -> prep.pass; runs first whenever prep.pass is absent;
# refused on a tag that already ran a later target (use a fresh tag).
# Later targets (Task 4): --netlist/--period/--top must match the prep; --levers only a file under rtl/iau/pnr/levers/
# (recorded relative to the repo). Without --resume every output but the prep's is deleted, the floorplan (floorplan.py) is
# rebuilt, the ORFS dirs of <work> start empty and <work>/levers.id records the levers and a sha of the flow files make
# reads before make starts; --resume keeps them and must match levers.id. ORFS make <target> in the pinned image; outputs
# copied to results/iau_rtl/pnr/<tag>/; after finish export.tcl; TARGET line in rtl_sha.txt; PNR line (summary.py) in
# pnr.pass on rc 0 (then, after finish, the symlink results/iau_rtl/syn/<tag> -> ../pnr/<tag>), else in pnr.fail (no
# pnr.pass, no symlink); a finish passes only with every PNR key, routed.spef and netlist.v. One runner per tag
# (<work>/run.lock, exit 75 when held). Containers write only into the work dir; run_pnr.sh copies from there to results.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); source "$ROOT/rtl/iau/scripts/guard.sh"
IMG=openroad/orfs@sha256:e979db8b56ed03b9a3c1407e9e6d2aae6b63a670193778676ff004b7ab446301
tag= net= top= period= to=prep resume= levers=
while [ $# -gt 0 ]; do case $1 in
  --tag) tag=$2; shift 2;; --netlist) net=$2; shift 2;; --top) top=$2; shift 2;;
  --period) period=$2; shift 2;; --to) to=$2; shift 2;; --resume) resume=1; shift;; --levers) levers=$2; shift 2;;
  *) echo "run_pnr.sh: unsupported argument $1" >&2; exit 64;; esac; done
[ -n "$tag" ] && [ -n "$net" ] && [ -n "$top" ] && [ -n "$period" ] || {
  echo "usage: run_pnr.sh --tag pnr_T --netlist SYN --top M --period PS [--to prep|floorplan|place|cts|route|finish] [--resume] [--levers F]" >&2; exit 64; }
[[ $tag =~ ^pnr_[A-Za-z0-9._-]+$ ]] || { echo "run_pnr.sh: P&R tags start with pnr_" >&2; exit 64; }
[[ $to =~ ^(prep|floorplan|place|cts|route|finish)$ ]] || { echo "run_pnr.sh: unknown stage $to" >&2; exit 64; }
# levers only from the repo's lever dir (plan file map): the run rebuilds from the repo, flow_dirty counts the file
if [ -n "$levers" ]; then ld=$(realpath "$ROOT/rtl/iau/pnr/levers" 2>/dev/null || echo /nonexistent); levers=$(realpath -m "$levers")
  [[ $levers == "$ld"/* && -f $levers ]] || { echo "run_pnr.sh: --levers must be a file under rtl/iau/pnr/levers/" >&2; exit 64; }
  levers=rtl/iau/pnr/levers/${levers#"$ld"/}; fi
lv=none; [ -z "$levers" ] || lv="$levers@$(sha256sum "$ROOT/$levers" | cut -c1-16)"  # path and content, TARGET line
# floorplan levers (Task 6): `export IAU2_FP_CHANNEL = <um>` -> floorplan.py --channel, `export IAU2_FP_GROWTH = <f>` -> --growth;
# any other line naming them (:=, override, no export, a trailing comment) or another IAU2_FP_* name (a misspelling) is
# refused: make would take it, floorplan.py not
chan=0 grow=0.15
if [ -n "$levers" ]; then
  bad=$(grep -vE '^[[:space:]]*#' "$ROOT/$levers" | grep -E 'IAU2_FP_' \
    | grep -vE '^export IAU2_FP_(CHANNEL|GROWTH) *= *[0-9.]+ *$' || true)
  [ -z "$bad" ] || { echo "run_pnr.sh: $levers: write a floorplan lever as 'export IAU2_FP_<CHANNEL|GROWTH> = <num>': $bad" >&2; exit 64; }
  chan=$(sed -n 's/^export IAU2_FP_CHANNEL *= *\([0-9.]*\) *$/\1/p' "$ROOT/$levers" | tail -1)
  grow=$(sed -n 's/^export IAU2_FP_GROWTH *= *\([0-9.]*\) *$/\1/p' "$ROOT/$levers" | tail -1); fi
SYN=$ROOT/results/iau_rtl/syn/$net/netlist.v; W=$ROOT/.build/iau2_pnr/$tag; R=$ROOT/results/iau_rtl/pnr/$tag; A=$ROOT/.build/asap7
LINK=$ROOT/results/iau_rtl/syn/$tag
# the commit and uncommitted flow scripts (rtl/iau/{pnr,syn}) at run start: provenance of every prep and TARGET line
fdirty=$(git -C "$ROOT" status --porcelain -- rtl/iau/pnr rtl/iau/syn | wc -l); head=$(git -C "$ROOT" rev-parse --short HEAD)
# the finish step replaces syn/<tag> by a symlink: never over a real synthesis result
if [ -e "$LINK" ] && [ ! -L "$LINK" ]; then echo "run_pnr.sh: $LINK is a real directory, refusing tag $tag" >&2; exit 64; fi
mkdir -p "$W" "$R"; cd "$ROOT"
# one runner per tag: a second make in the same work dir (or a new run's rm -rf) would mix or delete the outputs
exec 9> "$W/run.lock"
flock -n 9 || { echo "run_pnr.sh: another run_pnr.sh holds $W/run.lock" >&2; exit 75; }
dk() { docker run --rm --name "iau2pnr_${tag}_$1" --cpuset-cpus 8-15 -u "$(id -u):$(id -g)" -e HOME=/tmp -e NUM_CORES=8 \
  -v "$ROOT:$ROOT:ro" -v "$W:$W" "${@:2}"; }

prep() {
# prep rewrites rtl_sha.txt and clears every log: on a tag with P&R outputs they would lose their provenance
if grep -qs '^TARGET ' "$R/rtl_sha.txt" || compgen -G "$R/[1-6]_*" > /dev/null; then
  echo "run_pnr.sh: $tag already holds P&R outputs; prep would orphan them: use a fresh tag" >&2; exit 64; fi
rm -f "$R"/*.log "$R/prep.pass" "$R/rtl_sha.txt"  # a stale log must never feed a gate
rm -f "$W/levers.id"  # ORFS dirs left by a killed run never continue past a new prep (--resume refused)
python3 -I rtl/iau/pnr/legalize_lef.py $A/sram/lef "$W/lef" srambank_256x4x16_6t122 srambank_256x4x32_6t122 \
  srambank_256x4x34_6t122 srambank_256x4x40_6t122 srambank_256x4x80_6t122 | tail -1
IN=$SYN OUT=$R/pnr_in.v TOP=$top ASAP7_DIR=$A yosys -q -l "$R/prep.log" -c rtl/iau/pnr/prep_netlist.tcl
# kepler-formal: stubs appended to each side as ORFS does; TT std-cell libs only
cat "$SYN" rtl/iau/pnr/lec_stubs.v > "$W/lec_a.v"; cat "$R/pnr_in.v" rtl/iau/pnr/lec_stubs.v > "$W/lec_b.v"
{ echo "format: verilog"; echo "input_paths:"; echo "  - $W/lec_a.v"; echo "  - $W/lec_b.v"; echo "liberty_files:"
  for f in $A/tt/*.lib; do echo " - $f"; done; echo "log_file: $W/lec_prep_check.log"; } > "$W/lec_prep.yml"
lec=fail; rm -f "$W/lec_prep_check.log"
dk lec "$IMG" /OpenROAD-flow-scripts/tools/install/kepler-formal/bin/kepler-formal --config "$W/lec_prep.yml" > "$R/lec_prep.log" 2>&1 || true
cp "$W/lec_prep_check.log" "$R/" 2>/dev/null || true
if grep -q "No difference was found" "$R/lec_prep.log" && ! grep -q "Found difference" "$R/lec_prep_check.log"; then lec=pass; fi
dk link -e PNR_IN="$R/pnr_in.v" -e TOP="$top" -e LEF_DIR="$W/lef" -e ASAP7_DIR=$A "$IMG" \
  bash -c "source /OpenROAD-flow-scripts/env.sh; openroad -no_splash -exit $ROOT/rtl/iau/pnr/link_check.tcl" > "$R/link.log" 2>&1 || true
l=$(grep '^LINK insts' "$R/link.log" || echo "LINK insts=NA macros=NA unresolved=NA")
cnt() { grep -cE "$1" "$2" || true; }
ties=$(cnt '^ *TIE(HI|LO)x1_ASAP7_75t_R ' "$R/pnr_in.v")
bufs=$(( $(cnt '^ *BUFx2_ASAP7_75t_R ' "$R/pnr_in.v") - $(cnt '^ *BUFx2_ASAP7_75t_R ' "$SYN") ))
assigns=$(cnt '^ *assign ' "$R/pnr_in.v")
nsha=$(sha256sum "$SYN" | cut -c1-16); psha=$(sha256sum "$R/pnr_in.v" | cut -c1-16)
{ echo "HEAD $(git rev-parse HEAD)"; echo "RTL_COMMIT $(git log -1 --format=%H -- rtl/iau/src rtl/iau/layout rtl/iau/filelist.f)"; echo "rtl_dirty $(git status --porcelain -- rtl/iau/src rtl/iau/layout rtl/iau/filelist.f | wc -l) files"; echo "flow_dirty $fdirty files"; echo "filelist_sha256 $(sha256sum rtl/iau/filelist.f | cut -d' ' -f1)"
  echo "syn_netlist_sha256 $(sha256sum "$SYN" | cut -d' ' -f1)"; echo "prep_sha256 $(sha256sum "$R/pnr_in.v" | cut -d' ' -f1)"
  echo "image ${IMG#*@}"; echo "period_ps $period"; echo "top $top"; } > "$R/rtl_sha.txt"
line="PREP $tag netlist_sha=$nsha prep_sha=$psha assigns=$assigns ties=$ties bufs=$bufs lec_prep=$lec insts=${l#*insts=}"
line=$(echo "$line" | sed 's/ macros=[^ ]*//')
echo "$line"; echo "$l"
# gate: prep.pass is written only when every check holds
[ "$lec" = pass ] && [ "$assigns" = 0 ] && [[ "$l" != *NA* ]] && [[ "$l" == *"unresolved=0" ]] || { echo "PREP FAIL: lec=$lec assigns=$assigns link=$l" >&2; exit 1; }
{ echo "$line"; echo "$l"; } > "$R/prep.pass"
}

if [ "$to" = prep ] || [ ! -f "$R/prep.pass" ]; then
  [ -z "$resume" ] || { echo "run_pnr.sh: --resume needs an existing prep.pass" >&2; exit 64; }
  prep
fi
[ "$to" = prep ] && exit 0
grep -qx "period_ps $period" "$R/rtl_sha.txt" && grep -qx "top $top" "$R/rtl_sha.txt" \
  && grep -qx "syn_netlist_sha256 $(sha256sum "$SYN" | cut -d' ' -f1)" "$R/rtl_sha.txt" \
  || { echo "run_pnr.sh: --netlist/--period/--top differ from the prep of $tag (rtl_sha.txt)" >&2; exit 64; }

# ORFS inputs in the work dir; pnr_in.v keeps its time stamp so make does not redo the import
[ -f "$W/pnr_in.v" ] && cmp -s "$R/pnr_in.v" "$W/pnr_in.v" || cp -p "$R/pnr_in.v" "$W/pnr_in.v"
# make redoes no finished stage for a changed variable or flow file: a resume must run the levers (path and content) and
# the flow files the ORFS dirs were started with; levers.id is written before make, so it holds after a killed runner
id="$lv flow=$(cd rtl/iau/pnr && cat config.mk iau2_pnr.sdc pdn.tcl post_cts.tcl post_resize.tcl pre_grt.tcl post_grt.tcl platform.tcl lec_stubs.v | sha256sum | cut -c1-16)"
if [ -n "$resume" ]; then [ -d "$W/results" ] || { echo "run_pnr.sh: --resume needs an earlier ORFS run in $W" >&2; exit 64; }
  prev=$(cat "$W/levers.id" 2>/dev/null || echo "unknown (no $W/levers.id)")
  [ "$prev" = "$id" ] || {
    echo "run_pnr.sh: --resume with $id, the ORFS dirs of $W ran $prev: run without --resume" >&2; exit 64; }
else rm -rf "$W"/{results,logs,objects,reports} "$W"/make_*.log
  # outputs of an earlier run (incl. its sign-off and replay) never survive a new one: only the prep's files stay
  find "$R" -mindepth 1 -maxdepth 1 ! -name pnr_in.v ! -name rtl_sha.txt ! -name prep.pass ! -name prep.log \
    ! -name 'lec_prep*.log' ! -name link.log -exec rm -rf {} +
  sed -i '/^TARGET /d' "$R/rtl_sha.txt"; echo "$id" > "$W/levers.id"; fi
# the outputs are rewritten from here: no pass file or syn/<tag> of the earlier target while make runs (or after a kill)
rm -f "$R/pnr.pass" "$R/pnr.fail" "$LINK"
# the floorplan follows the committed floorplan.py on every new run; a resume keeps the one its stages used
[ -n "$resume" ] && [ -f "$W/fp.mk" ] || python3 -I rtl/iau/pnr/floorplan.py --netlist "$W/pnr_in.v" --lef-dir "$W/lef" \
  --area "$ROOT/results/iau_rtl/syn/$net/area.rpt" --util 0.60 --growth "${grow:-0.15}" --halo 2 --channel "${chan:-0}" --out "$W" | tee "$R/fp.log"
mk="make $to DESIGN_CONFIG=$ROOT/rtl/iau/pnr/config.mk WORK_HOME=$W NUM_CORES=8 IAU2_WORK=$W IAU2_PNR=$ROOT/rtl/iau/pnr IAU2_TOP=$top${levers:+ IAU2_LEVERS=$ROOT/$levers}"
t0=$(date +%s); rc=0
dk "$to" -e PERIOD_PS="$period" "$IMG" \
  bash -c "cd /OpenROAD-flow-scripts && source ./env.sh && cd flow && $mk" >> "$W/make_$to.log" 2>&1 || rc=$?
wall=$(( $(date +%s) - t0 ))

# copy the outputs (all stage logs, metrics, reports, LEC logs, IR drop reports, SPEF)
L=$W/logs/asap7/$top/base; P=$W/reports/asap7/$top/base; Q=$W/results/asap7/$top/base
cp "$W/make_$to.log" "$R/"
for f in "$L"/*.log "$L"/*.json "$P"/*.rpt "$P"/*.log; do if [ -f "$f" ]; then cp "$f" "$R/"; fi; done
if [ -f "$Q/6_final.spef" ]; then cp "$Q/6_final.spef" "$R/routed.spef"; fi
( cd "$L" 2>/dev/null && for f in $(ls *.log 2>/dev/null | LC_ALL=C sort); do
    t=$(grep -h 'Elapsed time' "$f" | tail -1 | sed 's/.*Elapsed time: *//; s/\[h:\]min:sec.*//'); [ -z "$t" ] || echo "$f $t"; done ) > "$R/stage_times.txt" || true
if [ "$rc" = 0 ] && [ "$to" = finish ]; then
  rm -rf "$W/export"; mkdir -p "$W/export"
  dk export -e ODB="$Q/6_final.odb" -e OUT="$W/export" "$IMG" \
    bash -c "source /OpenROAD-flow-scripts/env.sh; openroad -no_splash -exit $ROOT/rtl/iau/pnr/export.tcl" > "$R/export.log" 2>&1 || rc=$?
  cp "$W"/export/* "$R/" 2>/dev/null || true
fi
# plan section 2: no Fmax anywhere in the outputs (platform.tcl disables it; this catches a resumed pre-fix work dir)
if grep -rlE 'fmax|period_min' "$R" --include='*.rpt' --include='*.json' --include='*.log'; then
  echo "run_pnr.sh: Fmax content in the outputs above (plan section 2)" >&2; rc=1; fi
echo "TARGET $to rc=$rc levers=$lv resume=${resume:-0} head=$head flow_dirty=$fdirty wall_s=$wall" >> "$R/rtl_sha.txt"
line=$(python3 -I rtl/iau/pnr/summary.py "$R" "$tag")
# a finish reached every stage: NA (or a LEC FAIL) in any key, or no sign-off input, is no pass (TARGET rc=1 as well)
if [ "$rc" = 0 ] && [ "$to" = finish ] && { [[ "$line " =~ =(NA|FAIL)\  ]] || [ ! -s "$R/routed.spef" ] || [ ! -s "$R/netlist.v" ]; }; then
  echo "run_pnr.sh: finish without every PNR key, routed.spef or netlist.v" >&2; rc=1
  sed -i '$ s/^\(TARGET finish \)rc=0 /\1rc=1 /' "$R/rtl_sha.txt"; line=$(python3 -I rtl/iau/pnr/summary.py "$R" "$tag"); fi
# a .pass file only on success (as prep.pass, sta_*.pass); syn/<tag> only after pnr.pass, so a failed output set (or a
# summary.py crash, which stops the script here) is never reachable as syn/<tag> (LINK is never a real directory, see above)
if [ "$rc" = 0 ]; then echo "$line" | tee "$R/pnr.pass"; rm -f "$R/pnr.fail"
  [ "$to" != finish ] || ln -sfn "../pnr/$tag" "$LINK"
else echo "$line" | tee "$R/pnr.fail"; rm -f "$R/pnr.pass" "$LINK"; fi
exit "$rc"
