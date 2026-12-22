#!/usr/bin/env bash
# perfdiag.sh: a diagnosis wrapper for RC_PERF_TOOL (P14). With RC_CAMPAIGN_PERF_STAT=2 the harness runs
# "$RC_PERF_TOOL stat -x ';' -e cycles,instructions,task-clock -p PID -o FILE -- sleep N" over the measured window;
# this wrapper adds events to that one call and passes every other call through unchanged. PERFDIAG selects:
#   stall  (default) L3 HITM loads, L2-miss loads, L2-miss stall cycles, store-buffer-full stall cycles
#   fwd    store-forwarding blocks, L2-miss loads, L3-miss loads, store-buffer-full stall cycles
#   record also samples cycles:u into FILE.rec.data (function profile; perf report / annotate)
#   lbr    as record, with LBR call stacks (--call-graph lbr): per-stage split, scripts/realcore/next/stage_cycles.py;
#          the recorder runs on CPUs PERFDIAG_REC_CPUS (default 8-15), and ref-cycles gives the true clock (cycles / ref-cycles x TSC GHz)
#   pebs   also samples precise L2-miss loads (mem_load_retired.l2_miss:upp) into FILE.pebs.data
#   p16c   (P16) L2 and L3-miss loads, store-buffer-full stalls, dTLB walks, RFOs; 8 events on 4 counters multiplex
#   p16pf  (P16) demand and prefetch RFOs that miss the L3, to see whether a prefetcher hides a flushed descriptor line
#   pebsd  (P16) L2 and L3-miss loads and latency samples (ldlat 30, each with its weight), with data addresses
#          (p16_attrib.py), the recorder on CPUs 8-15. The retired events under-sample a load right behind slow ones
#          (correction C8). One ldlat threshold per CPU, so one latency event, classed by weight afterwards. Period 101:
#          the event counts about 1.5 % of such loads, so 1.4 M/s of them (P14: 0.06-0.23 L2-miss loads/IO) gives 200
#          samples/s; 1,009 gave 20/s. Dense misses reach 1,900/s without a THROTTLE or LOST record (toy, 2026-11-02)
# Counter points are mechanism evidence only: never use them for ns/IO claims. Events are Skylake-SP names.
P="${PERFDIAG_PERF:-/usr/lib/linux-tools-5.15.0-198/perf}"
if [ "$1" = stat ] && printf '%s\n' "$@" | grep -qx -- '-p'; then
  shift
  args=("$@"); pid=""; out=""; dur=""
  for ((i = 0; i < ${#args[@]}; i++)); do
    case "${args[$i]}" in -p) pid="${args[$((i+1))]}" ;; -o) out="${args[$((i+1))]}" ;; sleep) dur="${args[$((i+1))]}" ;; esac
  done
  case "${PERFDIAG:-stall}" in
    record) "$P" record -q -e cycles:u -F 1999 -p "$pid" -o "${out%.txt}.rec.data" -- sleep "$dur" > /dev/null 2>&1 &
            exec "$P" stat "${args[@]}" ;;
    lbr)    taskset -c "${PERFDIAG_REC_CPUS:-8-15}" "$P" record -q -e cycles:u --call-graph lbr -F 1999 -p "$pid" -o "${out%.txt}.rec.data" -- sleep "$dur" > /dev/null 2>&1 &
            exec "$P" stat -e ref-cycles "${args[@]}" ;;
    pebs)   "$P" record -q -e mem_load_retired.l2_miss:upp -c 2003 -p "$pid" -o "${out%.txt}.pebs.data" -- sleep "$dur" > /dev/null 2>&1 &
            exec "$P" stat "${args[@]}" ;;
    p16c)   exec "$P" stat -e mem_load_retired.l2_miss,mem_load_retired.l3_miss,resource_stalls.sb,dtlb_load_misses.walk_completed,dtlb_store_misses.walk_completed,l2_rqsts.all_rfo,l2_rqsts.rfo_miss,offcore_response.demand_rfo.l3_miss.any_snoop "${args[@]}" ;;
    p16pf)  exec "$P" stat -e l2_rqsts.all_rfo,l2_rqsts.rfo_miss,l2_rqsts.all_pf,l2_rqsts.pf_miss,offcore_response.demand_rfo.l3_miss.any_snoop,offcore_response.pf_l2_rfo.l3_miss.any_snoop,offcore_response.pf_l3_rfo.l3_miss.any_snoop "${args[@]}" ;;
    pebsd)  taskset -c "${PERFDIAG_REC_CPUS:-8-15}" "$P" record -q -d -W -e mem_load_retired.l2_miss:upp,mem_load_retired.l3_miss:upp,cpu/mem-loads,ldlat=30,period=101/upp -c 2003 -p "$pid" -o "${out%.txt}.pebs.data" -- sleep "$dur" > /dev/null 2>&1 &
            exec "$P" stat "${args[@]}" ;;
    fwd)    exec "$P" stat -e ld_blocks.store_forward,mem_load_retired.l2_miss,mem_load_retired.l3_miss,resource_stalls.sb "${args[@]}" ;;
    *)      exec "$P" stat -e mem_load_l3_hit_retired.xsnp_hitm,mem_load_retired.l2_miss,cycle_activity.stalls_l2_miss,resource_stalls.sb "${args[@]}" ;;
  esac
fi
exec "$P" "$@"
