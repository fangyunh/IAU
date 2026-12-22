#!/usr/bin/env bash
# cl_node.sh: IAU2 Task 25 node steps, run ON the node as the CloudLab user, from the clone at /home/fangy6/SimpleSSD_Gem5_simulation.
#   cl_node.sh check            node facts and the P-state verdict (exit 3 = BIOS-managed P-states: ask for another node)
#   cl_node.sh packages         apt packages (docker, perf, patch, rsync, numactl)
#   cl_node.sh prep             the 19 DPDK files (sha256 checked), upstream SPDK 08e30b18 (+ submodules), docker image
#   cl_node.sh build            nx-p14a, nx-r1j, upstream-harness-p14 from HEAD + node/*.patch; source digests checked;
#                               CL_HEAD_VARIANT=nx-r1m also builds HEAD itself (the k > 8 target once blocker B1 is in)
#   cl_node.sh tune OSCPUS      sysctls, IRQs and background services off the measuring CPUs (OSCPUS = the OS core, e.g. 0,72)
#   cl_node.sh pin KHZ|base     every CPU at one clock: governor performance, min = max = KHZ, turbo off iff KHZ <= base_frequency;
#                               uncore min = max when intel_uncore_frequency exists; the first pin saves the old settings
#   cl_node.sh unpin            restore the settings saved by the first pin
#   cl_node.sh pinchk CPUS KHZ  spin CPUS (e.g. 1-27,29-41) at once for 5 s: PINCHK PASS iff each CPU's cycles / task-clock is within 1 % of KHZ
# Builds run on CPUs of the docker cpuset 8-15,24-31 (build_spdk_host.sh), so they run before any measurement.
set -euo pipefail
NR=/home/fangy6/SimpleSSD_Gem5_simulation; N=scripts/realcore/next/node
cd "$NR"
digest() { "$N/cl_srcsum.sh" "$1"; }
P=${CL_SYSFS:-/sys/devices/system/cpu}; SU=${CL_SUDO-sudo}   # CL_SYSFS, CL_SUDO= : tests on a fake sysfs tree
w() { echo "$1" | $SU tee "$2" > /dev/null; }
v() { sort -u "$P"/cpu[0-9]*/cpufreq/"$1" | paste -sd' '; }
case "${1:-}" in
check)
  hostname; uname -r; lscpu | grep -E 'Model name|^CPU\(s\)|Thread|Socket|NUMA node[0-9]|max MHz'
  if sudo dmesg 2> /dev/null | grep -qi 'P-states controlled by the platform' || [ ! -d /sys/devices/system/cpu/intel_pstate ]; then
    echo "PSTATE_VERDICT bios-managed or no intel_pstate (clock moves with the arm): ask the user for another node"
    [ "${CL_ALLOW_BIOS_PSTATES:-0}" = 1 ] || exit 3
  else
    echo "PSTATE_VERDICT os-managed status=$(cat /sys/devices/system/cpu/intel_pstate/status) no_turbo=$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)" \
         "governor=$(sort -u /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor | tr '\n' ' ') hwp=$(grep -c -m1 hwp /proc/cpuinfo)"
  fi
  free -g | head -2; df -h / | tail -1; echo "lcores in the build: CONFIG_MAX_LCORES=$(grep -h '^CONFIG_MAX_LCORES' spdk/CONFIG)" ;;
packages)
  sudo apt-get update -qq
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -qq docker.io "linux-tools-$(uname -r)" linux-tools-common binutils rsync patch numactl > /dev/null
  sudo usermod -aG docker "$USER"; command -v perf; perf --version ;;
prep)
  while read -r h p; do d=${p#spdk/dpdk/}; curl -fsSL --retry 6 --retry-delay 5 --retry-all-errors --create-dirs "https://raw.githubusercontent.com/DPDK/dpdk/v25.11/$d" -o "$p"; done < "$N/dpdk_missing.sha256"
  (cd spdk/dpdk && ln -sf ppc64le-power8-linux-gcc-ubuntu config/ppc/ppc64le-power8-linux-gcc-ubuntu1804)
  sha256sum -c --quiet "$N/dpdk_missing.sha256" && echo "ALL 19 MATCH"
  [ -d .build/spdk-upstream ] || git clone -q https://github.com/spdk/spdk.git .build/spdk-upstream
  git -C .build/spdk-upstream checkout -q 08e30b18 && git -C .build/spdk-upstream submodule update -q --init
  git -C .build/spdk-upstream submodule status
  sg docker -c "docker build -q -t realcore-spdk-build:22.04 -f docker/realcore/build.Dockerfile docker/realcore"
  echo PREP_DONE ;;
build)
  [ -z "$(git status --porcelain --untracked-files=no -- spdk)" ] || { echo "spdk/ is dirty"; exit 1; }
  mkdir -p "$HOME/cl_node"; B="sg docker -c"
  VS="${CL_PATCH_VARIANTS-nx-p14a nx-r1j}"   # set and empty = no patch variant
  git apply "$N/nx-p14a.patch"; cp spdk/app/spdk_nvme_perf/perf.c "$HOME/cl_node/perf_p14.c"; git apply -R "$N/nx-p14a.patch"   # S0 host perf.c, with or without nx-p14a
  for v in $VS; do                    # HEAD + patch -> the variant's tree; build; restore
    git apply "$N/$v.patch"
    [ "$(digest spdk)" = "$(cat "$N/$v.digest")" ] || { echo "$v: tree digest differs from the lab's"; git apply -R "$N/$v.patch"; exit 1; }
    $B "scripts/image/build_spdk_host.sh --variant $v" > "$HOME/cl_node/build_$v.log" 2>&1 || { git apply -R "$N/$v.patch"; echo "build $v failed"; exit 1; }
    git apply -R "$N/$v.patch"
    [ -z "$(git status --porcelain --untracked-files=no -- spdk)" ] || { echo "spdk/ not restored"; exit 1; }
    echo "BUILT $v"
  done
  if [ -n "${CL_HEAD_VARIANT:-}" ]; then          # k > 8 (blocker B1 landed): HEAD's own spdk/ as a variant, e.g. CL_HEAD_VARIANT=nx-r1m
    $B "scripts/image/build_spdk_host.sh --variant $CL_HEAD_VARIANT" > "$HOME/cl_node/build_$CL_HEAD_VARIANT.log" 2>&1
    cp ".build/spdk-host-$CL_HEAD_VARIANT/fingerprint.txt" "$HOME/cl_node/fp_$CL_HEAD_VARIANT.txt"; echo "BUILT $CL_HEAD_VARIANT (HEAD)"
  fi
  S0_PERF_C="$HOME/cl_node/perf_p14.c" S0_PATCHES=s0_dbcost scripts/realcore/next/make_s0_tree.sh > "$HOME/cl_node/make_s0_tree.log" 2>&1
  [ "$(digest .build/spdk-upstream-harness)" = "$(cat "$N/upstream-harness-p14.digest")" ] || { echo "S0n tree digest differs from the lab's"; exit 1; }
  $B "scripts/image/build_spdk_host.sh --variant upstream-harness-p14 --src .build/spdk-upstream-harness" > "$HOME/cl_node/build_upstream-harness-p14.log" 2>&1
  for v in $VS upstream-harness-p14; do   # built trees against the lab's digests
    [ "$(digest ".build/spdk-host-$v/src/spdk")" = "$(cat "$N/$v.digest")" ] || { echo "$v: built tree digest differs"; exit 1; }
    cp ".build/spdk-host-$v/fingerprint.txt" "$HOME/cl_node/fp_$v.txt"
  done
  echo "BUILD_DONE (S0n = perf upstream-harness-p14 + target nx-p14a; IAU2 = nx-r1j)" ;;
tune)
  OSC=${2:?OSCPUS}
  sudo sysctl -q kernel.perf_event_paranoid=-1 kernel.numa_balancing=0 vm.max_map_count=1048576
  sudo systemctl stop irqbalance unattended-upgrades apt-daily.timer apt-daily-upgrade.timer 2> /dev/null || true
  for f in /proc/irq/*/smp_affinity_list; do echo "$OSC" | sudo tee "$f" > /dev/null 2>&1 || true; done
  echo "irqs not on the OS core: $(for f in /proc/irq/*/smp_affinity_list; do cat "$f"; done | grep -vxc "$OSC" || true)" ;;
pin)
  b=$(cat "$P/cpu0/cpufreq/base_frequency"); f=${2:?KHZ or base}; [ "$f" = base ] && f=$b
  s=$HOME/cl_node/pstate_before.txt; mkdir -p "$HOME/cl_node"
  [ -f "$s" ] || echo "$(cat "$P/intel_pstate/no_turbo") $(v scaling_governor) $(v scaling_min_freq) $(v scaling_max_freq)" > "$s"
  if [ "$f" -le "$b" ]; then w 1 "$P/intel_pstate/no_turbo"; else w 0 "$P/intel_pstate/no_turbo"; fi
  for c in "$P"/cpu[0-9]*/cpufreq; do   # max, min, max: whichever bound is written first may be clamped by the other
    w performance "$c/scaling_governor"; w "$f" "$c/scaling_max_freq"; w "$f" "$c/scaling_min_freq"; w "$f" "$c/scaling_max_freq"
  done
  for u in "$P"/intel_uncore_frequency/*/; do
    if [ -f "$u/max_freq_khz" ]; then w "$(cat "$u/max_freq_khz")" "$u/min_freq_khz"; echo "UNCORE pinned ${u%/} min=$(cat "$u/min_freq_khz")"; fi
  done
  [ -d "$P/intel_uncore_frequency" ] || echo "UNCORE not pinned (no intel_uncore_frequency sysfs)"
  echo "PIN_DONE khz=$f no_turbo=$(cat "$P/intel_pstate/no_turbo") governor=$(v scaling_governor) min=$(v scaling_min_freq) max=$(v scaling_max_freq)" ;;
unpin)
  s=$HOME/cl_node/pstate_before.txt; read -r t g lo hi < "$s"
  w "$t" "$P/intel_pstate/no_turbo"
  for c in "$P"/cpu[0-9]*/cpufreq; do w "$g" "$c/scaling_governor"; w "$hi" "$c/scaling_max_freq"; w "$lo" "$c/scaling_min_freq"; done
  for u in "$P"/intel_uncore_frequency/*/; do
    if [ -f "$u/initial_min_freq_khz" ]; then w "$(cat "$u/initial_min_freq_khz")" "$u/min_freq_khz"; fi
  done
  rm "$s"; echo "UNPIN_DONE no_turbo=$t governor=$(v scaling_governor) min=$(v scaling_min_freq) max=$(v scaling_max_freq)" ;;
pinchk)
  L=${2:?CPUS e.g. 1-27,29-41}; f=${3:?KHZ}; d=$(mktemp -d); PF=${RC_PERF_TOOL:-perf}
  for r in ${L//,/ }; do for c in $(seq "${r%-*}" "${r#*-}"); do
    "$PF" stat -x, -e cycles,task-clock -o "$d/$c" -- taskset -c "$c" timeout 5 sh -c 'while :; do :; done' &
  done; done; wait
  for x in "$d"/*; do
    awk -F, -v c="${x##*/}" '$3 ~ /^cycles/ {y = $1} $3 ~ /^task-clock/ {t = $1} END {printf "%s %.3f\n", c, (t > 0 ? y / t / 1e6 : 0)}' "$x"
  done | sort -n > "$d/ghz"
  cat "$d/ghz"
  awk -v f="$f" '{if ($2 * 1e6 < f * 0.99 || $2 * 1e6 > f * 1.01) b = b " " $1 "=" $2} END {print (b ? "PINCHK FAIL" b : "PINCHK PASS " NR " cpus at " f " kHz")}' "$d/ghz"
  rm -r "$d" ;;
*) sed -n 2,14p "$0"; exit 2 ;;
esac
