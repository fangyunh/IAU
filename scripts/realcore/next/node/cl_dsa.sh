#!/usr/bin/env bash
# cl_dsa.sh: DSA facts, IOMMU step, work-queue set-up and verify on the CloudLab node (IAU2 TS plan 2026-12-02, Tasks 10-11).
#   check                     read-only facts + the Task 11 decision tree verdict
#   iommu [off]               add (off: remove again, the phys fallback needs the IOMMU off) intel_iommu=on,sm_on in GRUB
#                             (needs root), check the generated grub.cfg, print the reboot command, never reboots
#   setup svm|phys <nwq> [BIN..]  configure dsa0 through sysfs; BIN.. (or CL_DSA_BINS) get cap_sys_rawio when needed
#   verify                    ts_dma_bench lat + memfd on the configured queues ($TS_DMA_BENCH, default ./ts_dma_bench)
# CL_DSA_DRY=1 prints every mutating command instead of running it. Root operations use sudo unless already root.
# Sources (idxd sysfs ABI): Documentation/ABI/stable/sysfs-driver-dma-idxd (wq<m>.<n>/{mode,type,size,group_id,priority,
#   block_on_fault,max_batch_size,driver_name,name}, engine<m>.<n>/group_id, dsa<m>/{pasid_enabled,max_*}); the bind
#   procedure is accel-config's (idxd driver binds dsa<m>, driver "user" binds the wq).
# CAP_SYS_RAWIO: drivers/dma/idxd/cdev.c idxd_cdev_mmap(): "if (!idxd->user_submission_safe && !capable(CAP_SYS_RAWIO))
#   return -EPERM;" (CVE-2024-21823 / INTEL-SA-01084 fix; v6.12 source). user_submission_safe is a kernel-internal struct
#   idxd_device field with no sysfs attribute, false on DSA 1.0 (version 0x100), so: version 0x100 => assume needed, and
#   `check` also tries the mmap as the unprivileged user when a user wq exists (the probe overrides the assumption).
# phys: pagemap PFNs need CAP_SYS_ADMIN of the opener, so the binaries get cap_sys_admin,cap_sys_rawio,cap_ipc_lock,cap_dac_read_search (setcap),
#   nothing runs as root (stop_target.sh refuses a root-owned target). NOTE recent kernels may refuse to enable a user WQ
#   without SVA/PASID (drivers/dma/idxd/cdev.c idxd_user_drv_probe: IDXD_SCMD_WQ_USER_NO_IOMMU, "WQ user no-IOMMU" gate);
#   `setup phys` detects the refusal (wq not enabled, cmd_status, dmesg) and prints PHYS UNSUPPORTED BY KERNEL: the decision
#   tree then goes to fallback 4 (TSc delivery, S0nt native).
set -u
D=/sys/bus/dsa/devices/dsa0
DRV=/sys/bus/dsa/drivers
STATE=${CL_DSA_STATE:-$HOME/.cl_dsa_state}
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
me=${SUDO_USER:-${USER:-$(id -un)}}

r() { if [ "${CL_DSA_DRY:-0}" = 1 ]; then echo "DRY + $*"; else "$@"; fi; }
die() { echo "CL_DSA ERROR: $*" >&2; exit 1; }
sw() { # sw VALUE FILE : write a sysfs/proc file as root; a failed write dies with the path and the errno text
  local err
  if [ "${CL_DSA_DRY:-0}" = 1 ]; then echo "DRY + echo $1 > $2"
  elif ! err=$(echo "$1" | $SUDO tee "$2" 2>&1 > /dev/null); then die "write '$1' > $2 failed: ${err:-unknown error}"; fi; }
has_dsa() { command -v lspci > /dev/null && lspci -nn -d 8086:0b25 | grep -q . ; }
dsa_ver() { cat $D/version 2> /dev/null || echo none; }
iommu_sm() { # the device's own pasid_enabled when it exists, else the command line
  if [ -r $D/pasid_enabled ]; then [ "$(cat $D/pasid_enabled)" = 1 ]; return; fi
  grep -q 'intel_iommu=on' /proc/cmdline && grep -q 'sm_on' /proc/cmdline && [ -n "$(ls /sys/class/iommu 2> /dev/null)" ]; }
wqs() { ls -d /sys/bus/dsa/devices/wq0.* 2> /dev/null | xargs -n1 basename 2> /dev/null; }
probe_mmap() { # try the portal mmap as the unprivileged user: exit 0 = works without CAP_SYS_RAWIO
  python3 - "$1" << 'PY'
import mmap, os, sys
try:
    fd = os.open(sys.argv[1], os.O_RDWR)
    mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_WRITE)
except OSError as e:
    print("probe_mmap", sys.argv[1], "errno", e.errno, e.strerror); sys.exit(1)
print("probe_mmap", sys.argv[1], "ok"); sys.exit(0)
PY
}
need_rawio() { # echo yes|no|unknown
  local v; v=$(dsa_ver)
  [ "$v" = none ] && [ "${CL_DSA_DRY:-0}" = 1 ] && { echo yes; return; }
  [ "$v" = none ] && { echo unknown; return; }
  [ "$v" = 0x100 ] && { echo yes; return; }
  echo no
}

cmd_check() {
  echo "== lspci -nn -d 8086:0b25"; lspci -nn -d 8086:0b25 2>&1 || true
  echo "== idxd module"; lsmod | grep -w idxd || echo "idxd not loaded"
  echo "== /sys/bus/dsa/devices"; ls /sys/bus/dsa/devices 2>&1 || true
  echo "== accel-config list"; if command -v accel-config > /dev/null; then accel-config list 2>&1; else echo "accel-config not installed"; fi
  echo "== uname -r: $(uname -r)"
  echo "== /proc/cmdline: $(cat /proc/cmdline)"
  echo "   IOMMU flags: $(grep -o -E 'intel_iommu=[^ ]*|iommu=[^ ]*|sm_on|sva[^ ]*' /proc/cmdline | tr '\n' ' ')"
  echo "   /sys/class/iommu: $(ls /sys/class/iommu 2> /dev/null | tr '\n' ' ')"
  echo "== cpu flags (count of cpuinfo lines)"; grep -o -w -E "movdir64b|enqcmd|cldemote" /proc/cpuinfo | sort | uniq -c
  echo "== dsa0 version: $(dsa_ver)   pasid_enabled: $(cat $D/pasid_enabled 2> /dev/null || echo na)   state: $(cat $D/state 2> /dev/null || echo na)"
  local ra; ra=$(need_rawio); echo "== user portal mmap needs CAP_SYS_RAWIO (DSA 1.0, CVE-2024-21823 fix): $ra (rule in the file header)"
  local w; w=$(wqs | head -1)
  if [ -n "$w" ] && [ -e "/dev/dsa/$w" ] && [ "$(id -u)" -ne 0 ]; then
    if probe_mmap "/dev/dsa/$w"; then echo "   probe as $(id -un): mmap works without the capability"; ra=no
    else echo "   probe as $(id -un): mmap refused (capability needed unless the wq is not enabled/readable)"; fi
  fi
  echo "== decision tree (plan Task 11 step 2)"
  if ! has_dsa; then
    echo "VERDICT 1: no 8086:0b25 device: DSA absent or disabled in the BIOS (CloudLab staff only). Run TSc as the delivery and S0nt as native (labelled not device-written); ask the user about U5 (3)."
  elif ! iommu_sm; then
    echo "VERDICT 2: DSA present, IOMMU not in scalable mode: cl_dsa.sh iommu, reboot (approved in U5), node not back in 15 min: stop and ask; then check again."
  else
    echo "VERDICT 3: scalable mode on: cl_dsa.sh setup svm <nwq> [binaries], then verify. rawio setcap needed: $ra. If verify fails in svm: step 4 = iommu off, reboot, setup phys (U5 (2), U6 hugepages, setcap binaries); PHYS UNSUPPORTED BY KERNEL: fallback 4 (TSc / S0nt)."
  fi
}

regrub() { # regrub on|off: regenerate grub.cfg and check the result (also catches /etc/default/grub.d overrides and quoting)
  local cfg=/boot/grub/grub.cfg
  if command -v update-grub > /dev/null; then r $SUDO update-grub
  else r $SUDO grub2-mkconfig -o /boot/grub2/grub.cfg; cfg=/boot/grub2/grub.cfg; fi
  if [ "${CL_DSA_DRY:-0}" = 1 ]; then echo "DRY + grep -q intel_iommu=on,sm_on $cfg   # expect: $1"; return; fi
  if $SUDO grep -q 'intel_iommu=on,sm_on' $cfg; then
    [ "$1" = on ] || die "$cfg still carries intel_iommu=on,sm_on (an /etc/default/grub.d file or GRUB_CMDLINE_LINUX?)"
  else
    [ "$1" = off ] || die "$cfg has no intel_iommu=on,sm_on after update-grub (an /etc/default/grub.d override or quoting?): not rebooting"
  fi
}

cmd_iommu() {
  local g=/etc/default/grub want=on
  [ "${1:-}" = off ] && want=off
  [ -f $g ] || die "$g missing"
  r $SUDO cp -n $g $g.cl_dsa.bak
  if [ "${CL_DSA_DRY:-0}" = 1 ]; then
    echo "DRY + edit GRUB_CMDLINE_LINUX_DEFAULT of $g ($want: $( [ $want = on ] && echo 'drop old intel_iommu=*, add intel_iommu=on,sm_on' || echo "restore the line from $g.cl_dsa.bak, else drop intel_iommu=on,sm_on"))"
  elif [ $want = on ]; then
    $SUDO sed -i -E '/^GRUB_CMDLINE_LINUX_DEFAULT=/{s/ ?intel_iommu=[^" ]*//g; s/ ?sm_on//g; s/"$/ intel_iommu=on,sm_on"/; s/=" /="/}' $g
  else
    local old; old=$(grep '^GRUB_CMDLINE_LINUX_DEFAULT=' $g.cl_dsa.bak 2> /dev/null | head -1)
    if [ -n "$old" ]; then
      local t; t=$(mktemp)
      OLD="$old" awk '/^GRUB_CMDLINE_LINUX_DEFAULT=/{print ENVIRON["OLD"]; next} 1' $g > "$t"
      $SUDO cp "$t" $g; rm -f "$t"
    else
      $SUDO sed -i -E '/^GRUB_CMDLINE_LINUX_DEFAULT=/{s/ ?intel_iommu=on,sm_on//g}' $g
    fi
  fi
  [ "${CL_DSA_DRY:-0}" = 1 ] || grep '^GRUB_CMDLINE_LINUX_DEFAULT' $g
  regrub $want
  echo "REBOOT NEEDED (not done here, approved in U5): sudo reboot   # node back in 15 min or stop and ask; then cl_dsa.sh check"
}

cmd_setup() {
  local mode=${1:-}; local nwq=${2:-}; shift 2 2> /dev/null || true
  case "$mode" in svm|phys) ;; *) die "usage: setup svm|phys <nwq> [binaries]";; esac
  [[ "$nwq" =~ ^[0-9]+$ ]] && [ "$nwq" -ge 1 ] || die "nwq must be >= 1"
  has_dsa || [ "${CL_DSA_DRY:-0}" = 1 ] || die "no DSA device (check)"
  local bins="$*"; bins=${bins:-${CL_DSA_BINS:-}}
  if [ -n "$bins" ] && { [ "$mode" = phys ] || [ "$(need_rawio)" = yes ]; } && ! command -v setcap > /dev/null; then
    [ "${CL_DSA_DRY:-0}" = 1 ] && echo "WARN setcap missing (dry run goes on)" || die "setcap missing: sudo apt install libcap2-bin"
  fi
  local maxwq ng neng wqsz bat w i e nw
  if [ -r $D/max_work_queues ]; then
    maxwq=$(cat $D/max_work_queues); neng=$(cat $D/max_engines); ng=$(cat $D/max_groups); wqsz=$(cat $D/max_work_queues_size)
    bat=$(cat $D/max_batch_size)
  elif [ "${CL_DSA_DRY:-0}" = 1 ]; then maxwq=8; neng=4; ng=4; wqsz=128; bat=1024  # dry run on a node without dsa0: typical DSA 1.0 values
  else die "$D/max_work_queues unreadable"; fi
  nw=$nwq; [ "$nw" -gt "$maxwq" ] && { echo "NOTE nwq $nwq > $maxwq work queues: $maxwq dedicated queues; instances share them (backend wq_shared)"; nw=$maxwq; }
  [ "$ng" -gt "$nw" ] && ng=$nw; [ "$ng" -gt "$neng" ] && ng=$neng
  echo "dsa0: max_wq=$maxwq engines=$neng groups=$ng wq_size_total=$wqsz max_batch=$bat -> $nw wq, $ng groups"
  for w in $(wqs); do  # disable: wqs, then the device
    [ "$(cat /sys/bus/dsa/devices/$w/state 2> /dev/null)" = enabled ] && sw "$w" "$(readlink -f /sys/bus/dsa/devices/$w/driver 2> /dev/null || echo $DRV/user)/unbind"
  done
  [ "$(cat $D/state 2> /dev/null)" = enabled ] && sw dsa0 $DRV/idxd/unbind
  for ((e = 0; e < neng; e++)); do sw $((e % ng)) /sys/bus/dsa/devices/engine0.$e/group_id; done
  for ((i = nw; i < maxwq; i++)); do  # a rerun with a smaller nwq: the old queues must give their size back (else EINVAL)
    [ -e /sys/bus/dsa/devices/wq0.$i/size ] && sw 0 /sys/bus/dsa/devices/wq0.$i/size
  done
  local bs=$bat; [ "$bs" -gt 32 ] && bs=32
  local bof=0; [ "$mode" = svm ] && bof=1
  for ((i = 0; i < nw; i++)); do
    w=/sys/bus/dsa/devices/wq0.$i
    sw $((i % ng)) $w/group_id
    sw dedicated $w/mode
    sw 10 $w/priority
    sw $((wqsz / nw)) $w/size
    sw $bs $w/max_batch_size
    sw $bof $w/block_on_fault  # svm: a faulting page blocks instead of dropping the copy (backend prefaults too)
    sw user $w/type
    sw tsdma$i $w/name
    [ "${CL_DSA_DRY:-0}" = 1 ] || [ -e $w/driver_name ] && sw user $w/driver_name
  done
  sw dsa0 $DRV/idxd/bind
  for ((i = 0; i < nw; i++)); do sw wq0.$i $DRV/user/bind; done
  if [ "${CL_DSA_DRY:-0}" != 1 ]; then  # every queue enabled with its device node, else the driver's reason
    for ((i = 0; i < nw; i++)); do
      for e in 1 2 3 4 5 6; do [ -e /dev/dsa/wq0.$i ] && break; sleep 0.5; done
      if [ "$(cat /sys/bus/dsa/devices/wq0.$i/state 2> /dev/null)" != enabled ] || [ ! -e /dev/dsa/wq0.$i ]; then
        echo "dsa0/cmd_status: $(cat $D/cmd_status 2> /dev/null)"; $SUDO dmesg 2> /dev/null | grep -i idxd | tail -5
        [ "$mode" = phys ] && echo "PHYS UNSUPPORTED BY KERNEL (user WQ refused without SVA/PASID, idxd_user_drv_probe): decision tree fallback 4 = TSc delivery + S0nt native"
        die "wq0.$i not enabled or /dev/dsa/wq0.$i missing after bind"
      fi
    done
  fi
  # PASID per mode: scalable-mode IOMMU gives dsa0 pasid_enabled=1 (svm); physical addressing wants none
  local pa; pa=$(cat $D/pasid_enabled 2> /dev/null || echo 0)
  if [ "${CL_DSA_DRY:-0}" != 1 ]; then
    [ "$mode" = svm ] && [ "$pa" != 1 ] && die "svm needs pasid_enabled=1 (got $pa): run iommu, reboot, retry"
    [ "$mode" = phys ] && [ "$pa" = 1 ] && die "phys with pasid_enabled=1: an SVA dedicated WQ takes descriptor addresses as the opener's virtual addresses: cl_dsa.sh iommu off, reboot, retry"
  fi
  local list=""
  for ((i = 0; i < nw; i++)); do
    r $SUDO chown "$me" /dev/dsa/wq0.$i; r $SUDO chmod 660 /dev/dsa/wq0.$i
    list="$list${list:+,}/dev/dsa/wq0.$i"
  done
  if [ -n "$bins" ] && { [ "$mode" = phys ] || [ "$(need_rawio)" = yes ]; }; then
    # dac_read_search: a binary with file caps is non-dumpable, so its /proc/self/pagemap is root-owned 0400 (EACCES, er056)
    local caps=cap_sys_rawio; [ "$mode" = phys ] && caps=cap_sys_admin,cap_sys_rawio,cap_ipc_lock,cap_dac_read_search
    for e in $bins; do r $SUDO setcap $caps+ep "$e"; done
    echo "NOTE setcap makes the loader ignore LD_LIBRARY_PATH for those binaries (AT_SECURE): they must find their libraries by rpath or the system path"
  fi
  [ "$mode" = phys ] && sw 0 /proc/sys/vm/compact_unevictable_allowed
  if [ "${CL_DSA_DRY:-0}" != 1 ]; then printf 'MODE=%s\nWQS=%s\n' "$mode" "$list" > "$STATE"; fi
  echo "CL_DSA_SETUP mode=$mode nwq=$nw"
  echo "ARMS @WQS@=$(echo "$list" | tr ',' '+')  @ADDR@=$mode"
}

cmd_verify() {
  local B=${TS_DMA_BENCH:-./ts_dma_bench} mode wqs a="" rc=0 out
  if [ -f "$STATE" ]; then . "$STATE"; mode=$MODE; wqs=$WQS
  elif [ "${CL_DSA_DRY:-0}" = 1 ]; then mode=svm; wqs=/dev/dsa/wq0.0
  else die "no $STATE: run setup first"; fi
  [ "$mode" = phys ] && a="--phys"
  local first=${wqs%%,*}
  if [ "${CL_DSA_DRY:-0}" = 1 ]; then
    echo "DRY + $B lat --kind dsa --wq $first $a"; echo "DRY + $B memfd --kind dsa --wq $first $a --lines 10000000"; return 0
  fi
  out=$(mktemp)
  "$B" lat --kind dsa --wq "$first" $a 2>&1 | tee -a "$out"; [ "${PIPESTATUS[0]}" = 0 ] || rc=1
  "$B" memfd --kind dsa --wq "$first" $a --lines 10000000 2>&1 | tee -a "$out"; [ "${PIPESTATUS[0]}" = 0 ] || rc=1
  grep -q -E 'Operation not permitted|EPERM' "$out" && echo "CL_DSA_VERIFY HINT EPERM = a missing capability (setcap on the bench / nvmf_tgt, see setup), not an SVM failure"
  rm -f "$out"
  [ $rc = 0 ] && echo "CL_DSA_VERIFY PASS mode=$mode" || echo "CL_DSA_VERIFY FAIL mode=$mode (svm: tree step 4 = iommu off, reboot, setup phys)"
  return $rc
}

case "${1:-}" in
  check) cmd_check;;
  iommu) shift; cmd_iommu "$@";;
  setup) shift; cmd_setup "$@";;
  verify) cmd_verify;;
  *) echo "usage: $0 check | iommu [off] | setup svm|phys <nwq> [binaries] | verify   (CL_DSA_DRY=1: print, do not run)"; exit 2;;
esac
