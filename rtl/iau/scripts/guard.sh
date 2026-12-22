# Sourced by every IAU2 RTL runner (plan section 2): refuse to run beside a realcore campaign or off CPUs 8-15.
if pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null; then
    echo "WAIT: a campaign is running" >&2
    exit 75
fi
_iau2_cpus=$(awk '/^Cpus_allowed_list:/ {print $2}' "/proc/$$/status")
if [ "$_iau2_cpus" != "${IAU_RTL_CPUS:-8-15}" ]; then   # IAU_RTL_CPUS: the build CPU set on a machine other than ours
    echo "REFUSED: CPU affinity is '$_iau2_cpus', run under taskset -c ${IAU_RTL_CPUS:-8-15}" >&2
    exit 64
fi
unset _iau2_cpus
