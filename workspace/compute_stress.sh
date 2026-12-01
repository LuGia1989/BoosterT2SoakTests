#!/usr/bin/env bash
# CPU and memory load for the Booster T2 stress test, using stress-ng.
#
#   ./compute_stress.sh --cpu-only --cpu-load 50 --duration 60    # gentle first run
#   ./compute_stress.sh --cpu-only --duration 300                 # every core at 100%
#   ./compute_stress.sh --mem-only --duration 300                 # fill RAM, keep 4 GB free
#   ./compute_stress.sh --duration 900                            # both together
#
# The memory load takes everything that is free right now except --reserve-gb.
# The reserve is what keeps the robot's own control software from being killed
# by the kernel when memory runs out, so do not set it below 2.
set -euo pipefail

DURATION=300
MODE=both
RESERVE_GB=4
CPU_WORKERS=$(nproc)
CPU_LOAD=100
VM_WORKERS=4
DRY_RUN=0

usage() { sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --duration)    DURATION=$2; shift 2 ;;
    --cpu-only)    MODE=cpu; shift ;;
    --mem-only)    MODE=mem; shift ;;
    --reserve-gb)  RESERVE_GB=$2; shift 2 ;;
    --cpu-workers) CPU_WORKERS=$2; shift 2 ;;
    --cpu-load)    CPU_LOAD=$2; shift 2 ;;
    --vm-workers)  VM_WORKERS=$2; shift 2 ;;
    --dry-run)     DRY_RUN=1; shift ;;
    -h|--help)     usage 0 ;;
    *) echo "unknown option: $1" >&2; usage 1 ;;
  esac
done

for v in DURATION RESERVE_GB CPU_WORKERS CPU_LOAD VM_WORKERS; do
  [[ ${!v} =~ ^[0-9]+$ ]] || { echo "--${v,,} must be a whole number" >&2; exit 1; }
done
(( DURATION >= 1 )) || { echo "--duration must be at least 1 s" >&2; exit 1; }
(( RESERVE_GB >= 2 )) || { echo "--reserve-gb must be at least 2" >&2; exit 1; }
(( CPU_LOAD >= 1 && CPU_LOAD <= 100 )) || { echo "--cpu-load must be 1-100" >&2; exit 1; }
(( VM_WORKERS >= 1 )) || { echo "--vm-workers must be at least 1" >&2; exit 1; }

if (( DRY_RUN == 0 )); then
  for tool in stress-ng setsid; do
    command -v "$tool" >/dev/null || { echo "$tool is not installed: sudo apt-get install -y stress-ng util-linux" >&2; exit 1; }
  done
fi

PIDS=()
cleanup() {
  # Each stress-ng runs in its own process group, so this also stops its workers.
  for pid in "${PIDS[@]:-}"; do
    [[ -n $pid ]] || continue
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

run() {
  echo "+ $*"
  if (( DRY_RUN == 0 )); then
    setsid "$@" &
    PIDS+=($!)
  fi
}

if [[ $MODE == cpu || $MODE == both ]]; then
  run stress-ng --cpu "$CPU_WORKERS" --cpu-method matrixprod --cpu-load "$CPU_LOAD" \
      --timeout "${DURATION}s" --metrics-brief
fi

if [[ $MODE == mem || $MODE == both ]]; then
  avail_mb=$(awk '/^MemAvailable:/ {print int($2 / 1024)}' /proc/meminfo)
  target_mb=$(( avail_mb - RESERVE_GB * 1024 ))
  if (( target_mb < 256 )); then
    echo "Only ${avail_mb} MB is free, which is inside the ${RESERVE_GB} GB reserve: skipping the memory load." >&2
  else
    per_mb=$(( target_mb / VM_WORKERS ))
    echo "Memory: ${avail_mb} MB free, filling ${target_mb} MB with ${VM_WORKERS} workers, leaving ${RESERVE_GB} GB."
    for _ in $(seq "$VM_WORKERS"); do
      # One worker per process, so --vm-bytes means the same on every stress-ng version.
      # stress-ng marks its workers as the kernel's first choice if memory runs out;
      # --oomable stops it from restarting a worker that was killed that way.
      run stress-ng --vm 1 --vm-bytes "${per_mb}m" --vm-keep --oomable --timeout "${DURATION}s"
    done
  fi
fi

if (( DRY_RUN == 0 )); then
  status=0
  for pid in "${PIDS[@]:-}"; do
    [[ -n $pid ]] && { wait "$pid" || status=$?; }
  done
  PIDS=()
  exit "$status"
fi
