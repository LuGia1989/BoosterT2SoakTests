#!/usr/bin/env bash
# Booster T2 stress test: runs the telemetry logger and steps through the load phases.
#
#   ./run_soak.sh --quick                 # 1/5-length rehearsal, about 8 minutes (same as --scale 5)
#   ./run_soak.sh                         # full run, about 40 minutes
#   ./run_soak.sh --cpu-minutes 10 --combined-minutes 30
#                                         # any phase's length, in minutes (0.5 is 30 s)
#   ./run_soak.sh --with-joints           # pauses before the combined phase so you can
#                                         # start joint_sweep.py in a second terminal
#   ./run_soak.sh --phases "baseline combined cooldown"
#   ./run_soak.sh --no-sensors            # no sensor test: no sensors phase, combined runs without
#                                         # the sensor load, and analyze.py does not check robot
#                                         # telemetry (the page's "T2 All tests" off)
#   ./run_soak.sh --cpu-cores 4           # the cpu phase loads 4 cores instead of every core
#
# ROBOT ON THE HOIST, FEET CLEAR OF THE FLOOR, for every phase of this script.
#
# Phases: baseline -> cpu -> memory -> gpu -> sensors -> combined -> cooldown
# Phase lengths: --baseline-minutes M, --cpu-minutes M, --memory-minutes M, --gpu-minutes M,
# --sensors-minutes M, --combined-minutes M, --cooldown-minutes M, in whole minutes or with
# up to 2 decimals. --combined S sets the combined phase in seconds. --scale N divides every
# length, set or not, by N (at least 5 s each); --quick is --scale 5.
# --cpu-cores N: the cpu phase runs N stress-ng workers, one core each, from 2 up to every
# core (the default: 14 on Thor). The combined phase always loads every core.
# A run with combined but not sensors gets a sensors phase of at most 60 s just before
# combined (not with --no-sensors): the reference that the sensor rates under load are
# compared with.
# Results land in runs/<timestamp>/ and are summarized by analyze.py at the end.
# A load that cannot run (no stress-ng, no CUDA PyTorch, no ROS 2) is recorded,
# and the final result is then INCOMPLETE rather than PASS.
set -uo pipefail

HERE=$(dirname "$(readlink -f "$0")")
cd "$HERE"

T_BASELINE=120; T_CPU=300; T_MEMORY=300; T_GPU=300; T_SENSORS=300; T_COMBINED=900; T_COOLDOWN=180
T_SENSOR_REF=60   # the longest sensors phase added as the reference to a run without one
PHASES="baseline cpu memory gpu sensors combined cooldown"
WITH_JOINTS=0
SENSORS=1         # 0: --no-sensors
NCPU=$(nproc)
CPU_CORES=$NCPU   # --cpu-cores: how many cores the cpu phase loads
RESERVE_GB=4
GPU_MEM_GB=4
GPU_SIZE=4096
SCALE=1
OUT=""

# The header above, and the default lengths: what --help prints.
usage() {
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
  echo
  echo "Default lengths, in minutes: baseline $(minutes_of "$T_BASELINE"), cpu $(minutes_of "$T_CPU"),"\
       "memory $(minutes_of "$T_MEMORY"), gpu $(minutes_of "$T_GPU"), sensors $(minutes_of "$T_SENSORS"),"\
       "combined $(minutes_of "$T_COMBINED"), cooldown $(minutes_of "$T_COOLDOWN")."
  echo "The cpu phase loads all $NCPU cores of this computer unless --cpu-cores gives fewer."
}
minutes_of() { awk -v s="$1" 'BEGIN { printf "%g", s / 60 }'; }

# A phase length given in minutes, as whole seconds: 5 is 300, 0.5 is 30, 1.25 is 75
# (rounded to the second, halves up; soak_ui.py works it out the same way).
minutes_to_secs() {
  local opt=$1 m=${2-}
  if ! [[ $m == *[0-9]* && $m =~ ^([0-9]{0,5})(\.([0-9]{1,2}))?$ ]]; then
    echo "$opt takes minutes: a number such as 5 or 0.5, with at most 2 decimals (got '$m')" >&2
    return 1
  fi
  local cents=${BASH_REMATCH[3]}00
  local hundredths=$(( 10#${BASH_REMATCH[1]:-0} * 100 + 10#${cents:0:2} ))
  (( hundredths > 0 )) || { echo "$opt must be more than 0 minutes" >&2; return 1; }
  echo $(( (hundredths * 6 + 5) / 10 ))
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --quick)       SCALE=5; shift ;;
    --scale)       SCALE=$2; shift 2 ;;
    --phases)      PHASES=$2; shift 2 ;;
    --with-joints) WITH_JOINTS=1; shift ;;
    --no-sensors)  SENSORS=0; shift ;;
    --cpu-cores)   CPU_CORES=${2-}; shift $(( $# < 2 ? 1 : 2 )) ;;   # checked below
    --combined)    T_COMBINED=$2; shift 2 ;;
    --baseline-minutes|--cpu-minutes|--memory-minutes|--gpu-minutes|--sensors-minutes|--combined-minutes|--cooldown-minutes)
      secs=$(minutes_to_secs "$1" "${2-}") || exit 1
      var=${1#--}; var=T_${var%-minutes}
      printf -v "${var^^}" '%s' "$secs"     # --cpu-minutes sets T_CPU
      shift 2 ;;
    --reserve-gb)  RESERVE_GB=$2; shift 2 ;;
    --gpu-mem-gb)  GPU_MEM_GB=$2; shift 2 ;;
    --gpu-size)    GPU_SIZE=$2; shift 2 ;;
    --out)         OUT=$2; shift 2 ;;
    -h|--help)     usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 1 ;;
  esac
done

[[ $SCALE =~ ^[0-9]+$ ]] && (( SCALE >= 1 )) || { echo "--scale must be a whole number, 1 or more" >&2; exit 1; }
if ! [[ $CPU_CORES =~ ^[0-9]{1,4}$ ]] || (( 10#$CPU_CORES < 2 || 10#$CPU_CORES > NCPU )); then
  echo "--cpu-cores takes a whole number of cores, from 2 to $NCPU (got '$CPU_CORES')" >&2; exit 1
fi
CPU_CORES=$(( 10#$CPU_CORES ))
for v in T_BASELINE T_CPU T_MEMORY T_GPU T_SENSORS T_COMBINED T_COOLDOWN; do
  [[ ${!v} =~ ^[0-9]+$ ]] || { echo "durations must be whole seconds" >&2; exit 1; }
  scaled=$(( ${!v} / SCALE ))
  (( scaled < 5 )) && scaled=5
  printf -v "$v" '%s' "$scaled"
done

# --no-sensors leaves out the sensor test: the sensors phase, and the sensor load in combined.
if (( ! SENSORS )); then
  kept=""
  for p in $PHASES; do [[ $p == sensors ]] || kept+="$p "; done
  [[ -n ${kept// /} ]] || { echo "--no-sensors leaves no phase to run" >&2; exit 1; }
  PHASES=$kept
  echo "NOTE: --no-sensors: no sensor test (no sensors phase, no sensor load in combined), and robot telemetry is not checked."
fi

OUT=${OUT:-$HERE/runs/$(date +%Y%m%d_%H%M%S)}
mkdir -p "$OUT"
echo "t,phase" > "$OUT/phases.csv"
echo "phase,load,result,detail" > "$OUT/status.csv"
(( SENSORS )) || echo "off" > "$OUT/sensor_test.txt"     # analyze.py then does not expect the robot

HAVE_STRESS=1
command -v stress-ng >/dev/null || HAVE_STRESS=0
(( HAVE_STRESS )) || echo "NOTE: stress-ng is not installed, so the CPU and memory loads cannot run."
HAVE_GPU=1
python3 -c "import torch, sys; sys.exit(0 if torch.cuda.is_available() else 1)" 2>/dev/null || HAVE_GPU=0
(( HAVE_GPU )) || echo "NOTE: no CUDA PyTorch here, so the GPU load cannot run (see the runbook, Step 5)."
HAVE_ROS=1
python3 -c "import rclpy" 2>/dev/null || HAVE_ROS=0
(( HAVE_ROS )) || echo "NOTE: ROS 2 is not sourced, so robot telemetry and the sensor load cannot run."

# analyze.py's "Sensor rates held under load" compares each sensor topic's rate in the combined
# phase with its rate in the sensors phase, where the sensor load runs on its own. A run without
# a sensors phase has nothing to compare with, so it gets a short one just before combined.
has_phase() { local p; for p in $PHASES; do [[ $p == "$1" ]] && return 0; done; return 1; }
if (( HAVE_ROS && SENSORS )) && has_phase combined && ! has_phase sensors; then
  T_SENSORS=$(( T_SENSORS < T_SENSOR_REF ? T_SENSORS : T_SENSOR_REF ))
  with_ref=""
  for p in $PHASES; do [[ $p == combined ]] && with_ref+="sensors "; with_ref+="$p "; done
  PHASES=$with_ref
  echo "NOTE: added a $T_SENSORS s sensors phase before combined, as the reference for the sensor rates under load."
fi

LOGGER_PID=""
PHASE=none

cleanup() {
  echo "none" > "$OUT/phase.txt"
  # Every load and the logger stop cleanly on TERM (compute_stress.sh then stops its workers).
  pkill -TERM -P $$ 2>/dev/null
  wait 2>/dev/null
}
trap 'echo; echo "Interrupted: stopping every load."; cleanup; exit 130' INT TERM HUP

record() { echo "$PHASE,$1,$2,$3" >> "$OUT/status.csv"; }

# Run a command so that a signal to this script is handled at once (bash only
# runs a trap straight away while it is in `wait`), and record how it ended.
run_load() {
  local name=$1; shift
  "$@" &
  wait $!
  local rc=$?
  if (( rc == 0 )); then record "$name" ok 0; else record "$name" failed "$rc"; echo "WARNING: $name ended with exit code $rc"; fi
  return 0
}

nap() { sleep "$1" & wait $!; }

phase() {
  PHASE=$1
  echo "$1" > "$OUT/phase.txt"
  echo "$(date +%s),$1" >> "$OUT/phases.csv"
  echo
  echo "=================== phase: $1  ($2 s) ==================="
}

echo "none" > "$OUT/phase.txt"
python3 telemetry_logger.py --out "$OUT" &
LOGGER_PID=$!
nap 3

for p in $PHASES; do
  case "$p" in
    baseline)
      phase baseline "$T_BASELINE"; nap "$T_BASELINE" ;;
    cpu)
      phase cpu "$T_CPU"
      echo "$CPU_CORES of $NCPU" > "$OUT/cpu_cores.txt"     # what analyze.py's CPU load target is
      if (( HAVE_STRESS )); then
        run_load cpu ./compute_stress.sh --cpu-only --cpu-workers "$CPU_CORES" --duration "$T_CPU"
      else
        record cpu skipped "stress-ng is not installed"; nap 5
      fi ;;
    memory)
      phase memory "$T_MEMORY"
      if (( HAVE_STRESS )); then
        run_load memory ./compute_stress.sh --mem-only --reserve-gb "$RESERVE_GB" --duration "$T_MEMORY"
      else
        record memory skipped "stress-ng is not installed"; nap 5
      fi ;;
    gpu)
      phase gpu "$T_GPU"
      if (( HAVE_GPU )); then
        run_load gpu python3 gpu_burn.py --duration "$T_GPU" --size "$GPU_SIZE" --mem-gb "$GPU_MEM_GB" --out "$OUT"
      else
        record gpu skipped "no CUDA PyTorch"; nap 5
      fi ;;
    sensors)
      phase sensors "$T_SENSORS"
      if (( HAVE_ROS )); then
        run_load sensors python3 sensor_load.py --duration "$T_SENSORS" --out "$OUT"
      else
        record sensors skipped "ROS 2 is not sourced"; nap 5
      fi ;;
    combined)
      if (( WITH_JOINTS )); then
        echo
        echo ">>> In a second terminal, start the joint sweep now, for example:"
        echo ">>>   python3 joint_sweep.py --groups all --amp-scale 1.0 --duration $(( T_COMBINED + 180 ))"
        read -r -p ">>> Press Enter here once it prints 'Sweep starting'. "
      fi
      # Rows are labelled "starting" until every load is up, so the combined
      # phase in the results is the fully loaded part only.
      phase starting "about 20"
      GPU_PID=""; SENSOR_PID=""
      if (( HAVE_GPU )); then
        python3 gpu_burn.py --duration "$(( T_COMBINED + 150 ))" --size "$GPU_SIZE" --mem-gb "$GPU_MEM_GB" --out "$OUT" > "$OUT/gpu_burn.log" 2>&1 &
        GPU_PID=$!
        # The GPU takes its memory from system RAM. Wait until it is running
        # before the RAM fill is sized, or the fill would eat into the reserve.
        for _ in $(seq 120); do
          grep -q "it/s" "$OUT/gpu_burn.log" 2>/dev/null && break
          kill -0 "$GPU_PID" 2>/dev/null || break
          nap 1
        done
        grep -q "it/s" "$OUT/gpu_burn.log" 2>/dev/null || echo "WARNING: the GPU load has not reported progress; see $OUT/gpu_burn.log"
      else
        record gpu skipped "no CUDA PyTorch"
      fi
      if (( ! SENSORS )); then
        :   # --no-sensors: recorded once the combined phase starts
      elif (( HAVE_ROS )); then
        python3 sensor_load.py --duration "$(( T_COMBINED + 150 ))" --out "$OUT" > "$OUT/sensor_load.log" 2>&1 &
        SENSOR_PID=$!
        nap 5
      else
        record sensors skipped "ROS 2 is not sourced"
      fi
      phase combined "$T_COMBINED"
      (( SENSORS )) || record sensors off "left out with --no-sensors (T2 All tests off)"
      if (( HAVE_STRESS )); then
        run_load cpu+memory ./compute_stress.sh --reserve-gb "$RESERVE_GB" --duration "$T_COMBINED"
      else
        record cpu+memory skipped "stress-ng is not installed"; nap "$T_COMBINED"
      fi
      # The GPU and sensor loads were started first and told to outlast the
      # phase; they should still be running now. Stop them and record that.
      for pair in "gpu:$GPU_PID" "sensors:$SENSOR_PID"; do
        name=${pair%%:*}; pid=${pair#*:}
        [[ -n $pid ]] || continue
        if kill -0 "$pid" 2>/dev/null; then
          kill -TERM "$pid" 2>/dev/null; wait "$pid" 2>/dev/null
          record "$name" ok 0
        else
          wait "$pid" 2>/dev/null; record "$name" failed "$? (ended before the phase did)"
        fi
      done ;;
    cooldown)
      phase cooldown "$T_COOLDOWN"; nap "$T_COOLDOWN" ;;
    *)
      echo "unknown phase '$p' (skipped)" ;;
  esac
done

PHASE=none
echo "none" > "$OUT/phase.txt"
kill -INT "$LOGGER_PID" 2>/dev/null
wait "$LOGGER_PID" 2>/dev/null
LOGGER_PID=""
echo
python3 analyze.py "$OUT" --reserve-gb "$RESERVE_GB"
status=$?
echo
echo "Run folder: $OUT"
exit "$status"
