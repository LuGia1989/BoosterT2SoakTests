#!/usr/bin/env bash
# Run one command with telemetry_logger.py recording the computer around it.
#
#   ./with_logger.sh [--phase NAME] [--ros] [--no-analyze] RUN_DIR COMMAND [ARGS...]
#
#   ./with_logger.sh runs/gpu1 python3 gpu_burn.py --duration 300 --out runs/gpu1
#   ./with_logger.sh runs/cpu1 ./compute_stress.sh --cpu-only --duration 300
#   ./with_logger.sh runs/sens1 python3 sensor_load.py --duration 300 --out runs/sens1
#
# RUN_DIR gets the logger's system.csv and tegrastats.log (CPU, memory, GPU,
# temperatures, power) and the command's console output in <script>.log; then
# analyze.py prints a summary. Pass the command its own --out RUN_DIR if it has
# one (compute_stress.sh writes no CSV). Each run needs a new RUN_DIR.
#
# The logger starts a few seconds early; those rows are labelled "starting", which
# analyze.py leaves out. The command's rows get a phase, which decides analyze.py's
# checks. Unless --phase is given, it follows the command: gpu_burn.py -> gpu,
# sensor_load.py -> sensors, compute_stress.sh --cpu-only -> cpu, --mem-only ->
# memory, both -> cpu+memory (summary only, no checks), anything else -> load.
#
#   --phase NAME   label the command's rows NAME instead
#   --ros          also record the robot (loop.csv, motors.csv); needs Booster's
#                  messages built and sourced. Without it, analyze.py reports the
#                  robot telemetry as MISSING and the run as INCOMPLETE.
#   --no-analyze   skip analyze.py at the end
#
# Ctrl+C or SIGTERM asks the command to stop (with SIGTERM); the logger stops
# after it. Exits with the command's exit code.
set -u

usage() { sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

PHASE="" ROS=0 ANALYZE=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --phase)      [[ $# -ge 2 ]] || usage 1; PHASE=$2; shift 2 ;;
    --ros)        ROS=1; shift ;;
    --no-analyze) ANALYZE=0; shift ;;
    -h|--help)    usage 0 ;;
    --)           shift; break ;;
    -*)           echo "unknown option: $1" >&2; usage 1 ;;
    *)            break ;;
  esac
done
[[ $# -ge 2 ]] || usage 1
OUT=$1; shift

HERE=$(cd "$(dirname "$0")" && pwd)
for f in telemetry_logger.py analyze.py; do
  [[ -f $HERE/$f ]] || { echo "$f is missing: it has to be next to $0" >&2; exit 1; }
done
if [[ -e $OUT/system.csv ]]; then
  echo "$OUT already holds a run (system.csv), which the logger would overwrite: use a new folder." >&2
  exit 2
fi
mkdir -p "$OUT" || exit 1

if [[ -z $PHASE ]]; then
  case " $* " in
    *gpu_burn*)                        PHASE=gpu ;;
    *sensor_load*)                     PHASE=sensors ;;
    *compute_stress*" --cpu-only "*)   PHASE=cpu ;;
    *compute_stress*" --mem-only "*)   PHASE=memory ;;
    *compute_stress*)                  PHASE=cpu+memory ;;
    *)                                 PHASE=load ;;
  esac
fi

# The command's console log is named after the script it runs.
name=""
for a in "$@"; do case $a in *.py|*.sh) name=${a##*/}; break ;; esac; done
[[ -n $name ]] || name=${1##*/}
LOG=$OUT/${name%.*}.log

TMP=$(mktemp -d) || exit 1
TL="" CMD="" TEE="" INTERRUPTED=0 rc=130

cleanup() {
  # Normally everything has stopped by now; this covers an early exit.
  [[ -n $CMD ]] && kill -TERM "$CMD" 2>/dev/null
  if [[ -n $TL ]] && kill -0 "$TL" 2>/dev/null; then
    kill -INT "$TL"
    while kill -0 "$TL" 2>/dev/null; do wait "$TL"; done
  fi
  rm -rf "$TMP"
}
trap cleanup EXIT
# Signals reach the command as SIGTERM: a background bash script such as
# compute_stress.sh cannot trap SIGINT, but every load stops cleanly on SIGTERM.
on_signal() {
  INTERRUPTED=1
  [[ -n $CMD ]] && kill -TERM "$CMD" 2>/dev/null
}
trap on_signal INT TERM

logger_args=(--out "$OUT" --phase starting)
(( ROS )) || logger_args+=(--no-ros)
python3 "$HERE/telemetry_logger.py" "${logger_args[@]}" > "$OUT/telemetry_logger.log" 2>&1 &
TL=$!

# A few seconds of rows from before the load (up to 15 s for the logger to start).
rows() { if [[ -f $OUT/system.csv ]]; then wc -l < "$OUT/system.csv"; else echo 0; fi; }
for _ in $(seq 30); do
  (( INTERRUPTED )) && exit 130
  (( $(rows) >= 4 )) && break
  if ! kill -0 "$TL" 2>/dev/null; then
    echo "telemetry_logger.py did not start:" >&2; cat "$OUT/telemetry_logger.log" >&2
    TL=""; exit 1
  fi
  sleep 0.5
done

echo "$PHASE" > "$OUT/phase.txt"
echo "with_logger: phase '$PHASE'; logging to $OUT; output also in $LOG"

# Run the command with its output on screen and in $LOG. tee ignores the stop
# signals so that it still copies what the command prints while stopping.
mkfifo "$TMP/out"
(trap '' INT TERM; exec tee -a "$LOG" < "$TMP/out") &
TEE=$!
"$@" <&0 > "$TMP/out" 2>&1 &
CMD=$!
(( INTERRUPTED )) && kill -TERM "$CMD" 2>/dev/null
while :; do
  wait "$CMD"; rc=$?
  kill -0 "$CMD" 2>/dev/null || break      # wait returns early when a signal arrives
done
CMD=""
while kill -0 "$TEE" 2>/dev/null; do wait "$TEE"; done
TEE=""

# Stop the logger: one more sample first, unless the run was interrupted.
(( INTERRUPTED )) || sleep 1
kill -INT "$TL" 2>/dev/null
while kill -0 "$TL" 2>/dev/null; do wait "$TL"; done
TL=""

if (( ANALYZE )); then
  echo
  python3 "$HERE/analyze.py" "$OUT"
fi
exit "$rc"
