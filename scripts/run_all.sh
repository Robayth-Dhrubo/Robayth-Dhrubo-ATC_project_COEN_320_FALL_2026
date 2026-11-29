#!/usr/bin/env bash
# ---------------------------------------------------------------------------
#  Start the three ATC processes together.
#
#    scripts/run_all.sh [flight-plan] [display-period-ms] [--console] [--ascii]
#
#  Defaults: input/planes_collision.txt, 1000 ms.
#
#  The plan-view period the project mandates is 5000 ms, which is the Display's
#  own default; this script passes 1000 ms instead because the motion of the
#  aircraft is much easier to follow during a demonstration. Pass 5000 to see
#  the system exactly as specified.
#
#  Process order matters: the surveillance process creates the shared-memory
#  segment and registers the radar channel, so it must be up before the others
#  attach. The script waits for the segment rather than sleeping blindly.
#
#  With tmux installed the three processes get a pane each, including a live
#  operator console. Without it the display runs in the foreground and the
#  other two log to files.
# ---------------------------------------------------------------------------
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PLAN="input/planes_collision.txt"
PERIOD=1000
WANT_CONSOLE=0
ASCII=""

for arg in "$@"; do
    case "$arg" in
        --console) WANT_CONSOLE=1 ;;
        --ascii)   ASCII="--ascii" ;;
        [0-9]*)    PERIOD="$arg" ;;
        *)         PLAN="$arg" ;;
    esac
done

if [[ ! -x build/Lab4_ATC || ! -x build/ATC_Computer || ! -x build/Display ]]; then
    echo "Binaries are missing. Run 'make' first." >&2
    exit 1
fi
if [[ ! -f "$PLAN" ]]; then
    echo "Flight plan '$PLAN' not found." >&2
    exit 1
fi

PLAN_ABS="$(cd "$(dirname "$PLAN")" && pwd)/$(basename "$PLAN")"
RUNDIR="$ROOT/logs"
mkdir -p "$RUNDIR"

# A previous run that was killed can leave a stale segment and stale sockets
# behind; the radar would then publish into an object the readers had already
# mapped with different contents.
cleanup_ipc() {
    rm -f /tmp/atc_dhrubo_*.sock 2>/dev/null
    rm -f /dev/shm/dhrubo_radar_shared_mem 2>/dev/null
    rm -f /dev/shmem/dhrubo_radar_shared_mem 2>/dev/null
}
cleanup_ipc

PIDS=()
shutdown() {
    for pid in "${PIDS[@]:-}"; do
        kill -TERM "$pid" 2>/dev/null
    done
    sleep 1
    for pid in "${PIDS[@]:-}"; do
        kill -KILL "$pid" 2>/dev/null
    done
    cleanup_ipc
}
trap shutdown EXIT INT TERM

echo "flight plan     : $PLAN"
echo "display period  : ${PERIOD} ms"
echo "logs            : $RUNDIR"
echo

if [[ -n "${TMUX:-}" || -x "$(command -v tmux || true)" ]] && [[ $WANT_CONSOLE -eq 1 ]]; then
    SESSION="atc$$"
    tmux new-session  -d -s "$SESSION" -c "$RUNDIR" \
        "'$ROOT/build/Lab4_ATC' '$PLAN_ABS' 2>&1 | tee surveillance.log"
    sleep 2
    tmux split-window -h -t "$SESSION" -c "$RUNDIR" \
        "'$ROOT/build/Display' --period $PERIOD $ASCII"
    tmux split-window -v -t "$SESSION:0.0" -c "$RUNDIR" \
        "'$ROOT/build/ATC_Computer' 2>&1 | tee computer.log"
    tmux select-pane -t "$SESSION:0.2"
    trap - EXIT INT TERM
    tmux attach -t "$SESSION"
    cleanup_ipc
    exit 0
fi

cd "$RUNDIR"

echo "starting surveillance process (Lab4_ATC)..."
"$ROOT/build/Lab4_ATC" "$PLAN_ABS" > surveillance.log 2>&1 &
PIDS+=($!)

# Wait for the shared-memory segment instead of guessing how long it takes.
for _ in $(seq 1 100); do
    if [[ -e /dev/shm/dhrubo_radar_shared_mem || -e /dev/shmem/dhrubo_radar_shared_mem ]]; then
        break
    fi
    sleep 0.1
done

echo "starting computer system (ATC_Computer)..."
if [[ $WANT_CONSOLE -eq 1 ]]; then
    "$ROOT/build/Display" --period "$PERIOD" --ascii > display.log 2>&1 &
    PIDS+=($!)
    echo "display is logging to $RUNDIR/display.log"
    echo
    "$ROOT/build/ATC_Computer"
else
    "$ROOT/build/ATC_Computer" --no-console > computer.log 2>&1 &
    PIDS+=($!)
    sleep 1
    echo "starting data display..."
    echo
    "$ROOT/build/Display" --period "$PERIOD" $ASCII
fi

echo
echo "surveillance log : $RUNDIR/surveillance.log"
echo "computer log     : $RUNDIR/computer.log"
echo "airspace history : $RUNDIR/airspace_history.log"
echo "operator log     : $RUNDIR/operator_commands.log"
