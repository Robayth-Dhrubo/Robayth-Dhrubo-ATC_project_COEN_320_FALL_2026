#!/usr/bin/env bash
# ---------------------------------------------------------------------------
#  Automated verification of the ATC system.
#
#  Runs every load scenario the project asks for (low, medium, high, overload)
#  plus a hand-built collision case and an operator-console case, and CHECKS
#  the result of each rather than just printing it. Exit status is non-zero if
#  any check fails, so this is usable as a regression gate.
#
#    scripts/run_tests.sh [scenario ...]
# ---------------------------------------------------------------------------
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PASS=0
FAIL=0
RESULTS=()
ATC_TIMEOUT="$(command -v timeout || command -v gtimeout)" || {
    echo "Install GNU coreutils to run the verification suite." >&2
    exit 1
}

RED=$'\e[31m'; GRN=$'\e[32m'; YEL=$'\e[33m'; BLD=$'\e[1m'; RST=$'\e[0m'
if [[ ! -t 1 ]]; then RED=""; GRN=""; YEL=""; BLD=""; RST=""; fi

cleanup_ipc() {
    pkill -f 'build/Lab4_ATC'     2>/dev/null
    pkill -f 'build/ATC_Computer' 2>/dev/null
    pkill -f 'build/Display'      2>/dev/null
    sleep 0.4
    rm -f /tmp/atc_dhrubo_*.sock 2>/dev/null
    rm -f /dev/shm/dhrubo_radar_shared_mem /dev/shmem/dhrubo_radar_shared_mem 2>/dev/null
}
trap cleanup_ipc EXIT

check() {
    local name="$1" cond="$2"
    if [[ "$cond" == "ok" ]]; then
        PASS=$((PASS+1)); RESULTS+=("${GRN}PASS${RST}  $name")
    else
        FAIL=$((FAIL+1)); RESULTS+=("${RED}FAIL${RST}  $name")
    fi
}

# ---------------------------------------------------------------------------
#  One scenario: start all three processes, let them run, then assert.
#  $1 scenario label   $2 flight plan   $3 seconds to run   $4 console script
# ---------------------------------------------------------------------------
run_scenario() {
    local label="$1" plan="$2" secs="$3" script="${4:-}"
    local dir="logs/test_$label"

    cleanup_ipc
    rm -rf "$dir"; mkdir -p "$dir"
    local planabs="$ROOT/$plan"

    echo
    echo "${BLD}=== $label  ($plan, ${secs}s) ===${RST}"

    ( cd "$dir" && "$ROOT/build/Lab4_ATC" "$planabs" > surveillance.log 2>&1 ) &
    local radar_pid=$!

    for _ in $(seq 1 100); do
        grep -q "shared memory .* ready" "$dir/surveillance.log" 2>/dev/null && break
        sleep 0.1
    done

    if [[ -n "$script" ]]; then
        ( cd "$dir" && printf '%b' "$script" | "$ROOT/build/ATC_Computer" > computer.log 2>&1 ) &
    else
        ( cd "$dir" && "$ROOT/build/ATC_Computer" --no-console > computer.log 2>&1 ) &
    fi
    local comp_pid=$!

    sleep 1
    ( cd "$dir" && "$ATC_TIMEOUT" "$((secs+10))" "$ROOT/build/Display" --period 1000 --ascii \
        --frames "$secs" > display.log 2>&1 ) &
    local disp_pid=$!

    sleep "$secs"
    local display_status=0
    wait "$disp_pid" 2>/dev/null || display_status=$?

    # SIGTERM, then WAIT: both processes install handlers that retire their
    # tasks and flush their logs. Killing them outright would discard the
    # execution-time report this harness is here to collect.
    pkill -TERM -f 'build/ATC_Computer' 2>/dev/null
    pkill -TERM -f 'build/Lab4_ATC'     2>/dev/null
    for _ in $(seq 1 60); do
        pgrep -f 'build/Lab4_ATC' >/dev/null || break
        sleep 0.25
    done
    pkill -KILL -f 'build/ATC_Computer' 2>/dev/null
    pkill -KILL -f 'build/Lab4_ATC'     2>/dev/null
    sleep 0.3

    # ---- assertions -------------------------------------------------------
    local sl="$dir/surveillance.log" cl="$dir/computer.log" dl="$dir/display.log"

    grep -q 'shared memory .* ready'              "$sl" && check "$label: radar created shared memory" ok \
                                                        || check "$label: radar created shared memory" no
    grep -q "listening on channel"                "$sl" && check "$label: radar channel registered" ok \
                                                        || check "$label: radar channel registered" no
    grep -q 'added to airspace'                   "$sl" && check "$label: aircraft handed off into sector" ok \
                                                        || check "$label: aircraft handed off into sector" no
    grep -q 'Shared memory initialized'           "$cl" && check "$label: computer attached shared memory" ok \
                                                        || check "$label: computer attached shared memory" no
    grep -q 'EN-ROUTE ATC'                        "$dl" && check "$label: display rendered plan view" ok \
                                                        || check "$label: display rendered plan view" no

    # The display must have seen a non-empty sector at least once.
    if grep -qE '^\| TRAFFIC ([1-9][0-9]*) ' "$dl"; then
        check "$label: display showed live traffic" ok
    else
        check "$label: display showed live traffic" no
    fi

    # No process may crash or leak an unhandled error.
    if ((display_status != 0)) ||
        grep -qiE 'segmentation|assertion|terminate called|core dumped' "$sl" "$cl" "$dl"; then
        check "$label: no crashes" no
    else
        check "$label: no crashes" ok
    fi

    local tracked
    tracked=$(grep -c 'added to airspace' "$sl" 2>/dev/null || true)
    tracked=${tracked:-0}
    echo "    aircraft handed off in : $tracked"
    local alarms
    alarms=$(grep -c 'SEPARATION VIOLATION' "$cl" 2>/dev/null || true)
    alarms=${alarms:-0}
    echo "    separation alarms      : $alarms"
    grep -E 'Radar sweep|Collision check' "$sl" "$cl" 2>/dev/null | sed 's/^/    /'

    echo "$label" > "$dir/.label"
}

# ===========================================================================
SCENARIOS=("$@")
if (($# == 0)); then
    SCENARIOS=(low medium high overload collision console history)
fi

for sc in "${SCENARIOS[@]}"; do
    case "$sc" in
        low)       run_scenario low       input/planes_low.txt       12 ;;
        history)   # Long enough for the 30 s airspace-history task to fire
                   # twice. Every other scenario is shorter than one history
                   # period, so without this the requirement went untested.
                   run_scenario history   input/planes_collision.txt 70
                   hl="logs/test_history/airspace_history.log"
                   if [[ -f "$hl" ]] && grep -qE '^# t=[0-9]+s  aircraft=[1-9]' "$hl"; then
                       check "history: airspace written to the history file" ok
                   else
                       check "history: airspace written to the history file" no
                   fi
                   rows=$(grep -cE '^ *[0-9]+ +[0-9]+ +[0-9]' "$hl" 2>/dev/null || true)
                   rows=${rows:-0}
                   if [[ "$rows" -ge 8 ]]; then
                       check "history: per-aircraft rows recorded ($rows)" ok
                   else
                       check "history: per-aircraft rows recorded ($rows)" no
                   fi
                   snaps=$(grep -cE '^# t=' "$hl" 2>/dev/null || true)
                   snaps=${snaps:-0}
                   if [[ "$snaps" -ge 2 ]]; then
                       check "history: logged on a 30 s period ($snaps snapshots)" ok
                   else
                       check "history: logged on a 30 s period ($snaps snapshots)" no
                   fi
                   ;;
        medium)    run_scenario medium    input/planes_medium.txt    15 ;;
        high)      run_scenario high      input/planes_high.txt      18 ;;
        overload)  run_scenario overload  input/planes_overload.txt  20 ;;
        collision) run_scenario collision input/planes_collision.txt 30
                   dl="logs/test_collision/display.log"
                   cl="logs/test_collision/computer.log"
                   # Pair A must lose separation; pair B must NOT be reported.
                   grep -q 'SEPARATION LOST: Aircraft 1 and 2' "$dl" \
                       && check "collision: pair A separation loss detected" ok \
                       || check "collision: pair A separation loss detected" no
                   grep -qE 'Aircraft (3 and 4|4 and 3)' "$cl" \
                       && check "collision: pair B correctly NOT alarmed" no \
                       || check "collision: pair B correctly NOT alarmed" ok
                   grep -qE 'Aircraft (5 and 6|6 and 5)' "$cl" \
                       && check "collision: pair C predicted ahead of time" ok \
                       || check "collision: pair C predicted ahead of time" no
                   ;;
        console)   run_scenario console   input/planes_collision.txt 22 \
                       'n 1\ninfo 1\nspeed 2 - - 40\nalt 1 33000\nclear\n'
                   cl="logs/test_console/computer.log"
                   ol="logs/test_console/operator_commands.log"
                   if awk '/look-ahead n changed to 1 s[.]/ { changed = 1 }
                           /PREDICTED SEPARATION VIOLATION: Aircraft 5 and 6/ {
                               if (changed) predicted = 1
                           }
                           END { exit !predicted }' "$cl"; then
                       check "console: three-minute warning survives n = 1" ok
                   else
                       check "console: three-minute warning survives n = 1" no
                   fi
                   grep -q 'augmented information for aircraft 1' "$cl" \
                       && check "console: augmented info requested" ok \
                       || check "console: augmented info requested" no
                   grep -q 'order delivered to aircraft' "$cl" \
                       && check "console: order delivered to an aircraft" ok \
                       || check "console: order delivered to an aircraft" no
                   [[ -s "$ol" ]] \
                       && check "console: operator commands logged to file" ok \
                       || check "console: operator commands logged to file" no
                   # Every command must be accepted, not merely logged. The
                   # earlier version of this scenario passed while the console
                   # was silently dropping commands issued in the first few
                   # milliseconds of a run, because it only checked that the
                   # log file was non-empty and that one later command worked.
                   if grep -q "FAILED" "$ol"; then
                       check "console: no command rejected ($(grep -c FAILED "$ol") failed)" no
                   else
                       check "console: no command rejected" ok
                   fi
                   sl="logs/test_console/surveillance.log"
                   grep -qE 'order accepted' "$sl" \
                       && check "console: aircraft applied the order" ok \
                       || check "console: aircraft applied the order" no
                   ;;
        *) echo "unknown scenario '$sc'" >&2; exit 1 ;;
    esac
done

# The QNX code paths must still type-check against the real Neutrino
# signatures. This is the only check here that covers the target build; see
# tools/qnx-stub/README.md for what it does and does not prove.
if make qnxcheck > logs/qnxcheck.txt 2>&1; then
    check "QNX code paths type-check against real Neutrino signatures" ok
else
    check "QNX code paths type-check against real Neutrino signatures" no
fi

# Source formatting invariants.
if ./tools/check_style.sh > logs/stylecheck.txt 2>&1; then
    check "source formatting (tabs, whitespace, line width)" ok
else
    check "source formatting (tabs, whitespace, line width)" no
fi

# The Momentics project files must stay valid for both required architectures.
if python3 tools/check_cproject.py > logs/projcheck.txt 2>&1; then
    check "Momentics .cproject valid for aarch64le and x86_64" ok
else
    check "Momentics .cproject valid for aarch64le and x86_64" no
fi

# The documents must quote the figures the tool actually computes.
if ./tools/check_numbers.sh > logs/numbercheck.txt 2>&1; then
    check "report figures agree with tools/rma" ok
else
    check "report figures agree with tools/rma" no
fi

# Rate-monotonic feasibility must hold for the measured task set.
if ./build/rma > logs/rma.txt 2>&1; then
    check "rate-monotonic feasibility (28 aircraft)" ok
else
    check "rate-monotonic feasibility (28 aircraft)" no
fi

echo
echo "${BLD}===================== RESULTS =====================${RST}"
for r in "${RESULTS[@]}"; do echo "  $r"; done
echo
echo "  ${GRN}passed: $PASS${RST}   ${RED}failed: $FAIL${RST}"
echo "  logs under logs/"

# The report, its readable copy and the README all quote this total. They drifted
# apart once already (64, 63 and 64 against an actual 66) because nothing checked
# them, so the suite now reports its own count back at the documents.
if (($# == 0)); then
    total=$((PASS + FAIL))
    for f in report-latex/report.tex docs/REPORT.md README.md; do
        if grep -qE '(passed: |— )[0-9]+( checks)?' "$f" \
           && ! grep -qE "(passed: ${total}([^0-9]|$)|${total} checks)" "$f"; then
            echo "  ${RED}STALE COUNT${RST}: $f does not say ${total} checks"
            FAIL=$((FAIL + 1))
        fi
    done
fi

[[ $FAIL -eq 0 ]] || exit 1
