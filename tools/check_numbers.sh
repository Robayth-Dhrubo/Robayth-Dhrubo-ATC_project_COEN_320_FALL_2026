#!/bin/sh
# Every timing figure in this project traces back to tools/rma.cpp, which is fed
# the values measured by scripts/run_tests.sh. The report, its readable copy and
# the schedulability note all quote those results, so an edit to one of them can
# silently leave the others claiming something the tool no longer computes. This
# script recomputes the headline figures and fails if any document disagrees.
#
# Prose rounds (976.350 ms reads better as 976.4 ms in a sentence), so a value
# counts as quoted if the document carries it at full precision or rounded to
# one or two decimals. A document that quotes a genuinely different number, which
# is the mistake worth catching, matches none of those.
#
# Wired into run_tests.sh and make_submission.sh. Re-measuring on QNX means
# updating the defaults in tools/rma.cpp and the figures each document quotes;
# this check tells you which ones you missed.
set -e
cd "$(dirname "$0")/.."

[ -x build/rma ] || make --no-print-directory all >/dev/null

out=$(./build/rma)
chain=$(printf  '%s' "$out" | awk '/collision prediction =/{print $(NF-1)}')
util=$(printf   '%s' "$out" | awk '/Total utilisation/{gsub(/[()%]/,"",$NF); print $NF}')
margin=$(printf '%s' "$out" | awk '/^ *margin/{print $(NF-1)}')

echo "rma reports: chain=${chain} ms  U=${util}%  margin=${margin} ms"

# Does $2 quote the value $1 at full precision, or rounded to 2 or 1 decimals?
quotes() {
    v=$1; f=$2
    for r in "$v" "$(printf '%.2f' "$v")" "$(printf '%.1f' "$v")"; do
        grep -qF "$r" "$f" && return 0
    done
    return 1
}

fail=0
for f in report-latex/report.tex docs/REPORT.md docs/SCHEDULABILITY.md; do
    bad=''
    for v in "$chain" "$util" "$margin"; do
        quotes "$v" "$f" || bad="$bad $v"
    done
    if [ -n "$bad" ]; then
        echo "  MISMATCH: $f does not quote:$bad"
        fail=1
    else
        echo "  ok: $f"
    fi
done

# No document may still quote a figure this project has superseded. Checking only
# that the current numbers appear somewhere in a file cannot catch a stale one
# left in a sentence, which is how the abstract kept its old utilization figure.
while IFS= read -r v; do
    case "$v" in ''|\#*) continue ;; esac
    for f in report-latex/report.tex docs/REPORT.md docs/SCHEDULABILITY.md; do
        if grep -qF "$v" "$f"; then
            echo "  RETIRED FIGURE: $f still quotes $v"
            fail=1
        fi
    done
done < tools/retired_figures.txt

if [ $fail -ne 0 ]; then
    echo "FAILED: a document disagrees with tools/rma. Update it, or update rma's"
    echo "        measured defaults if the numbers were re-measured."
    exit 1
fi
echo "PASSED: report, readable copy and schedulability note all agree with rma."
