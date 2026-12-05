#!/usr/bin/env bash
# ---------------------------------------------------------------------------
#  Source formatting check.
#
#  Deliberately NOT a clang-format run. The sources use column alignment that
#  a general-purpose formatter cannot model and therefore destroys: aligned
#  trailing comments on member initialiser lists, aligned assignments in
#  consecutive statements, and short guard bodies kept on one line because
#  they express one idea. Reformatting mechanically made the code measurably
#  worse, so this checks the invariants that are objective instead.
#
#    - no tab characters
#    - no trailing whitespace
#    - every file ends with a newline
#    - no line wider than 95 columns (so printed listings do not wrap)
#    - no "using namespace std" in a header
#
#  Run with:  make stylecheck
# ---------------------------------------------------------------------------
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

MAXCOL=95
fail=0

# The QNX stub headers are reference declarations copied from the SDP, not
# project source; they are checked for nothing but their existence.
files=$(git ls-files '*.cpp' '*.h' 2>/dev/null | grep -v '^tools/qnx-stub/' || true)
if [[ -z "$files" ]]; then
    echo "no source files found"; exit 1
fi

report() { echo "  FAIL: $1"; fail=1; }

for f in $files; do
    if grep -q $'\t' "$f"; then
        report "$f contains tab characters"
    fi
    if grep -qE '[[:blank:]]+$' "$f"; then
        n=$(grep -cE '[[:blank:]]+$' "$f")
        report "$f has trailing whitespace on $n line(s)"
    fi
    if [[ -s "$f" && -n "$(tail -c1 "$f")" ]]; then
        report "$f does not end with a newline"
    fi
    long=$(awk -v m="$MAXCOL" 'length>m {print FNR" ("length")"}' "$f" | head -3)
    if [[ -n "$long" ]]; then
        report "$f has lines wider than $MAXCOL columns: $(echo $long | tr '\n' ' ')"
    fi
    if [[ "$f" == *.h ]] && grep -qE '^\s*using namespace std\s*;' "$f"; then
        report "$f pulls namespace std into every translation unit that includes it"
    fi
done

n=$(echo "$files" | wc -w)
if [[ $fail -eq 0 ]]; then
    echo "  style OK: $n source files, no tabs, no trailing whitespace,"
    echo "            all newline-terminated, none wider than $MAXCOL columns"
fi
exit $fail
