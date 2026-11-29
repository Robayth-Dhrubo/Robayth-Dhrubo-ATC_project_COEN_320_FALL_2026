#!/usr/bin/env bash
# ---------------------------------------------------------------------------
#  Build the submission package.
#
#  The project description asks for two things:
#    - "a copy of the well-commented source and a set of samples, i.e., input
#       files, for testing on the QNX real-time platform"
#    - "no less than 10 pages of report"
#
#  This assembles exactly that, verifies it rather than assuming it, and
#  leaves a zip in submission/.
# ---------------------------------------------------------------------------
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

NAME="COEN320_ATC_Dhrubo"
STAGE="submission/$NAME"
ZIP="submission/$NAME.zip"

echo "building the submission package..."

# 1. the report. report-latex/report.tex is the SUBMITTED report: it carries
#    the title page, the student declaration and the figures. docs/REPORT.md is
#    the repository's readable copy of the same material. Both are rebuilt here
#    so neither can lag behind an edit.
make --no-print-directory -C report-latex
cp report-latex/report.pdf submission/COEN320_ATC_Report.pdf
python3 tools/make_report_pdf.py > /dev/null &&     mv submission/COEN320_ATC_Report.pdf /tmp/_md_report.pdf 2>/dev/null || true
cp report-latex/report.pdf submission/COEN320_ATC_Report.pdf

# 2. the project files must be valid for both required architectures
python3 tools/check_cproject.py

# 3. the QNX code paths must still type-check
make --no-print-directory qnxcheck

rm -rf "$STAGE" "$ZIP"
mkdir -p "$STAGE"

# Source: the three Momentics projects, complete and self-contained.
for p in Lab4_ATC ATC_Computer Display; do
    mkdir -p "$STAGE/$p"
    cp -r "$p/src" "$STAGE/$p/"
    cp "$p/.project" "$p/.cproject" "$p/Makefile.qcc" "$STAGE/$p/"
done

# The canonical shared sources, so a reader can see where the copies come from.
cp -r common "$STAGE/common"

# Samples for testing on the QNX platform.
cp -r input "$STAGE/input"

# Build and verification tooling, scripts and documentation.
cp -r scripts tools "$STAGE/"
mkdir -p "$STAGE/docs"
cp docs/*.md docs/sample_frame.txt "$STAGE/docs/"
cp Makefile README.md .gitignore "$STAGE/"
cp submission/COEN320_ATC_Report.pdf "$STAGE/"
# The report source travels with the submission.
mkdir -p "$STAGE/report-latex"
cp report-latex/report.tex report-latex/Makefile    report-latex/sample_frame.txt "$STAGE/report-latex/"

# Nothing built, nothing from a run.
find "$STAGE" -name '*.o' -o -name '*.d' -o -name 'build' -type d \
     -o -name 'build-*' -type d -o -name '__pycache__' -type d \
     | xargs -r rm -rf

( cd submission && zip -qr "$NAME.zip" "$NAME" )

echo
echo "verifying the package..."
fail=0
need=(
  "$NAME/COEN320_ATC_Report.pdf"
  "$NAME/Lab4_ATC/.cproject"      "$NAME/Lab4_ATC/src/Aircraft.cpp"
  "$NAME/Lab4_ATC/src/Radar.cpp"
  "$NAME/ATC_Computer/.cproject"  "$NAME/ATC_Computer/src/ComputerSystem.cpp"
  "$NAME/ATC_Computer/src/OperatorConsole.cpp"
  "$NAME/Display/.cproject"       "$NAME/Display/src/Display.cpp"
  "$NAME/Display/src/Renderer.cpp"
  "$NAME/input/planes_low.txt"    "$NAME/input/planes_medium.txt"
  "$NAME/input/planes_high.txt"   "$NAME/input/planes_overload.txt"
  "$NAME/input/planes_collision.txt"
  "$NAME/README.md"               "$NAME/docs/REPORT.md"
)
listing="$(cd submission && unzip -Z1 "$NAME.zip")"
for f in "${need[@]}"; do
    if ! grep -qxF "$f" <<< "$listing"; then
        echo "  MISSING: $f"; fail=1
    fi
done

pages=$(pdfinfo submission/COEN320_ATC_Report.pdf | awk '/^Pages:/{print $2}')
if [[ "$pages" -lt 10 ]]; then
    echo "  REPORT TOO SHORT: $pages pages, minimum is 10"; fail=1
fi

if grep -q "November 30, 2026" report-latex/report.tex; then
    echo "  CHECK: the report title page says 'November 30, 2026'."
    echo "         Set \\submissiondate in report-latex/report.tex to the real date."
fi

n=$(wc -l <<< "$listing")
size=$(du -h "$ZIP" | cut -f1)
echo
if [[ $fail -eq 0 ]]; then
    echo "  package OK: $ZIP ($n entries, $size, report $pages pages)"
else
    echo "  package INCOMPLETE"; exit 1
fi
