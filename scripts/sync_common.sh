#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Copy the canonical shared sources from common/ into each QNX Momentics
# project's src/ folder.
#
# The three projects are deliberately self-contained: QNX Momentics imports a
# project directory as-is, so a project that reached outside its own tree for
# headers would need manual include-path configuration on every machine it is
# opened on. Keeping a copy in each src/ means "import project, press build"
# works, and this script is what stops the copies from drifting apart.
#
# Run it after editing anything in common/.
# ---------------------------------------------------------------------------
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

SHARED=(ATCConfig.h ATCPlatform.h Msg_structs.h ATCTimer.h ATCTimer.cpp
        qnx_compat.h qnx_compat.cpp)
PROJECTS=(Lab4_ATC ATC_Computer Display)

for proj in "${PROJECTS[@]}"; do
    mkdir -p "$proj/src"
    for f in "${SHARED[@]}"; do
        cp -f "common/$f" "$proj/src/$f"
    done
    echo "synced common/ -> $proj/src/"
done

echo "done: $(( ${#SHARED[@]} * ${#PROJECTS[@]} )) files refreshed"
