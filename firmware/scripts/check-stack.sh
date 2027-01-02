#!/usr/bin/env bash
#
# check-stack.sh - how much stack an ARM image needs, from the
# compiler's own call graph.
#
#   scripts/check-stack.sh                  # build and report
#   scripts/check-stack.sh --limit 24576    # fail above this many bytes
#   BOARD=AERIALKIT_GHF435 scripts/check-stack.sh   # another board
#
# Builds the image again with -fcallgraph-info=su (GCC 10 or later) in its own
# directory, then tools/stack_report.py adds up the frames along the graph. Any
# arguments go to that script; see it for what the number is and is not. The
# flag goes on CC so that a caller's EXTRA_CFLAGS is not displaced.
#
# Needs arm-none-eabi-gcc on PATH, or CROSS=<prefix>. No board is involved.
set -euo pipefail

cross="${CROSS:-arm-none-eabi-}"
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
cd "$root"

if ! command -v "${cross}gcc" >/dev/null; then
    echo "check-stack: no ${cross}gcc on PATH" >&2
    exit 1
fi

# One directory per board: the report reads everything under it.
out="build/stack/${BOARD:-FEATHER_F405}"
make OUT="$out" CROSS="$cross" CC="${cross}gcc -fcallgraph-info=su" all >/dev/null

python3 tools/stack_report.py "$out" "$@"
