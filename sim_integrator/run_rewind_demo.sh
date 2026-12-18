#!/usr/bin/env bash
set -euo pipefail

# Live 3D Instant Rewind Demo:
# Flies 150 deterministic ticks (1.5s) in cyan -> rewinds 100 ticks back to tick 50 ->
# re-flies the exact same trajectory bit-for-bit in bright gold!
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
exec "$SCRIPT_DIR/run_viz.sh" \
    --replay \
    --replay-pace-ms 12 \
    --ticks 200 \
    --rewind 150 100 \
    --metrics \
    "$@"
