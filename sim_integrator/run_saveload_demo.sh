#!/usr/bin/env bash
set -euo pipefail

# Live 3D Save/Reload Demo across TWO separate processes:
#   Phase 1: Flies ticks 0..100 and saves Tier-1 arena snapshot `midflight.snap` at tick 100.
#   Phase 2: Boots a brand-new process with `--load-snapshot midflight.snap` and resumes
#            mid-air from the exact tick-100 6-DOF pose, velocity, and spin!
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SNAP="$SCRIPT_DIR/midflight.snap"

echo "=== Phase 1: Flying 0..100 ticks and saving snapshot at tick 100 ==="
"$SCRIPT_DIR/run_viz.sh" \
    --replay \
    --replay-pace-ms 12 \
    --ticks 100 \
    --save-at-tick 100 "$SNAP"

echo "=== Phase 2: Booting fresh process from saved snapshot (midflight.snap) ==="
"$SCRIPT_DIR/run_viz.sh" \
    --replay \
    --replay-pace-ms 12 \
    --load-snapshot "$SNAP" \
    --ticks 100 \
    --metrics
