#!/usr/bin/env bash
set -euo pipefail

CCC_PREFIX="${CCC_PREFIX:-$HOME/.local/ccc}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

LOCK_ARGS=()
for f in "$CCC_PREFIX"/share/ccc/contracts/*/contracts.lock; do
    [ -f "$f" ] && LOCK_ARGS+=(--contracts-lock "$f")
done

# Usage: ./run.sh [ornithopter_flight|ornithopter_headless] [ccc_host args...]
SYSTEM="ornithopter_flight"
if [ $# -gt 0 ] && [ -f "$SCRIPT_DIR/systems/$1.lua" ]; then
    SYSTEM="$1"
    shift
fi

exec "$CCC_PREFIX/bin/ccc_host" \
    "$SCRIPT_DIR/systems/$SYSTEM.lua" \
    --plugin-dir "$CCC_PREFIX/lib/ccc/plugins" \
    "${LOCK_ARGS[@]}" \
    "$@"
