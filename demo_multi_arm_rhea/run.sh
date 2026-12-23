#!/usr/bin/env bash
set -euo pipefail

CCC_PREFIX="${CCC_PREFIX:-$HOME/.local/ccc}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

SCENARIO="sorting_16arm"
if [ $# -gt 0 ] && [[ "$1" != -* ]]; then
    SCENARIO="$1"
    shift
fi

LUA_FILE="$SCRIPT_DIR/systems/${SCENARIO}.lua"
if [ ! -f "$LUA_FILE" ]; then
    echo "Unknown scenario: $SCENARIO (expected $LUA_FILE)" >&2
    exit 1
fi

LOCK_ARGS=()
for f in "$CCC_PREFIX"/share/ccc/contracts/*/contracts.lock; do
    [ -f "$f" ] && LOCK_ARGS+=(--contracts-lock "$f")
done

exec "$CCC_PREFIX/bin/ccc_host" \
    "$LUA_FILE" \
    --plugin-dir "$CCC_PREFIX/lib/ccc/plugins" \
    "${LOCK_ARGS[@]}" \
    "$@"
