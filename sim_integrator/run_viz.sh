#!/usr/bin/env bash
set -euo pipefail

CCC_PREFIX="${CCC_PREFIX:-$HOME/.local/ccc}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

LOCK_ARGS=()
for f in "$CCC_PREFIX"/share/ccc/contracts/*/contracts.lock; do
    [ -f "$f" ] && LOCK_ARGS+=(--contracts-lock "$f")
done

PLUGIN_ARGS=()
if [ -d "$SCRIPT_DIR/local_plugins" ]; then
    PLUGIN_ARGS+=(--plugin-dir "$SCRIPT_DIR/local_plugins")
fi
PLUGIN_ARGS+=(--plugin-dir "$CCC_PREFIX/lib/ccc/plugins")

exec "$CCC_PREFIX/bin/ccc_host" \
    "$SCRIPT_DIR/systems/mission_viz.lua" \
    "${PLUGIN_ARGS[@]}" \
    "${LOCK_ARGS[@]}" \
    "$@"
