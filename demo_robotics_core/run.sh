#!/usr/bin/env bash
set -euo pipefail

CCC_PREFIX="${CCC_PREFIX:-$HOME/.local/ccc}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

LOCK_ARGS=()
for f in "$CCC_PREFIX"/share/ccc/contracts/*/contracts.lock; do
    [ -f "$f" ] && LOCK_ARGS+=(--contracts-lock "$f")
done

# Usage: ./run.sh [system_name] [ccc_host args...]   (default system: selftest)
SYSTEM="selftest"
if [ $# -gt 0 ] && [ -f "$SCRIPT_DIR/systems/$1.lua" ]; then
    SYSTEM="$1"
    shift
fi

# Optional: prefer freshly built (not yet installed) plugins, e.g. RCP_BUILD_DIR=../robotics_core_plugins/build/plugins
EXTRA_DIRS=()
if [ -n "${RCP_BUILD_DIR:-}" ]; then
    EXTRA_DIRS+=(--plugin-dir "$RCP_BUILD_DIR")
fi

exec "$CCC_PREFIX/bin/ccc_host" \
    "$SCRIPT_DIR/systems/$SYSTEM.lua" \
    --plugin-dir "$SCRIPT_DIR/local_plugins" \
    "${EXTRA_DIRS[@]}" \
    --plugin-dir "$CCC_PREFIX/lib/ccc/plugins" \
    "${LOCK_ARGS[@]}" \
    "$@"
