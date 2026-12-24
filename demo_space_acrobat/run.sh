#!/usr/bin/env bash
set -euo pipefail

CCC_PREFIX="${CCC_PREFIX:-$HOME/.local/ccc}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

SCENARIO="${1:-binary_slalom_viz}"
shift || true

exec "$CCC_PREFIX/bin/ccc_host" "$SCRIPT_DIR/systems/${SCENARIO}.lua" \
    --plugin-dir "$CCC_PREFIX/lib/ccc/plugins" \
    --contracts-lock "$ROOT_DIR/space_contracts/contracts/contracts.lock" \
    "$@"
