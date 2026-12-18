#!/usr/bin/env bash
set -euo pipefail

CCC_PREFIX="${CCC_PREFIX:-$HOME/.local/ccc}"
ROOT_DIR="$(cd "$(dirname "$0")" && pwd)"

build_and_install() {
    local repo="$1"
    shift
    echo "========================================"
    echo "Building & installing: $repo"
    echo "========================================"
    cmake -S "$ROOT_DIR/$repo" -B "$ROOT_DIR/$repo/build" -G Ninja \
        -DCMAKE_PREFIX_PATH="$CCC_PREFIX"
    cmake --build "$ROOT_DIR/$repo/build" -j"$(nproc)"
    for leaf in "$@"; do
        "$CCC_PREFIX/bin/ccc_host" --verify-leaf "$ROOT_DIR/$repo/build/leaf_libs/$leaf"
    done
    cmake --install "$ROOT_DIR/$repo/build" --prefix "$CCC_PREFIX"
}

# 1. Multi-Agent Perception & Navigation Stack (reusable robotics plugins)
build_and_install robotics_contracts
build_and_install world_sim_3d        libgeom3d.a
build_and_install perception_3d       libcluster3d.a
build_and_install nav_local_3d        libcbf3d.a
build_and_install viz_robotics_3d

# 2. 6-DOF Rigid-Body Stack
build_and_install sim_6dof            libmath6dof.a
build_and_install viz_opengl

echo "========================================"
echo "All ccc_examples plugins built and installed to $CCC_PREFIX"
echo "========================================"
