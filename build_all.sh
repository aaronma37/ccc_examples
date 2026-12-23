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

# 0. Canonical CONOPS-Agnostic General Robotics Core Stack
build_and_install robotics_core_contracts
build_and_install robotics_core_plugins libse3_c99.a libctrl_c99.a liblinalg_c99.a libtraj_c99.a

# 1. Multi-Agent Perception & Navigation Stack (reusable robotics plugins)
build_and_install robotics_contracts
build_and_install world_sim_3d        libgeom3d.a
build_and_install perception_3d       libcluster3d.a
build_and_install nav_local_3d        libcbf3d.a
build_and_install viz_robotics_3d

# 2. 6-DOF Rigid-Body Stack
build_and_install sim_6dof            libmath6dof.a
build_and_install viz_opengl

# 3. Wave32 Vulkan Genetic RHEA Multi-Arm Manipulation Stack
build_and_install arm_contracts
build_and_install vk_compute_core
build_and_install arm_world_vk
build_and_install rhea_planner_vk
build_and_install arm_safety_rt       libkinematics_c99.a
build_and_install viz_arm_3d

# 4. 3D Flapping-Wing Ornithopter Stack (uses 10 canonical core plugins)
build_and_install ornithopter_contracts
build_and_install ornithopter_sim     libornithopter_aero_c99.a
build_and_install viz_ornithopter_3d

echo "========================================"
echo "All ccc_examples plugins built and installed to $CCC_PREFIX"
echo "========================================"
