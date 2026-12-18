# nav_local_3d

Reusable 3D local collision-avoidance plugins built against `robotics_contracts` (`MotionControl@v1`).

## Components
- `libcbf3d.a` — Depth-1 pure C99 zero-dependency 3D Control Barrier Function + reciprocal half-space solver
- `nav_cbf_orca.so` — `MEM_STATIC_ONLY` deadlock-free 3D CBF/ORCA multi-agent & obstacle navigator with trajectory rollout
- `nav_apf.so` — `MEM_STATIC_ONLY` Artificial Potential Field baseline (drop-in swappable for A/B comparison)

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libcbf3d.a
cmake --install build --prefix ~/.local/ccc
```
