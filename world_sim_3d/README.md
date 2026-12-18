# world_sim_3d

Reusable 3D multi-agent physics simulator, deterministic noisy 3D LiDAR raycaster, and multi-rate RT orchestrator built against `robotics_contracts`.

## Components
- `libgeom3d.a` — Depth-1 pure C99 zero-dependency 3D geometry, analytic raycasting, quaternion attitude, and deterministic PRNG leaf library
- `multi_agent_world.so` — `MEM_STATIC_ONLY` 6-DOF tilt-coupled multi-agent dynamics + static/dynamic 3D obstacles
- `lidar_raycaster.so` — `MEM_STATIC_ONLY` multi-ring 3D LiDAR simulator with occlusion, Gaussian noise, and dropouts
- `sim_orchestrator.so` — `MEM_STATIC_ONLY` multi-rate RT tick driver + synchronized `VizStream@v1` emitter

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libgeom3d.a
cmake --install build --prefix ~/.local/ccc
```
