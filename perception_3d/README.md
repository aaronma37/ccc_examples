# perception_3d

Reusable 3D LiDAR point-cloud clustering and temporal obstacle/agent tracking plugin built against `robotics_contracts` (`ObstacleMap@v1`).

## Components
- `libcluster3d.a` — Depth-1 pure C99 zero-dependency Euclidean spatial clustering with front-surface LiDAR bias compensation
- `lidar_cluster_tracker.so` — `MEM_STATIC_ONLY` multi-agent obstacle tracker with $\alpha\text{–}\beta$ velocity estimation and exponential confidence decay

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libcluster3d.a
cmake --install build --prefix ~/.local/ccc
```
