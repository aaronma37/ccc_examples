# robotics_contracts

Reusable Layer 2 `ccc` IDL contracts and auto-generated cross-thread async bridges for 3D robotics stacks (simulation, range/LiDAR sensing, obstacle perception, local motion control, and 3D visualization).

## Contracts
- `WorldScene@v1` — Generic 3D multi-agent & obstacle world simulation interface
- `RangeScan@v1` — Generic 3D LiDAR / range-sensor scan interface
- `ObstacleMap@v1` — Generic 3D perceived obstacle & dynamic track map
- `MotionControl@v1` — Generic 3D local collision-avoidance & trajectory rollout
- `VizStream@v1` — Generic cross-thread SPSC visualization packet stream (`viz_stream_tx.so` / `viz_stream_rx.so`)

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
cmake --install build --prefix ~/.local/ccc
```
