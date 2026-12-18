# viz_robotics_3d

Reusable SDL2 + OpenGL 3D robotics visualizer plugin (`opengl_robotics_viz.so`) implementing `VizStream::IVizSink` from `robotics_contracts`.

## Features
- Shaded 3D procedural quadrotors with tilting attitude, spinning rotors, and projected ground shadows
- Toggleable **Reality vs. Robot Perception** layers:
  - `L`: Live LiDAR rays & hit point cloud
  - `P`: Perceived obstacle volumes (opacity scaled by tracker confidence)
  - `G`: Cycle Ground-Truth obstacle mode (Ghost / Solid / Hidden)
  - `V`: Planned trajectories, flight trails, velocity vectors, & avoidance links
  - `1`–`8` / `0`: Focus & follow Drone *k* (isolates *only* Drone *k*'s perception!) vs. full swarm overview
  - `Space`: Pause / Resume, `R`: Reset camera, `ESC`: Quit

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
cmake --install build --prefix ~/.local/ccc
```
