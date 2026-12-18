# viz_opengl

Standalone OpenGL 3D visualizer plugin repo for ccc (`opengl_6dof_viz.so`).
Consumes the `SimTelemetry@v1` contract installed by `sim_6dof` and renders the 6-DOF vehicle pose, body axes, ground grid, and trajectory trail in real time.

## Controls
- **Left-click drag:** Orbit camera
- **Mouse wheel:** Zoom in/out
- **R:** Reset camera
- **ESC / Close window:** Close visualizer

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
cmake --install build --prefix ~/.local/ccc
```
