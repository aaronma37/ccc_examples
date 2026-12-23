# ccc_examples

Example multi-repo robotics stacks built out-of-tree against the **ccc Core SDK** (`find_package(ccc)`). Each subdirectory is designed as an independent, reusable Layer 2 (contracts), Layer 3 (plugins + Depth-1 leaf libs), or Layer 4 (pure Lua integrator) repository.

---

## Repository Layout

### 0. Canonical CONOPS-Agnostic General Robotics Core Stack
Foundational contracts and zero-heap RT-safe plugins reusable across any robotics stack (UAVs, UGVs, manipulators, legged robots, marine/AUVs):
- **`robotics_core_contracts/`** *(Layer 2)* — 14 locked canonical contracts covering frames, state, safety, diagnostics, system and observation models, filtering, configuration spaces, planning, trajectories, and control. Generates cross-thread SPSC bridges for state estimate, safety status, diagnostics, and filter status.
- **`robotics_core_plugins/`** *(Layer 3 + Leaf)* — Implements all 23 listed plugin targets across frames/safety/diagnostics, plant and observation models, EKF/UKF/ESKF estimation, signal filtering, C-space and A*/RRT*/PRM planning, cubic/minimum-jerk trajectories, Pure Pursuit/Stanley tracking, and LQR/MPC/iLQR control. The C99 leaf libraries include SE(3), control, linear algebra, and trajectory math.
- **`demo_robotics_core/`** *(Layer 4 Integration Tests)* — Includes deterministic topologies for the foundational stack, estimation, planning, trajectory/tracking, and MIMO control. Run the main bridge test with `./run.sh --replay --ticks 400 --metrics`.

### 1. Multi-Agent 3D Perception & Navigation Stack
See [DESIGN.md](DESIGN.md) for the full architecture.
- **`robotics_contracts/`** *(Layer 2)* — Reusable stack-agnostic IDL contracts (`WorldScene@v1`, `RangeScan@v1`, `ObstacleMap@v1`, `MotionControl@v1`, `VizStream@v1`, `SimControl@v1`) + auto-generated cross-thread SPSC async bridges (`viz_stream_tx/rx`, `sim_control_tx/rx`).
- **`world_sim_3d/`** *(Layer 3 + Leaf)* — `libgeom3d.a`, `multi_agent_world.so` (6-DOF tilt-coupled swarm + static/dynamic obstacles + 24s checkpoint rewind ring), `lidar_raycaster.so` (deterministic noisy 3D multi-ring LiDAR with occlusion), and `sim_orchestrator.so`.
- **`perception_3d/`** *(Layer 3 + Leaf)* — `libcluster3d.a` and `lidar_cluster_tracker.so` (front-surface LiDAR clustering, $\alpha\text{–}\beta$ velocity estimation, confidence decay).
- **`nav_local_3d/`** *(Layer 3 + Leaf)* — `libcbf3d.a` + two drop-in swappable controllers: `nav_cbf_orca.so` (3D CBF/ORCA + rollout) and `nav_apf.so` (Artificial Potential Field baseline).
- **`viz_robotics_3d/`** *(Layer 3)* — Generic SDL2 + OpenGL 3D robotics visualizer (`opengl_robotics_viz.so`) with shaded quadrotors, ground shadows, toggleable perception layers, on-screen HUD, and live engine playback controls.
- **`demo_swarm_perception/`** *(Layer 4 Pure Lua)* — Mission topologies (`antipodal_forest`, `corridor_bottleneck`, `antipodal_apf_baseline`) and runner script.

### 2. 6-DOF Rigid-Body Simulation Stack
- **`sim_6dof/`** *(Layer 2 + Layer 3 + Leaf)* — 6-DOF rigid-body dynamics (`rigid_body_6dof.so`), gravity/drag (`gravity_drag_model.so`), stepper, and telemetry sink.
- **`viz_opengl/`** *(Layer 3)* — Standalone SDL2 + OpenGL 6-DOF visualizer (`opengl_6dof_viz.so`).
- **`sim_integrator/`** *(Layer 4 Pure Lua)* — Mission topology + deterministic rewind & cross-process save/load snapshot demos.

---

## Prerequisites
- **ccc Core SDK** installed to `~/.local/ccc` (or set `CCC_PREFIX=/path/to/ccc`)
- CMake `>= 3.20`, Ninja, C11 / C++20 compiler (Clang or GCC)
- SDL2 & OpenGL development libraries (e.g. `sudo apt install libsdl2-dev libgl-dev pkg-config`)

---

## Build & Install

### Quick Build (All Repos)
```bash
./build_all.sh
```
This builds every repository in dependency order, verifies all Depth-1 leaf libraries with `ccc_host --verify-leaf`, and installs all contracts and `.so` plugins into `~/.local/ccc`.

### Manual Per-Repo Build Order
```bash
for repo in robotics_contracts world_sim_3d perception_3d nav_local_3d viz_robotics_3d sim_6dof viz_opengl; do
    cmake -S "$repo" -B "$repo/build" -G Ninja -DCMAKE_PREFIX_PATH="$HOME/.local/ccc"
    cmake --build "$repo/build" -j"$(nproc)"
    cmake --install "$repo/build" --prefix "$HOME/.local/ccc"
done
```

---

## Running the Demos

### Multi-Agent Perception & Navigation
```bash
cd demo_swarm_perception

# 6 drones swapping through an unknown 3D pillar forest + 2 dynamic hazards (CBF/ORCA)
./run.sh antipodal_forest --duration-ms 60000

# Narrow 3D corridor bottleneck with moving hazard
./run.sh corridor_bottleneck --duration-ms 60000

# 1-line controller hot-swap comparison (naive APF vs CBF/ORCA)
./run.sh antipodal_apf_baseline --duration-ms 60000

# Deterministic virtual-clock replay + runtime metrics
./run.sh antipodal_forest --replay --ticks 800 --metrics
```

#### Interactive Visualizer Controls
- **Orbit / Pan / Zoom:** Left-drag / Right-drag / Scroll
- **Drone POV:** `1`–`6` (follow Drone *k* & isolate *only* its LiDAR rays, perceived map, and trajectory), `0` (Full Swarm)
- **Perception Layers:** `L` (LiDAR), `P` (Perceived Map), `G` (Ground Truth: Ghost / Solid / Hidden), `V` (Plans & Trails), `H` (HUD), `R` (Reset Camera)
- **Live Engine Playback (`SimControl@v1` → `physics_rt`):** `Space` (Pause/Resume), `Right` (Single-Step while paused), `Left` / `B` (Rewind real sim state), `[` / `]` (Sim speed `0.25x`–`4x`), `X` (Reset sim to `t=0`), `Enter` (`1x` Live)

### 6-DOF Rigid-Body & Snapshot/Rewind Demos
```bash
cd sim_integrator
./run_viz.sh --duration-ms 10000 --metrics
./run_rewind_demo.sh
./run_saveload_demo.sh
```
