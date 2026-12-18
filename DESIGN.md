# Multi-Agent Perception & Navigation Demo — `ccc` Architecture Design Doc

> **Goal:** Build a visually compelling, challenging robotics demo (**Autonomous Multi-Agent 3D Navigation with Onboard LiDAR Perception in an Unknown Cluttered Environment**) composed entirely from **reusable, stack-agnostic `ccc` plugin repositories**.

---

## 1. Design Principles

1. **Reusable Plugins First, Demo Second:** Every Layer 2 contract and Layer 3 plugin is designed to be domain-generic (world sim, 3D raycast LiDAR, point-cloud clustering/tracking, 3D CBF/ORCA local avoidance, generic 3D robotics visualizer). The demo itself is purely a **Layer 4 Lua integrator** (`demo_swarm_perception`) with zero C++ code.
2. **Strict Separation of Ground Truth vs. Robot Belief:** Navigation plugins *never* read ground-truth obstacle or neighbor state. They operate exclusively on `ObstacleMap@v1` produced by the perception plugin from noisy, occluded `RangeScan@v1` sensor returns.
3. **Showcase `ccc` Superpowers:**
   - **Multi-repo contract composition** via `~/.local/ccc` and `contracts.lock`.
   - **Multi-rate RT + async isolation:** deterministic `allow_heap = false` physics/sensor/control loops bridged via lock-free SPSC queues to non-RT OpenGL visualization.
   - **Drop-in plugin hot-swapping:** swap `nav_apf.so` ↔ `nav_cbf_orca.so` (or solo ↔ cooperative perception) with one line in Lua or `./local_plugins/`.
   - **Deterministic replay & snapshot rewind:** capture a near-miss or deadlock mid-flight, swap a plugin, and deterministically replay from the exact same physical state.
4. **Visual Storytelling ("See What the Robot Sees"):** The OpenGL visualizer renders both **Ground Truth** (subtle/translucent) and **Robot Perception** (live LiDAR rays, hit points, reconstructed obstacle volumes, uncertainty/decay, planned trajectories, and avoidance links) with per-agent focus mode.

---

## 2. System Topology & Dataflow

```mermaid
flowchart LR
    subgraph RT_Phys ["physics_rt (100 Hz, deterministic, allow_heap=false)"]
        WORLD["multi_agent_world.so\n(6-DOF Swarm Dynamics +\nStatic/Moving Obstacles)"]
        LIDAR["lidar_raycaster.so\n(Noisy 3D Raycast LiDAR\nwith Occlusion)"]
        ORCH["sim_orchestrator.so\n(Fixed-dt Tick Driver)"]
        ORCH -->|WorldSim@v1| WORLD
        ORCH -->|WorldSim@v1| LIDAR
    end

    subgraph RT_Perc ["perception_rt (25 Hz, deterministic)"]
        PERC["lidar_cluster_tracker.so\n(Clustering + Temporal\nVelocity Tracking)"]
    end

    subgraph RT_Nav ["nav_rt (50 Hz, deterministic, allow_heap=false)"]
        NAV["nav_cbf_orca.so\n(or nav_apf.so)\n(3D CBF / ORCA Avoidance)"]
    end

    subgraph BG_Viz ["viz_bg (60 Hz, allow_heap=true)"]
        VIZ["opengl_robotics_viz.so\n(SDL2 + OpenGL 3D Scene,\nPerception Overlays & HUD)"]
    end

    LIDAR -->|"RangeScan@v1\n(async bridge)"| PERC
    PERC -->|"ObstacleMap@v1\n(async bridge)"| NAV
    NAV -->|"MotionControl@v1\n(async bridge)"| WORLD
    ORCH -->|"VizStream@v1\n(overwrite_oldest)"| VIZ
    PERC -->|"VizStream@v1\n(overwrite_oldest)"| VIZ
    NAV -->|"VizStream@v1\n(overwrite_oldest)"| VIZ
```

*(Note: For Milestone 1, `physics_rt`, `perception_rt`, and `nav_rt` can run either on a single deterministic RT thread with decimated ticks—100 Hz / 25 Hz / 50 Hz—or across dedicated threads via `ccc_add_async_bridge`, keeping `viz_bg` isolated on its own 60 Hz non-RT thread.)*

---

## 3. Multi-Repo Breakdown (Reusable Across Stacks)

Each repository lives as a standalone directory in `/home/aaron-ma/dc_repos/`, builds out-of-tree against `find_package(ccc REQUIRED)`, and installs its artifacts into `~/.local/ccc`.

| Repository | Layer | Installed Artifacts | Cross-Stack Reuse Value |
| :--- | :--- | :--- | :--- |
| **`robotics_contracts`** | Layer 2 | `.idl` files, `contracts.lock`, auto-generated `*_tx`/`*_rx` async bridges | Shared standard vocabulary for *any* `ccc` robotics stack (drones, rovers, arms, landers). |
| **`world_sim_3d`** | Layer 3 + Leaf | `libgeom3d.a` (Depth-1 C99), `multi_agent_world.so`, `lidar_raycaster.so`, `sim_orchestrator.so` | Reusable 3D primitive world, multi-body dynamics, and deterministic noisy 3D LiDAR simulator. |
| **`perception_3d`** | Layer 3 + Leaf | `libcluster3d.a` (Depth-1 C99), `lidar_cluster_tracker.so`, `coop_map_fuser.so` *(M3)* | Sensor-driven spatial perception & dynamic obstacle tracking usable with sim *or* real LiDAR. |
| **`nav_local_3d`** | Layer 3 + Leaf | `libcbf3d.a` (Depth-1 C99), `nav_cbf_orca.so`, `nav_apf.so` | Plug-and-play local obstacle & multi-agent collision avoidance controllers. |
| **`viz_robotics_3d`** | Layer 3 | `opengl_robotics_viz.so` | Generic SDL2/OpenGL 3D robotics visualizer driven purely by `VizStream@v1` (replaces single-body viz). |
| **`demo_swarm_perception`** | Layer 4 | Pure Lua systems (`systems/*.lua`) + run/rewind scripts | Zero-C++ mission integrator composing the stack into challenge scenarios. |

---

## 4. Layer 2 Contracts (`robotics_contracts`)

All contracts use flat, RT-safe POD structs (zero heap allocation) sized to compile-time upper bounds (e.g., `MAX_AGENTS = 8`, `MAX_OBSTACLES = 32`, `MAX_RAYS_PER_AGENT = 128`). *(Exact fixed-array / batching syntax will be aligned with `ccc_idl` during Milestone 1.)*

### 4.1 `WorldScene @ v1`
- **`AgentState`**: `agent_id`, `pos (Vec3f)`, `vel (Vec3f)`, `quat (Quatf)`, `omega (Vec3f)`, `radius_m`, `goal_pos (Vec3f)`.
- **`WorldObstacle`**: `obstacle_id`, `shape_type` (cylinder / sphere / box), `pos (Vec3f)`, `vel (Vec3f)`, `half_extents (Vec3f)` (radius/height for cylinder).
- **`IWorldSim`**: `step(dt_s)`, `apply_cmd(agent_id, accel_cmd)`, `get_agent(agent_id, out)`, `get_obstacle(idx, out)`, `counts(out_agents, out_obstacles)`.

### 4.2 `RangeScan @ v1`
- **`RaySample`**: `dir_world (Vec3f)`, `range_m (f32)`, `hit (u8)`, `hit_kind (u8)` (none / static / dynamic / agent).
- **`AgentScan`**: `stamp`, `agent_id`, `sensor_pos (Vec3f)`, `max_range_m`, `ray_count`, rays payload.
- **`IRangeScanner`**: `scan_agent(agent_id, out_scan)`.
- **`IRangeScanSink`**: `on_scan(scan)` (async-bridgeable).

### 4.3 `ObstacleMap @ v1`
- **`PerceivedObstacle`**: `track_id`, `pos (Vec3f)`, `vel (Vec3f)`, `radius_m (f32)`, `confidence (f32)` (`0..1`, decays when unobserved), `is_agent (u8)`, `last_seen_ns`.
- **`AgentPerception`**: `stamp`, `agent_id`, `obstacle_count`, perceived obstacle list.
- **`IPerceptionProvider`**: `update_from_scan(scan)`, `get_map(agent_id, out_map)`.

### 4.4 `MotionControl @ v1`
- **`NavSetpoint`**: `agent_id`, `goal_pos (Vec3f)`, `max_speed_mps`, `max_accel_mps2`, `safety_radius_m`.
- **`VelocityCmd`**: `stamp`, `agent_id`, `vel_des (Vec3f)`, `accel_ff (Vec3f)`, `yaw_des (f32)`, `min_clearance_m (f32)`, `in_avoidance (u8)`.
- **`TrajectoryRollout`**: `agent_id`, `point_count`, predicted 3D horizon points (`8–12` samples over `1.5–2.0 s`).
- **`ILocalNavigator`**: `compute_cmd(agent_state, perceived_map, setpoint, out_cmd, out_rollout)`.

### 4.5 `VizStream @ v1` (Generic Robotics Visualization Protocol)
Designed so `viz_robotics_3d` works for *any* future `ccc` stack without knowing about swarms:
- **`VizEntity`**: `id`, `kind` (quadrotor / rover / obstacle_cyl / obstacle_sphere / obstacle_box / goal_marker), `layer` (ground_truth / perceived), `pos`, `vel`, `quat`, `scale (Vec3f)`, `rgba (u32)`, `alpha_override`.
- **`VizRayBatch`**: `owner_id`, `origin (Vec3f)`, ray endpoints + hit flags.
- **`VizPolyline`**: `owner_id`, `kind` (trail / planned_path / avoidance_link), `rgba`, 3D points.
- **`VizMetrics`**: `sim_time_s`, `step_idx`, `min_separation_m`, `collision_count`, `active_tracks`, `rt_loop_us`.
- **`IVizSink`**: `begin_frame(metrics)`, `push_entity(...)`, `push_rays(...)`, `push_polyline(...)`, `end_frame()` (bridged asynchronously with `overflow = "overwrite_oldest"`).

---

## 5. Robotics Algorithms (Challenge & Technical Depth)

### 5.1 Physics & Sensor Simulation (`world_sim_3d`)
- **6-DOF Tilt-Coupled Quadrotor Dynamics:** Each drone integrates translational acceleration (with velocity/accel clamping & drag) and computes realistic body attitude (`quat`) aligning thrust vector $\vec{a} + \vec{g}$ with body $+Z$ via smooth PD attitude tracking—so drones visibly bank into turns and pitch forward when accelerating!
- **Deterministic 3D Raycast LiDAR:** Multi-ring 3D fan (e.g., 3 elevation rings $\times$ 24–32 azimuth rays = 72–96 rays/agent, configurable) raycasting against analytic cylinders, spheres, boxes, and neighboring drones. Injects deterministic Xoshiro/PCG Gaussian range noise ($\sigma \approx 0.03\text{ m}$) and configurable dropout rate.
- **Dynamic Hazards:** Moving cylindrical/spherical obstacles patrolling deterministic paths so perception *must* track velocities and update continuously.

### 5.2 Perception & Tracking (`perception_3d`)
- **Hit Filtering & Clustering:** Converts valid LiDAR hits to world 3D points and performs fast grid/Euclidean clustering (`libcluster3d.a`, zero-heap static buffers) into bounding spheres `(center, radius)`.
- **Temporal Data Association & Velocity Estimation:** Matches clusters frame-to-frame via nearest-neighbor gating; runs an $\alpha\text{–}\beta$ filter per track to estimate obstacle/neighbor velocity $\hat{\vec{v}}$.
- **Visibility & Confidence Decay:** Tracks not re-observed decay in confidence over time (`confidence *= exp(-dt / tau)`), visually fading in the UI and letting you see "stale belief" vs. "fresh observation" when a moving hazard leaves a drone's FOV.
- **Cooperative Map Fusion *(Milestone 3)*:** Optional plugin that merges `ObstacleMap@v1` across drones within a configurable comms radius—dramatically improving navigation around blind corners.

### 5.3 Multi-Agent Local Navigation (`nav_local_3d`)
- **`nav_cbf_orca.so` (Primary):**
  - Computes nominal goal-seeking velocity $\vec{v}_{\text{nom}}$ toward `goal_pos`.
  - Enforces **3D Control Barrier Functions (CBF)** + **Reciprocal Velocity Obstacle (ORCA-style) half-space constraints** against all perceived obstacles (inflated by safety margin + confidence/velocity lookahead) and tracked neighbors.
  - Includes a subtle deterministic right-hand / altitude symmetry breaker to prevent antipodal head-on deadlocks.
  - Rolls out a 1.5 s kinematic preview trajectory for visualization.
- **`nav_apf.so` (Baseline for Hot-Swap Demo):**
  - Simple attractive + inverse-distance repulsive potential field. Works in open space, but visibly oscillates or stalls in dense obstacle bottlenecks—making the `ccc` plugin swap immediately compelling.

---

## 6. Visualization & UX Spec (`viz_robotics_3d`)

Built on **SDL2 + OpenGL** (matching [viz_opengl](file:///home/aaron-ma/dc_repos/viz_opengl/CMakeLists.txt)) with clean modern-looking shaded 3D rendering:

### Visual Polish
- **Lighting & Depth:** Clean studio dark-slate theme, directional key light + hemisphere ambient shading, crisp anti-aliased ground grid, and **projected soft ground shadows** under every drone and obstacle so 3D altitude reads effortlessly.
- **Procedural 3D Quadrotors:** Cross-frame body, 4 colored rotor discs (spinning proportionally to thrust), forward nose indicator, and glowing per-drone ID color.
- **Perception Visual Language:**
  - **Ground Truth Obstacles:** Subtle translucent dark-grey wireframe/ghosts when undiscovered; solid muted geometry when toggled on.
  - **LiDAR Beams:** Crisp faint rays from sensor origin + bright cyan/amber hit points on contact.
  - **Perceived Obstacles:** Glowing translucent emerald/orange bounding volumes whose opacity tracks `confidence`—you literally watch the arena "light up" as drones explore it!
  - **Planner Overlay:** Smooth glowing trajectory ribbons ahead of each drone, short trailing wake behind, and red/yellow tension lines between drones when CBF avoidance is actively engaging.

### Interactive Controls
| Input | Action |
| :--- | :--- |
| **Left-Drag / Scroll / Right-Drag** | Orbit / Zoom / Pan camera |
| **`0`** | Swarm overview camera (all drones' perception visible) |
| **`1` – `8`** | Focus & follow Drone *k* (isolates *only* Drone *k*'s LiDAR rays, perceived map, and trajectory!) |
| **`L`** | Toggle LiDAR rays & hit point cloud |
| **`P`** | Toggle Perceived obstacle map & velocity vectors |
| **`G`** | Toggle Ground-truth obstacle visibility (Solid / Ghost / Hidden) |
| **`V`** | Toggle Planned trajectories & avoidance links |
| **`Space`** | Pause / Resume visualization |
| **`R`** | Reset camera |

---

## 7. Demo Choreography & `ccc` Showcase Scenarios (`demo_swarm_perception`)

1. **`antipodal_forest.lua` (Flagship Demo):**
   - 6 drones arranged on a 12 m circle must swap to opposite sides through an unmapped forest of 10–14 pillars + 2 patrolling moving hazards.
   - Pressing `1` shows a single drone discovering pillars in real time, tracking a moving hazard, and threading between two oncoming drones.
2. **`corridor_bottleneck.lua`:**
   - Two groups of 3 drones approach a narrow 3D arch/canyon from opposite ends, forcing smooth 3D vertical/lateral yielding.
3. **Plugin Hot-Swap & Rewind Demo (`run_swap_demo.sh`):**
   - Run with `nav_apf.so` → observe oscillation/stall in the forest → save/load deterministic snapshot → drop `nav_cbf_orca.so` into `./local_plugins/` → replay from the exact same tick and watch the swarm glide cleanly to every goal with zero collisions.

---

## 8. Phased Implementation Roadmap

### Milestone 1 — Core Reusable Spine & End-to-End MVP
- [ ] Create `robotics_contracts` with `WorldScene@v1`, `RangeScan@v1`, `ObstacleMap@v1`, `MotionControl@v1`, `VizStream@v1` (verified with `ccc_idl` + `contracts.lock`).
- [ ] Create `world_sim_3d` (`libgeom3d.a`, `multi_agent_world.so`, `lidar_raycaster.so`, `sim_orchestrator.so`) + unit/replay verification (`--verify-leaf` clean).
- [ ] Create `perception_3d` (`libcluster3d.a`, `lidar_cluster_tracker.so`).
- [ ] Create `nav_local_3d` (`libcbf3d.a`, `nav_cbf_orca.so`).
- [ ] Create `viz_robotics_3d` (`opengl_robotics_viz.so`) with shaded quadrotors, ground shadows, LiDAR rays, perceived obstacles, trajectories, and hotkeys (`0–8`, `L/P/G/V`).
- [ ] Create `demo_swarm_perception` with `antipodal_forest.lua` running smoothly end-to-end.
- **Definition of Done:** 6 drones deterministically swap through an unknown pillar forest using *only* LiDAR perception, zero collisions, smooth 60 FPS OpenGL visualization with per-drone focus mode.

### Milestone 2 — Dynamic Hazards & Visual Polish
- [ ] Add moving obstacles in `world_sim_3d` and velocity tracking in `perception_3d`.
- [ ] Upgrade `viz_robotics_3d` with on-screen HUD (sim time, min separation, active perception tracks, focused drone indicator, layer legend) and velocity/avoidance link overlays.
- [ ] Add `corridor_bottleneck.lua` scenario.

### Milestone 3 — `ccc` Superpowers: Hot-Swap & Cooperative Perception
- [ ] Add `nav_apf.so` baseline in `nav_local_3d` for side-by-side comparison.
- [ ] Add `coop_map_fuser.so` in `perception_3d` (optional shared perception within comms radius).
- [ ] Add deterministic snapshot/rewind + `./local_plugins/` hot-swap demo script in `demo_swarm_perception`.

---

## 9. Open Implementation Checks (Before Coding M1)
1. Confirm `ccc_idl` support for fixed-size arrays vs. batch/indexed streaming calls (determines whether `AgentScan` passes a fixed array of rays or streams via `begin_scan`/`push_ray`/`end_scan`).
2. Confirm `ccc_host` multi-producer wiring to a single `IVizSink` vs. routing viz frames through `sim_orchestrator.so` (routing through the orchestrator keeps a single lock-free SPSC bridge to `viz_bg` and guarantees frame-synchronized Ground Truth + Perception + Nav overlays!).
