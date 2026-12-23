# Massively Multi-Agent Manipulation via Wave32 Vulkan Genetic RHEA — `ccc` Design Doc

> **Goal:** Build a GPU-accelerated, massively multi-agent **6/7-DOF Robotic Arm Path Planning & Shared-Workspace Manipulation** stack powered by **Vulkan Compute (Wave32-optimized) Genetic RHEA** (Rolling Horizon Evolutionary Algorithm), composed from reusable `ccc` plugin repositories with a deterministic CPU real-time safety shield.

---

## 1. Problem Statement & Why Wave32 Vulkan Genetic RHEA

**Challenge Problem:** **16 to 64+ Articulated 6/7-DOF Robotic Arms** operating in a dense, overlapping shared workspace with dynamic pick-and-place targets and moving obstacles—plus a **1,024-agent throughput stress benchmark**.

**Why This Problem?**
- Local gradient/QP controllers (CBF, APF, Jacobian IK) frequently deadlock in shared multi-arm workspaces due to non-convex joint-space obstacles, elbow-flip singularities, and mutual weaving.
- **Genetic RHEA** explores multiple joint-space homotopy classes in parallel every control tick.
- **Wave32 Subgroups** (`gl_SubgroupSize == 32`) map almost 1:1 onto a 32-individual RHEA population per agent, enabling register-resident multi-generation evolution with **zero workgroup barriers and zero shared-memory atomics** for selection, elitism, and crossover.

---

## 2. Design Principles & `ccc` Fit

1. **Coarse-Grained GPU Compute Island, Tiny POD Boundaries:**
   - All $N$ arms' forward kinematics, collision checks, and RHEA generations run inside Vulkan Compute dispatches on a dedicated `gpu_compute` thread (`CCC_CAP_VULKAN_COMPUTE`, `CCC_DET_NON_DETERMINISTIC`).
   - Only compact, flat `[T; N]` POD structs cross `ccc` thread boundaries (winning joint commands to CPU safety, decimated joint angles + top-K rollout ribbons to visualization).
2. **Hard RT Safety Around a Stochastic GPU Planner:**
   - A deterministic CPU `safety_rt` thread (`allow_heap = false`, `deterministic = true`) enforces joint limits, torque/velocity bounds, and exact capsule-capsule minimum-distance braking, consuming the GPU planner's output via an `overwrite_oldest` async bridge with a **deadline watchdog fallback** (hold/brake) if a GPU frame stalls.
3. **Worker-Thread GPU Ownership (`on_thread_start` / `on_thread_stop`):**
   - Vulkan `VkInstance` / `VkDevice` / compute queues and persistent VRAM arenas are created cleanly on the GPU worker thread in `on_thread_start()` and torn down in `on_thread_stop()`.
4. **Reproducible GPU Evolution + Boundary Replay:**
   - Every tick's mutation/crossover kernel is seeded from `ctx.rand_u64()` using counter-based **Philox-4x32** RNG keyed by `(tick_seed, agent_id, lane_id, gen)`, while `ccc` Boundary Replay guarantees deterministic downstream replay of safety and visualization.
5. **Sim-to-Real Symmetry:**
   - Keeping `arm_world_vk` (ground-truth sim) separate from `rhea_planner_vk` (which runs its own fast internal GPU rollout model) allows swapping the simulator for real arm hardware drivers in Layer 4 Lua with zero planner changes.

---

## 3. Core `ccc` Prerequisite (Minimal Layer 1 Addition)

- **ELF Gatekeeper Waiver (`runtime/elf_verifier.cpp`):** Allow `DT_NEEDED` on `libvulkan.so.1` **only when** a plugin declares `CCC_CAP_VULKAN_COMPUTE` (and Layer 4 Lua explicitly grants it).
- **Zero-Copy Same-Thread VRAM Sharing:** A thin `vk_context_svc.so` service plugin on the `gpu_compute` thread exposes `opaque VkDeviceCtx` / `opaque VkBufferRef` handles so `arm_world_vk` and `rhea_planner_vk` share SSBOs directly in VRAM without PCIe readbacks.

---

## 4. System Topology & Dataflow

```mermaid
flowchart LR
    subgraph GPU_Thr ["gpu_compute (60–100 Hz, CAP_VULKAN_COMPUTE, non-det)"]
        CTX["vk_context_svc.so\n(Shared VkDevice, Queue,\nVRAM Arena & Timeline Semaphores)"]
        WORLD["arm_world_vk.so\n(Batched 7-DOF Dynamics +\nMoving Obstacles on GPU)"]
        RHEA["rhea_planner_vk.so\n(Wave32 Genetic RHEA:\n32 candidates × H steps × G gens)"]
        WORLD -->|ArmSceneVk@v1| RHEA
        RHEA -->|ArmCmdBatch@v1| WORLD
        CTX -.->|VkContext@v1| WORLD
        CTX -.->|VkContext@v1| RHEA
    end

    subgraph RT_Safe ["safety_rt (200 Hz, deterministic, allow_heap=false)"]
        SHIELD["arm_safety_shield.so\n(Joint/Vel/Torque Clamp +\nEmergency Brake Watchdog)"]
    end

    subgraph BG_Viz ["viz_bg (60 Hz, allow_heap=true)"]
        VIZ["opengl_arm_viz.so\n(Instanced Capsules, Target\nMarkers & Top-K RHEA Ribbons)"]
    end

    RHEA -->|"ArmCmdBatch@v1\n(overwrite_oldest + watchdog)"| SHIELD
    SHIELD -->|"ArmCmdBatch@v1\n(async bridge)"| WORLD
    WORLD -->|"ArmVizFrame@v1\n(overwrite_oldest)"| VIZ
    RHEA -->|"RheaVizTraj@v1\n(overwrite_oldest)"| VIZ
```

---

## 5. Multi-Repo Breakdown

Each repository lives as a standalone directory in `/home/aaron-ma/dc_repos/`, builds out-of-tree against `find_package(ccc REQUIRED)`, and installs its artifacts into `~/.local/ccc`.

| Repository | Layer | Installed Artifacts | Role |
| :--- | :--- | :--- | :--- |
| **`arm_contracts`** | Layer 2 | `.idl` files, `contracts.lock`, generated `*_tx`/`*_rx` bridges | Flat `[T; N]` POD contracts (`ArmKinematics`, `RheaDebug`, `VkContext`). |
| **`vk_compute_core`** | Layer 3 | `vk_context_svc.so` | Reusable Vulkan 1.3 compute device, Wave32 subgroup enforcement (`VK_EXT_subgroup_size_control`), SPIR-V pipeline loader, VRAM ring/arena allocator. |
| **`arm_world_vk`** | Layer 3 | `arm_world_vk.so` | Batched GPU forward kinematics, damped joint dynamics, moving workspace obstacles, ground-truth collision metrics, Tier-2 VRAM `save_state`/`load_state`. |
| **`rhea_planner_vk`** | Layer 3 | `rhea_planner_vk.so` (+ swappable `ik_apf_baseline.so`) | Wave32 Genetic RHEA compute pipelines (warm-start, rollout, subgroup tournament/crossover, coupled neighbor tubes). |
| **`arm_safety_rt`** | Layer 3 + Leaf | `libkinematics_c99.a`, `arm_safety_shield.so` | Zero-heap deterministic CPU safety shield & fallback brake controller. |
| **`viz_arm_3d`** | Layer 3 | `opengl_arm_viz.so` (or Vulkan viz) | Renders articulated arm capsules, swept safety envelopes, live RHEA candidate "ghost" trajectories, and per-arm focus HUD. |
| **`demo_multi_arm_rhea`** | Layer 4 | Pure Lua systems (`systems/*.lua`) | Zero-C++ mission topologies (16-arm sorting table, 64-arm assembly wall, 1024-arm benchmark, RHEA vs. IK hot-swap). |

---

## 6. Layer 2 Contracts (`arm_contracts`)

Leveraging `ccc_idl` fixed-size `[T; N]` POD arrays:

### 6.1 `ArmKinematics @ v1`
- **`ArmJoints`**: `agent_id: u32`, `q: [f32; 7]`, `qd: [f32; 7]`, `target_pos: Vec3f`, `target_quat: Quatf`.
- **`ArmCmd`**: `agent_id: u32`, `qd_des: [f32; 7]`, `fitness: f32`, `min_clearance_m: f32`, `in_fallback: u8`.
- **`ArmCmdBatch`**: `stamp: TimestampNs`, `count: u32`, `cmds: [ArmCmd; 64]`.
- **`IArmCmdSink`**: `on_cmds(batch: ArmCmdBatch) -> bool` (async-bridgeable with `overwrite_oldest`).

### 6.2 `RheaDebug @ v1`
- **`EeRibbon`**: `agent_id: u32`, `ee_pts: [Vec3f; 16]`, `fitness: f32`, `is_elite: u8`.
- **`RheaVizBatch`**: `stamp: TimestampNs`, `count: u32`, `ribbons: [EeRibbon; 32]`.
- **`IRheaVizSink`**: `on_ribbons(batch: RheaVizBatch) -> bool` (async-bridgeable with `overwrite_oldest`).

### 6.3 `VkContext @ v1`
- `opaque VkDeviceCtx`, `opaque VkBufferRef` — zero-copy same-thread handle passing on `gpu_compute`.

---

## 7. Wave32 GPU Simulation & Genetic RHEA Kernel Architecture

### 7.1 Subgroup-to-Population Mapping (`subgroupSize == 32`)
Enforce Wave32 at pipeline creation via `VK_PIPELINE_SHADER_STAGE_CREATE_REQUIRE_FULL_SUBGROUPS_BIT` + `VkPipelineShaderStageRequiredSubgroupSizeCreateInfo { .requiredSubgroupSize = 32 }`:
- **1 Wave32 (32 lanes) = 1 Agent's 32-individual RHEA population** (for larger populations like 64 or 128, use 2–4 Waves per agent with 1 lightweight LDS exchange per generation).
- **1 Workgroup = 4 Wave32s (128 threads) = 4 Agents**, maximizing occupancy on both AMD RDNA (native Wave32) and NVIDIA (native Warp32).

### 7.2 Register-Resident Multi-Generation Kernel (Zero Global Memory Round-Trips)
Instead of launching separate kernels for mutate → rollout → evaluate → select → crossover, execute **$G = 4..8$ full RHEA generations inside a single compute dispatch**:

1. **Coalesced Load & Warm-Start (Once per Dispatch):**
   - Load the arm's current joint state $(q_0, \dot{q}_0)$, target pose, and **previous tick's elite chromosome** shifted left by 1 step ($\mathbf{u}_{1..H-1}$ + random tail) into registers.
   - Lane `0` retains the pure warm-started elite (elitism guarantee); Lanes `1..31` apply Philox-4x32 Gaussian/Cauchy mutations at multi-scale exploration sigmas (lanes `1..15` fine local refinement, lanes `16..31` large homotopy-jumping perturbations).
   - **Compact Spline Chromosome:** Encode each candidate as **$K = 4$ piecewise-linear / cubic B-spline knot deltas** over horizon $H = 16$ steps ($4 \times 7 = 28$ `f16`/`f32` values per lane), staying completely VGPR-resident with zero register spilling.

2. **Batched Forward Kinematics & Collision Evaluation (In-Register):**
   - Unroll $t = 0..H-1$: integrate $q_{t+1} = \text{clamp}(q_t + \dot{q}_t \Delta t)$, compute 7 link transforms using compact **unit dual-quaternions** (or 3×4 affine transforms) in registers → 7 link capsules `(p_a, p_b, r)`.
   - Evaluate branchless capsule-capsule squared distance against:
     - **Self-collision** (non-adjacent links).
     - **Static/dynamic workspace obstacles** (preloaded into workgroup `shared` memory / LDS).
     - **Neighbor arm predicted tubes** (fetched via a **3D spatial hash / coarse bounding-sphere grid** so each arm only tests its 2–4 immediate neighbors, achieving $O(N)$ scaling instead of $O(N^2)$).
   - Accumulate scalar fitness:
     $$J^{(l)} = w_{\text{goal}} d_{\text{EE}}^2 + w_{\text{ori}} d_{\text{quat}}^2 + w_{\text{col}} \Phi_{\text{pen}} + w_{\text{smooth}} \|\Delta \dot{q}\|^2 + w_{\text{manip}} \Phi_{\text{singularity}}$$

3. **Zero-Barrier Subgroup Selection & Crossover (Pure Wave32 Intrinsics):**
   - **Elitism:**
     ```glsl
     float best_J = subgroupMin(J);
     uint elite_lane = findLSB(subgroupBallot(J == best_J).x);
     ```
   - **Tournament Selection (Register-Only):** Each lane compares $J$ against `subgroupShuffleXor(J, mask)` across 2–3 butterfly rounds—zero `shared` memory, zero `barrier()`.
   - **Crossover:** Lane $l$ pulls parent genes from `elite_lane` and its tournament winner via `subgroupShuffle(gene, parent_lane)` (BLX-$\alpha$ or uniform crossover) + annealed mutation for generation $g + 1$.

4. **Single Coalesced Write-Back:**
   - Only `elite_lane` writes the winning shifted chromosome back to the warm-start SSBO, emits the first action $\dot{q}_0^*$ to `ArmCmdBatch`, and writes its predicted capsule tube for the next tick's neighbor coordination.

### 7.3 Multi-Agent Coupling (Preventing Symmetric Oscillation)
- **Pass 1 — Spatial Grid Build:** Hash each arm's predicted horizon bounding spheres into a flat GPU uniform grid (or Morton-sorted cell list).
- **Pass 2 — Coupled Wave32 RHEA:** Arms evolve against neighbors' predicted capsule tubes from the previous tick. Apply **priority-staggered or damped updates** (checkerboard / agent-ID priority cost weighting + soft reciprocity penalty) to prevent symmetric oscillation.
- **Pass 3 — Ground-Truth GPU Step + Double-Buffered Readback:** `arm_world_vk` integrates true dynamics and copies the compact POD summary to host-visible staging memory (double-buffered to avoid CPU stalls).

---

## 8. Challenge Scenarios & Benchmarks

1. **Scenario A — 16-Arm Shared Sorting Table (Visual Showcase):**
   - 16 7-DOF arms ringed around a central workspace exchanging targets across the table center, with a sweeping overhead gantry obstacle.
   - Displays live **RHEA elite + runner-up end-effector ribbons** snapping around blocked paths in real time.
2. **Scenario B — RHEA vs. Local IK/APF Hot-Swap Demo (`ccc` Showcase):**
   - Run the exact same tight-workspace deadlock seed with `ik_apf_baseline.so` (arms stall/lock up) → swap 1 line in Lua to `rhea_planner_vk.so` (arms weave cleanly around each other).
3. **Scenario C — 1,024-Arm Throughput Stress Benchmark (Headless):**
   - Measures total rollouts/sec ($1024 \text{ arms} \times 32 \text{ lanes} \times 6 \text{ gens} \times 16 \text{ steps} \approx 3.1\text{M}$ FK + collision evaluations per tick), GPU dispatch time (ms), and collision-free completion rate.

---

## 9. Phased Milestones

- **M0 (`depcontrol`):** Add `CCC_CAP_VULKAN_COMPUTE` → `libvulkan.so.1` gatekeeper allowlist in `runtime/elf_verifier.cpp` + unit test.
- **M1 (Foundation):** `arm_contracts` + `vk_compute_core` (Wave32 subgroup enforcement, SPIR-V compilation in CMake via `glslc`) + single-arm Wave32 RHEA prototype.
- **M2 (Multi-Agent GPU Coupling):** Spatial hash neighbor grid + predicted capsule tubes + 16-arm and 64-arm coupled RHEA + `arm_world_vk` Tier-2 VRAM snapshot hooks.
- **M3 (Safety, Viz & Demos):** `arm_safety_rt` CPU shield + watchdog fallback, `viz_arm_3d` instanced capsule & RHEA ribbon renderer, and `demo_multi_arm_rhea` Lua scenarios.
