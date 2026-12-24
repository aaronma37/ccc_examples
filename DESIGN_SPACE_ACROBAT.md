# Orbital Acrobatics & 1v1 Gravity Dogfights via GPU-Parallel RL — `ccc` Design Doc

> **Goal:** Build a visually striking, SOTA **GPU-Accelerated Spacecraft Acrobatics & 1v1 Dogfight** stack powered by **2,048-way VRAM-resident RL (GRPO / ES)**, **Tier-1 + Tier-2 "Bullet-Time" Save/Reload Branching**, and a **Zero-Heap Deterministic RT Safety Shield**, composed from reusable `ccc` plugin repositories.

---

## 1. Why This Problem & Why It Looks Cool

Standard RL demos train offline for hours and replay a single policy on flat, constant-gravity terrain. This stack showcases what **`ccc`'s deterministic Save/Reload + Massive Vulkan Parallelism** can do that standard Python/PyTorch loops cannot:

1. **Complex, Coupled Spacecraft Dynamics:** A real aerospace vehicle—gimbaled main engine with spool lag, quantized bang-bang RCS thrusters, saturating 3-axis reaction wheels, shifting mass/inertia as fuel burns, and optional thruster-damage faults—where classical PID/LQR breaks down.
2. **Multi-Body Gravitational Challenges:** Orbiting binary asteroids, $J_2$ oblate gravity wells, gravity-gradient torque, and unstable saddle pockets—forcing the RL policy to exploit **gravity-assist slingshots** and **retrograde flip-burns** instead of fighting gravity.
3. **Live "Bullet-Time" Multiverse Branching (Save/Reload + 2,048 GPU Worlds):** At any knife-edge maneuver (or automatic near-miss trigger), snapshot the exact Tier-1 + Tier-2 VRAM state, fork **2,048 parallel counterfactual timelines** from that exact tick, render the top 64 translucent "ghost" ships fanning out in 3D, converge on the winning maneuver in seconds, and hot-reload into the live flight.
4. **Direct Bridge to 1v1 Space Dogfights:** The exact same ship, gravity arena, and VRAM snapshot engine scales directly to **1v1 Self-Play Dogfights** with **Counterfactual Kill-Cams**.

---

## 2. System Topology & `ccc` Thread Architecture

```mermaid
flowchart LR
    subgraph GPU_Thr ["gpu_compute (60–100 Hz, CAP_VULKAN_COMPUTE)"]
        CTX["vk_context_svc.so\n(Shared VkDevice, Queue,\nVRAM Arena & Semaphores)"]
        SIM["space_sim_vk.so\n(2,048-Env RK4 Multi-Body Gravity +\nComplex Ship + Tier-2 save/load)"]
        RL["space_rl_vk.so\n(VRAM-Resident MLP Policy +\nGRPO / ES Trainer & Brancher)"]
        SIM -->|SpaceObsBatch@v1| RL
        RL -->|SpaceCmdBatch@v1| SIM
        CTX -.->|VkContext@v1| SIM
        CTX -.->|VkContext@v1| RL
    end

    subgraph RT_Safe ["safety_rt (200 Hz, deterministic, allow_heap=false)"]
        SHIELD["space_safety_shield.so\n(G-Limit, Fuel Reserve &\nTumble-Recovery Watchdog)"]
    end

    subgraph BG_Viz ["viz_bg (60 Hz, allow_heap=true)"]
        VIZ["opengl_space_viz.so\n(Gravity Contours, Rings, Plumes,\n64-Way Ghost Multiverse & HUD)"]
    end

    RL -->|"SpaceCmd@v1\n(overwrite_oldest + watchdog)"| SHIELD
    SHIELD -->|"SpaceCmd@v1\n(async bridge)"| SIM
    SIM -->|"SpaceVizFrame@v1\n(overwrite_oldest)"| VIZ
    SIM -->|"GhostVizBatch@v1\n(Bullet-Time ribbons)"| VIZ
```

### Core `ccc` Guarantees Preserved
- **Zero PCIe Round-Trips During Training/Branching:** `space_sim_vk.so` and `space_rl_vk.so` share SSBOs directly in VRAM via `vk_context_svc.so` (`VkContext@v1`).
- **Deterministic Reference & Boundary Replay:** `liborbital_c99.a` provides an exact C99 RK4 reference plant for CPU unit tests and `--replay --ticks N` verification.
- **1-Line Lua Hot-Swapping:** Swap `space_rl_vk.so` for `pid_orbital_baseline.so` or `rhea_space_hybrid.so` in Layer 4 Lua—even mid-flight from a saved `.snap` file.

---

## 3. Complex Spacecraft Dynamics

Every ship in the simulation models coupled 6-DOF + internal actuator dynamics:

| Subsystem | Physical Model | Why It Challenges Control |
| :--- | :--- | :--- |
| **Main Engine** | 1× high-thrust engine with 2-axis gimbal ($\pm 12^\circ$), 1st-order thrust spool lag ($\tau_{\text{spool}}$), and specific impulse fuel burn | Must pitch/yaw the entire hull to brake or change orbital plane; delayed thrust response |
| **Pulsed RCS** | 12× quantized / minimum-impulse-bit (MIB) nozzles (4 pitch/yaw/roll/translation clusters) with cooldown & shared propellant | Discrete bang-bang impulses; cannot hover smoothly; supports **fault-injection mask** (dead nozzles) |
| **Reaction Wheels** | 3-axis internal flywheels with torque limit $\tau_w$ and momentum saturation $\mathbf{h}_{\max}$ | Silent fine pointing until saturated—requiring an **RCS momentum dump** maneuver |
| **Mass & Inertia** | $m(t) = m_{\text{dry}} + m_{\text{fuel}}(t)$, shifting CoM $\mathbf{r}_{\text{cm}}(t)$ and inertia tensor $\mathbf{I}(t)$ | Thrust-to-weight and rotational coupling drift continuously throughout the course |
| **Gravity Gradient** | $\boldsymbol{\tau}_{\text{gg}} = \frac{3\mu}{r^3} (\hat{\mathbf{r}} \times \mathbf{I}\hat{\mathbf{r}})$ near massive bodies | Low-altitude slingshots actively twist non-aligned hulls |

### Integration Scheme
- **4th-Order Runge-Kutta (RK4)** at $\Delta t = 10\,\text{ms}$ (100 Hz physics, 2 sub-steps per 50 Hz RL control tick) for position $\mathbf{p}$, velocity $\mathbf{v}$, unit quaternion $\mathbf{q}$, angular rate $\boldsymbol{\omega}$, wheel momentum $\mathbf{h}_w$, and propellant mass $m_f$.

---

## 4. Gravitational Arena & Acrobatic Ring Courses

### 4.1 Multi-Body Gravity Field
Rather than static downward gravity, the arena computes analytical multi-body + oblate perturbations:
$$\mathbf{a}_{\text{grav}}(\mathbf{p}, t) = \sum_{i=1}^{K} \left( -\frac{\mu_i}{\|\mathbf{r}_i\|^3 + \epsilon^3} \mathbf{r}_i + \mathbf{a}_{J_2, i}(\mathbf{r}_i) \right), \quad \mathbf{r}_i = \mathbf{p} - \mathbf{p}_i(t)$$
- **Binary Asteroid Slalom:** Two dense asteroids orbiting a shared barycenter, creating curving slingshot corridors and an unstable $L_1$ saddle pocket between them.
- **Oblate Ringed Planetoid:** Strong $J_2$ equatorial bulge enabling fast plane-change slingshots at low periapsis.
- **Orbital Debris / Moving Hazards:** Predictable Keplerian boulders forcing 3D barrel-roll evasions.

### 4.2 Acrobatic Rings (Gates)
Rings aren't just spheres to touch—each gate encodes an acrobatic challenge:
- **Standard Orbital Ring:** Moving along a slow Keplerian orbit; scores velocity + fuel efficiency.
- **Bank-Aligned / Slot Ring:** Requires matching a target roll/bank angle ($\pm 15^\circ$) to slip through a narrow structural slot.
- **Side-Slip / Retro-Flip Gate:** Requires passing through the ring with nose pointed $\ge 90^\circ$ off velocity vector (forcing a mid-ring "Cobra" or retro-brake flip).

---

## 5. SOTA RL + Save/Reload + Massive Parallelism

### 5.1 VRAM-Resident GRPO / ES Training (2,048 Parallel Ships)
- **Compact Policy Network:** 3-layer MLP (`obs_dim ≈ 42 → 128 → 128 → act_dim = 7`) stored in `f16`/`f32` SSBOs, evaluated across 2,048 environments in a single Vulkan Compute dispatch.
- **Group Relative Policy Optimization (GRPO) / Evolution Strategies:**
  - Every rollout batch of $G = 32$ or $64$ ships sharing an initial state computes **group-relative advantages** $A_i = \frac{R_i - \mu_R}{\sigma_R + \epsilon}$ directly in Wave32 subgroup registers (`subgroupAdd`, `subgroupMax`)—requiring **no separate value critic network** and zero host synchronization.
- **Deterministic GPU Seeding:** Philox-4x32 RNG keyed by `(tick_seed, env_id, step)` so training runs and counterfactual branches are reproducible.

### 5.2 "Bullet-Time" Multiverse Branching (Save/Reload Killer Feature)
```mermaid
sequenceDiagram
    participant Hero as Hero Ship (Live 1x)
    participant Snap as Tier-1 + Tier-2 VRAM Snapshot
    participant GPU as 2,048 Parallel GPU Worlds
    participant Viz as OpenGL 3D Ghost Renderer

    Hero->>Snap: Press [B] or Auto-Trigger near tough gate (save_state)
    Snap->>GPU: Fork 2,048 identical clones from exact VRAM state
    GPU->>GPU: Run 64-step stochastic rollouts + GRPO policy update (50-200ms)
    GPU->>Viz: Stream top-64 ghost trajectories & elite winner
    Viz-->>Hero: Display 64 translucent ghost timelines fanning out
    GPU->>Hero: Hot-load refined policy + restore_state(Snap)
    Hero->>Hero: Execute clean acrobatic maneuver through ring
```

1. **Snapshot Ring:** `space_sim_vk.so` maintains a zero-heap ring buffer of recent VRAM states (`save_state` / `load_state`) plus Tier-1 arena snapshots (`--save-snapshot` / `--load-snapshot`).
2. **Instant Forking:** When a ship is about to miss a spinning gate or suffer a thruster fault, rewind 1.5 seconds, fork **2,048 parallel branches** from that exact state, refine the policy on that local bottleneck in `< 1` second, and resume cleanly.

### 5.3 Fault-Adaptation Demo (`broken_rcs_recovery`)
- Fly cleanly through the first 3 gates → inject a **stuck/dead RCS thruster** at Gate 4 → watch the ship start tumbling → auto-rewind 1.5 seconds to pre-fault snapshot → fork 2,048 parallel GPU sims with the *damaged* actuator mask → converge on an asymmetric spin-stabilized compensation policy → reload and clear the remaining gates.

---

## 6. Phase 2: Bridge to 1v1 Space Dogfights

Once the solo acrobatics stack is solid, **1v1 Dogfights** reuse 100% of the physics, gravity arena, and VRAM snapshot infrastructure:

- **Combat Mechanics (Energy + Geometry, Not Arcade HP):**
  - Forward-mounted narrow-cone **Pulse Laser / Railgun** requiring sustained nose-on-target tracking ($< 5^\circ$ cone + range) while managing **thermal buildup** and **propellant budget**.
  - **Gravity-Slingshot Ambush:** Ships dive around the binary asteroids to gain kinetic energy and ambush from above the orbital plane.
- **SOTA MARL Training & Demos:**
  - **1,024-Match VRAM Self-Play:** 1,024 parallel 1v1 arenas running simultaneously in Vulkan Compute with a frozen **League Snapshot Pool** of past champion policies.
  - **Counterfactual Kill-Cam (Save/Reload):** Pause 1.5 seconds before a lethal shot, rewind to the Tier-2 VRAM snapshot, and fork **1,024 evasive rollouts** for the losing ship—proving visually whether a desperate gravity-whip dodge existed, and feeding that exact state back into training.

---

## 7. Multi-Repo Breakdown (`dc_repos`)

| Repository | Layer | Installed Artifacts | Role |
| :--- | :--- | :--- | :--- |
| **`space_contracts`** | Layer 2 | `.idl` files, `contracts.lock`, `*_tx`/`*_rx` bridges | Flat POD contracts (`SpaceShip@v1`, `GravityArena@v1`, `SpaceControl@v1`, `GhostViz@v1`). |
| **`space_sim_vk`** | Layer 3 + Leaf | `liborbital_c99.a`, `space_sim_vk.so` | C99 RK4 reference + 2,048-env Vulkan Compute multi-body gravity & complex ship sim + Tier-2 `save_state`/`load_state`. |
| **`space_rl_vk`** | Layer 3 | `space_rl_vk.so`, `pid_orbital_baseline.so` | VRAM-resident MLP policy, Wave32 GRPO/ES trainer, Bullet-Time brancher, and classical baseline for A/B hot-swap. |
| **`viz_space_3d`** | Layer 3 | `opengl_space_viz.so` | 3D OpenGL renderer: gravity equipotential grids, orbiting asteroids, glowing gates, thruster plumes, 64-way ghost multiverse, & aerospace HUD. |
| **`demo_space_acrobat`** | Layer 4 | Pure Lua systems (`systems/*.lua`) | `binary_slalom`, `broken_rcs_recovery`, `bullet_time_branch`, `baseline_vs_rl`, and Phase 2 `dogfight_1v1`. |

---

## 8. Layer 2 Contracts (`space_contracts`)

- **`SpaceShipState` (`SpaceShip@v1`):** `pos: Vec3f`, `vel: Vec3f`, `quat: Quatf`, `omega: Vec3f`, `wheel_rpm: [f32; 3]`, `gimbal: [f32; 2]`, `fuel_kg: f32`, `rcs_fault_mask: u32`, `thermal: f32`.
- **`SpaceCmd` (`SpaceControl@v1`):** `main_throttle: f32`, `gimbal_des: [f32; 2]`, `wheel_torque: [f32; 3]`, `rcs_bits: u16` (12 quantized nozzles).
- **`GravityBody` & `RingGate` (`GravityArena@v1`):** Fixed arrays (`[GravityBody; 8]`, `[RingGate; 16]`) with `mu`, `j2`, `radius`, `pos`, `vel`, `gate_quat`, `required_bank_rad`, `gate_flags`.
- **`GhostVizBatch` (`GhostViz@v1`):** `count: u32`, `ribbons: [GhostRibbon; 64]` (each 24 decimated `Vec3f` points + `Quatf` + `fitness: f32` + `is_winner: u8`).

---

## 9. Visual Design ("Make It Look Cool")

To make the demo immediately readable and jaw-dropping in `viz_space_3d`:
- **Warped Gravity-Well Grid:** A translucent 3D wireframe/contour plane beneath the arena that visibly **dips and warps** around moving asteroids, plus subtle tidal vector arrows near periapsis.
- **Aerospace Ship & Plumes:** Articulated 3D hull with glowing gimbaled main bell (orange-blue Mach diamond plume), crisp white/cyan **pulsed RCS puffs** firing from the exact corner nozzles, and a 3-axis reaction-wheel saturation ring on the HUD.
- **Acrobatic Gates:** Holographic hexagonal/circular rings with **bank-angle chevrons** and color coding (cyan = next gate, gold = retro/slot trick gate, green = cleared).
- **Bullet-Time Ghost Multiverse:** When branching (`B`), the camera smoothly orbits as **64 translucent ghost ships** fan out along glowing spline trails—fading losers to dim violet and highlighting the winning trajectory in bright gold before the hero ship snaps into motion.

---

## 10. Phased Milestones

- **M0 — Contracts & Deterministic Leaf (`space_contracts`, `liborbital_c99.a`):**
  - Lock Layer 2 IDLs; implement C99 RK4 multi-body gravity + complex ship dynamics; pass `ccc_host --verify-leaf`.
- **M1 — 2,048-Env Vulkan Sim + Tier-2 Save/Reload (`space_sim_vk`):**
  - Port RK4 + ship + ring-gate scoring to Vulkan Compute via `vk_context_svc.so`; validate numerical parity against `liborbital_c99.a`; implement Tier-2 `save_state`/`load_state` ring.
- **M2 — 3D Space Visualizer & Classical Baseline (`viz_space_3d`, `pid_orbital_baseline.so`):**
  - Render gravity contours, orbiting asteroids, ship plumes, and gates; demonstrate classical PID failing/stalling on tight binary-gravity bank gates.
- **M3 — VRAM-Resident GRPO RL + Bullet-Time Branching (`space_rl_vk`, `demo_space_acrobat`):**
  - Live 2,048-env on-GPU training (`binary_slalom`), `B`-key Bullet-Time ghost multiverse branching, and `broken_rcs_recovery` mid-flight fault adaptation.
- **M4 — 1v1 Gravity Dogfights (`dogfight_1v1`):**
  - Add 2-ship engagement cones, thermal/fuel scoring, 1,024-match VRAM self-play league, and Counterfactual Kill-Cam rewind.
