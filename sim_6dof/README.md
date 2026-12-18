# sim_6dof

Standalone 6-DOF rigid-body simulation built out-of-tree against the installed **ccc Core SDK** (`find_package(ccc)`).

## Architecture
- **Layer 2 Contracts (`contracts/`):** `RigidBody@v1`, `ForceModel@v1`, `SimTelemetry@v1` (locked in `contracts/contracts.lock`)
- **Depth-1 Leaf Library (`leaf_libs/math6dof/`):** Pure C99 zero-dependency quaternion & vector math (`--verify-leaf` clean)
- **Layer 3 Plugins (`plugins/`):**
  - `rigid_body_6dof`: Passive `MEM_STATIC_ONLY` 6-DOF rigid-body integrator (linear + Euler gyroscopic rotational dynamics)
  - `gravity_drag_model`: Passive `MEM_STATIC_ONLY` gravity, body-frame thrust, and linear/angular drag model
  - `sim_stepper`: Periodic 100 Hz orchestrator on `physics_rt`
  - `telemetry_sink`: Passive telemetry logger on `telemetry_bg`, connected via auto-generated `sim_telemetry` async bridge (`wire_async`)

## Build & Run
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)

# Verify Depth-1 leaf library gatekeeper
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libmath6dof.a

# Deterministic virtual-clock replay (50 steps = 0.5s sim time)
~/.local/ccc/bin/ccc_host systems/sim_6dof.lua \
  --plugin-dir build/plugins \
  --contracts-lock contracts/contracts.lock \
  --replay --ticks 50 --metrics

# Live multi-threaded run
~/.local/ccc/bin/ccc_host systems/sim_6dof.lua \
  --plugin-dir build/plugins \
  --contracts-lock contracts/contracts.lock \
  --duration-ms 300 --metrics
```
