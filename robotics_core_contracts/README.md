# robotics_core_contracts

Canonical, CONOPS-agnostic Layer 2 `ccc` IDL contracts for general robotics stacks (UAVs, UGVs, manipulators, legged robots, marine/AUVs, and industrial automation).

## Design: the contract is the *problem*, the plugin is the *algorithm*

Each contract describes **one problem** at **one layer of abstraction**. Many algorithms can solve it, and each algorithm is a separate plugin you can swap in. Nothing algorithm-specific (EKF vs UKF, A* vs RRT*, LQR vs MPC) shows up in a contract. It only appears as an informational `algorithm_id` and in plugin config.

Where an algorithm needs knowledge of the **plant** or the **world**, that knowledge comes in through its own contract instead of being built into the algorithm:

```mermaid
flowchart LR
    subgraph Models["Injected knowledge (swappable)"]
        SM["SystemModel@v1<br/>IDynamicsModel / IObservationModel"]
        CS["ConfigSpace@v1<br/>IConfigSpace / IObstacleWorld"]
    end
    subgraph Algorithms["Algorithms (swappable)"]
        SF["StateFilter@v1<br/>EKF · UKF"]
        FC["FeedbackControl@v1<br/>LQR · MPC · iLQR"]
        PP["PathPlanning@v1<br/>A* · RRT* · PRM"]
    end
    SM --> SF
    SM --> FC
    CS --> PP
    PP -->|waypoints| TG["TrajectoryGeneration@v1<br/>cubic spline · min-jerk"]
    TG -->|reference| FC
    TG -->|reference| AX["AxisControl@v1<br/>PIDF bank"]
    PP -->|path| PT["PathTracking@v1<br/>pure pursuit · Stanley"]
    SF -->|x̂| FC
```

**Why this split matters:**
- **One plant model, two consumers.** `ekf_generic.so` and `lqr_controller.so` can be wired to the *same* `dynamics_models.so` instance, so the estimator and the controller can never disagree about the plant.
- **One world, many planners.** Planners only know the C-space, through validity, metric, and bounds queries. The same `planner_rrt_star.so` plans for a 2D point robot, a 3D drone, or a 7-DOF arm joint space, depending on which `ConfigSpace@v1` provider it's wired to.
- **Separate layers in the motion stack.** Geometric planning (untimed), time parameterization (smooth, limited), and tracking/feedback (closed loop) each get their own contract. Any stage can be replaced on its own.

### Shared conventions (across the N-D contracts)
| Topic | Rule |
|---|---|
| Vectors / matrices | Dense `f32` slices (`[]const f32` / `[]f32`). Matrices are **row-major**. |
| Covariance / weight specs | A slice of length `n` means **diagonal**. Length `n*n` means **full**. Any other length is rejected. |
| Angles | Bit *i* of an `angle_*_mask` marks component *i* as periodic on [-π, π]. Consumers wrap residuals and corrections. |
| Determinism | No wall-clock budgets. Iteration budgets and explicit seeds only, so `--replay` is bit-exact. |
| Errors | Functions return `false` on bad slice lengths or invalid state. Result structs carry a `status` code where relevant. |
| Zero-heap | Every contract can be implemented with fixed-capacity storage (`CCC_MEM_STATIC_ONLY`). |

## Contracts

### Foundation
- **`TransformTree@v1`** (`transform_tree.idl`): SE(3) coordinate-frame tree (`ITransformTree`).
- **`StateEstimate@v1`** (`state_estimate.idl`): 6-DOF navigation-state estimation from IMU plus pose aiding (`IStateEstimator`), and a cross-thread `IStateSink` stream (`state_estimate_tx/rx.so`). This is a fixed-schema, platform-level contract. For arbitrary state spaces, use `StateFilter@v1`.
- **`SafetyMonitor@v1`** (`safety_monitor.idl`): watchdogs, safety envelope, E-stop state machine (`ISafetySupervisor`), and `ISafetyStatusSink` (`safety_monitor_tx/rx.so`).
- **`Diagnostics@v1`** (`diagnostics.idl`): zero-heap health/fault bus (`IDiagnosticsSink`, `IDiagnosticsQuery`), with `diagnostics_tx/rx.so`.

### Models (injected knowledge)
- **`SystemModel@v1`** (`system_model.idl`): discrete-time plant `IDynamicsModel` (propagate, A/B linearization, Q, control bounds) and sensor `IObservationModel` (h(x), H, R per `sensor_id`). Used by both estimators and controllers.
- **`ConfigSpace@v1`** (`config_space.idl`): N-D C-space oracle `IConfigSpace` (validity, motion validity, metric, clearance, query stats), plus an optional workspace `IObstacleWorld` editor.

### Estimation & signal conditioning
- **`StateFilter@v1`** (`state_filter.idl`): generic N-D recursive Bayesian filter `IStateFilter` (reset / predict / update with NIS gating / get_state / get_covariance), and an `IFilterStatusSink` stream (`state_filter_tx/rx.so`).
- **`SignalFilter@v1`** (`signal_filter.idl`): multi-channel scalar filtering `ISignalFilter` (one-pole, biquads, notch, Butterworth, moving average, median).

### Planning & trajectory generation
- **`PathPlanning@v1`** (`path_planning.idl`): start-to-goal geometric planner `IPathPlanner` working over `ConfigSpace@v1`, with status codes and deterministic seeds.
- **`TrajectoryGeneration@v1`** (`trajectory_generation.idl`): multi-waypoint N-D time parameterization `ITrajectoryGenerator`, with per-axis vel/accel/jerk limits.
- **`MotionProfile@v1`** (`motion_profile.idl`): single-segment 1D/3D vel/accel-limited profiles (`IMotionProfiler`).

### Control
- **`AxisControl@v1`** (`axis_control.idl`): decoupled SISO PIDF channels (`IAxisController`). Use it for inner loops.
- **`FeedbackControl@v1`** (`feedback_control.idl`): model-based MIMO state feedback `IFeedbackController` (cost weights, constant or windowed reference, predicted horizon). Use it for coupled outer loops.
- **`PathTracking@v1`** (`path_tracking.idl`): planar geometric path tracker `IPathTracker`. Outputs speed plus curvature, yaw-rate, and steering commands.

## Versioning
All contracts are hash-locked in `contracts/contracts.lock`. Any change to a published contract must ship as a new version (e.g. `FeedbackControl@v2`) in a new `.idl` file. Editing a v1 in place makes `ccc_idl` fail.

## Build & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
cmake --install build --prefix ~/.local/ccc
```
