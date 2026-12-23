# robotics_core_plugins

Reusable, deterministic, zero-heap (`CCC_MEM_STATIC_ONLY`) Layer 3 plugins and verified Depth-1 C99 leaf libraries fulfilling the canonical contracts in `robotics_core_contracts`.

## Depth-1 Leaf Libraries
- **`libse3_c99.a`** — Pure C99 quaternion, rotation, tilt, and SE(3) rigid-body transform math.
- **`libctrl_c99.a`** — Pure C99 angle wrapping, PIDF feedback control (anti-windup, derivative-on-measurement, LPF, slew limiting), and time-optimal trapezoidal trajectory solver.
- **`libtraj_c99.a`** — Pure C99 quintic minimum-jerk segment planner and sampler with velocity, acceleration, and jerk duration bounds.

## Plugins
| Plugin | Contract | Role |
|---|---|---|
| `tf_tree_rt.so` | `TransformTree@v1` | Real-time SE(3) coordinate frame tree with $O(\text{depth})$ LCA lookup |
| `ekf_state_estimator.so` | `StateEstimate@v1` | 6-DOF IMU + pose/odometry error-state filter with optional async `IStateSink` |
| `safety_supervisor_rt.so` | `SafetyMonitor@v1` | Watchdog heartbeats, geofence/speed/tilt envelope, latched E-stop + optional async telemetry/diagnostics |
| `pid_bank_rt.so` | `AxisControl@v1` | 32-channel PIDF controller bank with anti-windup, angle wrap, and slew-rate limit |
| `trapezoid_profiler_rt.so` | `MotionProfile@v1` | 1D & 3D velocity/acceleration-limited motion profile generator |
| `diag_aggregator.so` | `Diagnostics@v1` | Zero-heap diagnostics ring buffer, per-source health table, and query service |
| `traj_min_jerk.so` | `TrajectoryGeneration@v1` | Fixed-capacity multi-waypoint quintic minimum-jerk generator with limit-aware time scaling |
| `dynamics_models.so` | `SystemModel@v1` | Double integrator, unicycle, bicycle, and cart-pole discrete-time plants |
| `observation_models.so` | `SystemModel@v1` | Configurable state-subset sensor projection with analytic Jacobian and covariance |
| `ekf_generic.so` | `StateFilter@v1` | Model-injected EKF with Joseph covariance update and NIS gating |
| `ukf_generic.so` | `StateFilter@v1` | Scaled unscented filter with deterministic sigma-point prediction and update |
| `eskf_ins.so` | `StateEstimate@v1` | 15-state inertial error-state filter with accel/gyro bias covariance and pose injection |
| `biquad_filter_bank.so` | `SignalFilter@v1` | Fixed-capacity channels for one-pole, biquad, moving-average, and median filters |
| `cspace_geometric.so` | `ConfigSpace@v1` | Fixed-capacity geometric C-space oracle for boxes and spheres |
| `planner_astar.so` | `PathPlanning@v1` | Deterministic resolution-complete grid A* planner |
| `planner_rrt_star.so` | `PathPlanning@v1` | Seeded fixed-capacity RRT* with collision-checked rewiring |
| `planner_prm.so` | `PathPlanning@v1` | Seeded fixed-capacity probabilistic roadmap with Dijkstra query search |
| `traj_cubic_spline.so` | `TrajectoryGeneration@v1` | Multi-waypoint cubic Hermite trajectories with limit-based time scaling |
| `pure_pursuit_tracker.so` | `PathTracking@v1` | Lookahead curvature and bicycle steering commands |
| `stanley_tracker.so` | `PathTracking@v1` | Heading plus cross-track feedback for planar path tracking |
| `lqr_controller.so` | `FeedbackControl@v1` | DARE-based infinite-horizon state feedback with model actuator limits |
| `mpc_linear.so` | `FeedbackControl@v1` | Box-constrained finite-horizon QP with Riccati warm start and projected-gradient backtracking |
| `ilqr_controller.so` | `FeedbackControl@v1` | Gauss-Newton iLQR with feedforward and feedback gains, regularization, and fixed line search |

## Build, Verify & Install
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libse3_c99.a
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libctrl_c99.a
~/.local/ccc/bin/ccc_host --verify-leaf build/leaf_libs/libtraj_c99.a
cmake --install build --prefix ~/.local/ccc
```
