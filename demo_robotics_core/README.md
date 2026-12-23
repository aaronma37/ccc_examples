# demo_robotics_core

End-to-end deterministic integration test for the canonical general-robotics stack (`robotics_core_contracts` + `robotics_core_plugins`).

Wires all 6 canonical plugins across a 100 Hz RT thread (`control_rt`, `allow_heap = false`) and a 50 Hz background telemetry thread (`telemetry_bg`) connected via auto-generated lock-free SPSC async bridges (`state_estimate`, `safety_monitor`, `diagnostics`).

## Build & Run
```bash
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=~/.local/ccc
cmake --build build -j$(nproc)
./run.sh --replay --ticks 400 --metrics
```

The ConfigSpace + A*, RRT*, and PRM planning comparison has its own topology.
Build its providers and selftest target, then run it with:

```bash
cmake --build ../robotics_core_plugins/build_plan --target cspace_geometric planner_astar planner_rrt_star planner_prm
cmake --build build --target planning_selftest
RCP_BUILD_DIR=../robotics_core_plugins/build_plan/plugins ./run.sh planning --replay --ticks 2
```

Build and run the trajectory/tracking provider comparison with:

```bash
cmake --build ../robotics_core_plugins/build_traj --target traj_cubic_spline traj_min_jerk pure_pursuit_tracker stanley_tracker biquad_filter_bank
cmake --build build --target trajectory_tracking_selftest
RCP_BUILD_DIR=../robotics_core_plugins/build_traj/plugins ./run.sh trajectory_tracking --replay --ticks 2
```

The generic EKF and LQR comparisons have separate topologies:

```bash
cmake --build ../robotics_core_plugins/build_est --target dynamics_models observation_models ekf_generic ukf_generic
cmake --build build --target estimation_selftest
RCP_BUILD_DIR=../robotics_core_plugins/build_est/plugins ./run.sh estimation --replay --ticks 2

cmake --build ../robotics_core_plugins/build_ctrl --target lqr_controller mpc_linear ilqr_controller
cmake --build build --target control_selftest
RCP_BUILD_DIR=../robotics_core_plugins/build_ctrl/plugins ./run.sh control --replay --ticks 2
```
