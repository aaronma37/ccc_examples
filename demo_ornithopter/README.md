# demo_ornithopter

Autonomous 3D flapping-wing **Ornithopter** simulation and OpenGL visualization powered by **10 canonical plugins** from `robotics_core_plugins` + a pure C99 blade-element aerodynamics leaf library (`libornithopter_aero_c99.a`).

## Core Plugins Utilized
| Core Plugin | Contract | Role in Ornithopter |
|---|---|---|
| `biquad_filter_bank.so` | `SignalFilter@v1` | 6-channel 2nd-order lowpass biquad stripping 4–6 Hz wingbeat vibration from IMU accel & gyro |
| `eskf_ins.so` | `StateEstimate@v1` | 15-state error-state INS fusing filtered 100 Hz IMU + 10 Hz noisy GPS (swappable with `ekf_state_estimator.so`) |
| `tf_tree_rt.so` | `TransformTree@v1` | Live SE(3) frame tree (`world -> bird_body -> imu / gps / left_wing / right_wing / tail`) |
| `cspace_geometric.so` | `ConfigSpace@v1` | 3D valley pillar obstacles for collision-free planning |
| `planner_rrt_star.so` | `PathPlanning@v1` | 3D obstacle-avoiding circuit planner (swappable with `planner_prm.so` / `planner_astar.so`) |
| `traj_min_jerk.so` | `TrajectoryGeneration@v1` | Smooth kinodynamically limited 3D flight trajectory (swappable with `traj_cubic_spline.so`) |
| `pure_pursuit_tracker.so` | `PathTracking@v1` | Lookahead lateral curvature & yaw-rate guidance (swappable with `stanley_tracker.so`) |
| `pid_bank_rt.so` | `AxisControl@v1` | 5-channel flight controller (altitude, airspeed, pitch→elevator, roll→wing asym, yaw→rudder) |
| `safety_supervisor_rt.so` | `SafetyMonitor@v1` | Geofence, max speed, max tilt, and IMU/GPS/autopilot heartbeats |
| `diag_aggregator.so` | `Diagnostics@v1` | Cross-thread flight & safety event logging |

## Running
```bash
# Interactive 3D OpenGL flight visualization (60 seconds)
./run.sh ornithopter_flight --duration-ms 60000

# Deterministic zero-heap RT flight verification (20 seconds simulated)
./run.sh ornithopter_headless --replay --ticks 2000 --metrics
```

## Visualizer Controls
- **Orbit / Pan / Zoom:** Left-drag / Right-drag / Scroll
- **`C`**: Cycle camera mode (Chase / Wingtip Close-Up / Free Orbit / Ground Tower)
- **`E`**: Toggle ESKF estimated pose axes & raw 10 Hz GPS fix dots
- **`F`**: Toggle aerodynamic Lift (green) & Thrust (orange) force vectors
- **`T`**: Toggle sinusoidal wingtip ribbons & planned 3D trajectory
- **`W`**: Inject a 3D wind gust
- **`G`**: Toggle Soar/Glide mode vs Active Flapping
- **`+` / `-`**: Raise / lower target altitude bias
- **`Space`**: Pause / Resume | **`X`**: Reset mission | **`H`**: Toggle HUD | **`R`**: Reset camera
