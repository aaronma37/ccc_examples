# demo_swarm_perception

Pure Layer 4 `ccc` integrator (zero C++ code) composing 5 reusable robotics plugin repos (`robotics_contracts`, `world_sim_3d`, `perception_3d`, `nav_local_3d`, `viz_robotics_3d`) into an interactive 3D **Multi-Agent Perception & Navigation** demo.

## Scenarios
```bash
# Default: 6 drones swapping sides through an unknown 3D pillar forest + 2 dynamic hazards (CBF/ORCA)
./run.sh antipodal_forest --duration-ms 60000

# Narrow 3D corridor bottleneck with moving hazard
./run.sh corridor_bottleneck --duration-ms 60000

# A/B plugin hot-swap comparison: swap in naive Artificial Potential Field (nav_apf.so)
./run.sh antipodal_apf_baseline --duration-ms 60000

# Deterministic virtual-clock replay (headless / metrics check)
./run.sh antipodal_forest --replay --ticks 1000 --metrics
```

## Visualizer Controls ("See What the Robot Sees")
- **Left-drag / Right-drag / Scroll:** Orbit / Pan / Zoom
- **`1`–`6`:** Focus & follow Drone *k* (isolates *only* Drone *k*'s LiDAR fan, perceived obstacle map, and planned trajectory!)
- **`0`:** Full swarm overview
- **`L`:** Toggle LiDAR rays & hit point cloud
- **`P`:** Toggle Perceived obstacle volumes (opacity = tracker confidence)
- **`G`:** Cycle Ground-Truth obstacles (Ghost / Solid / Hidden)
- **`V`:** Toggle Planned trajectories, flight trails, & avoidance links
- **`Space`:** Pause / Resume, **`R`:** Reset camera, **`ESC`:** Quit
