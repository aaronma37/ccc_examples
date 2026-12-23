# demo_multi_arm_rhea

Layer 4 pure-Lua mission topologies for the Wave32 Vulkan Genetic RHEA multi-arm manipulation stack.

## Scenarios
- `sorting_16arm` — **Scenario A**: 16-Arm Shared Sorting Table with Wave32 RHEA, 200 Hz zero-heap CPU safety shield, and live 3D OpenGL viz + RHEA ribbons.
- `deadlock_rhea` / `deadlock_ik_apf` — **Scenario B**: Tight-workspace barrier deadlock comparison (1-line Lua hot-swap between `rhea_planner_vk.so` and `ik_apf_baseline.so`).
- `assembly_64arm` — 64-Arm Shared Assembly Wall (8×8 overlapping grid).
- `benchmark_1024arm` — **Scenario C**: 1,024-Arm Headless Throughput Stress Benchmark (~3.15M FK + collision evaluations per tick on GPU).

## Usage
```bash
./run.sh sorting_16arm --duration-ms 30000
./run.sh deadlock_rhea --duration-ms 15000
./run.sh deadlock_ik_apf --duration-ms 15000
./run.sh assembly_64arm --duration-ms 30000
./run.sh benchmark_1024arm --duration-ms 5000 --metrics
```
