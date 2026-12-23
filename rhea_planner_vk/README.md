# rhea_planner_vk

Layer 3 GPU Wave32 Genetic RHEA multi-arm planner (`rhea_planner_vk.so`) and drop-in swappable local IK/APF baseline (`ik_apf_baseline.so`).

## Wave32 Compute Pipeline
1. **Pass 1 (`grid_clear.comp` -> `grid_insert.comp` -> `grid_query.comp`)**: Builds an $O(N)$ 3D spatial hash neighbor list for up to 1,024 arms.
2. **Pass 2 (`rhea_wave32.comp`)**: Register-resident multi-generation Wave32 Genetic RHEA:
   - 1 Wave32 (32 lanes) = 1 agent's 32-individual population; 4 agents per 128-thread workgroup.
   - Philox-4x32 counter-based PRNG seeded from `ctx.rand_u64()`.
   - Compact 4-knot x 7-DOF spline chromosomes warm-started from previous tick's shifted elite.
   - Zero-barrier subgroup elitism (`subgroupMin`, `subgroupBallot`, `findLSB`), butterfly tournament selection (`subgroupShuffleXor`), and BLX-alpha crossover (`subgroupShuffle`).
   - Multi-agent coordination via priority-staggered predicted capsule tubes.
