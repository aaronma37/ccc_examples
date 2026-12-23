# arm_safety_rt

Deterministic, zero-heap real-time CPU safety shield (`arm_safety_shield.so`) and Depth-1 leaf library (`libkinematics_c99.a`):
- Enforces joint velocity/acceleration bounds and clearance-scaled emergency braking.
- Implements a deadline watchdog fallback if the GPU planner thread stalls.
- Passes `ccc_host --verify-leaf` and runs on `safety_rt` (`allow_heap = false`, `deterministic = true`).
