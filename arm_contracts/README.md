# arm_contracts

Layer 2 IDL contracts and auto-generated cross-thread SPSC async bridges for the Wave32 Vulkan Genetic RHEA multi-arm manipulation stack.

## Contracts
- `VkContext@v1` (`vk_context.idl`) — Same-thread Vulkan 1.3 compute device, SSBO arena, and Wave32 pipeline dispatch service.
- `ArmWorldApi@v1` (`arm_world_api.idl`) — Same-thread GPU arm world & swappable planner interfaces (`IArmWorld`, `IArmPlanner`).
- `ArmCmdStream@v1` (`arm_cmd.idl`) — Cross-thread joint command batch (`arm_cmd_tx` / `arm_cmd_rx`).
- `ArmVizStream@v1` (`arm_viz.idl`) — Cross-thread 3D arm & obstacle visualization frames (`arm_viz_tx` / `arm_viz_rx`).
- `RheaDebug@v1` (`rhea_debug.idl`) — Cross-thread top-K RHEA end-effector trajectory ribbons (`rhea_debug_tx` / `rhea_debug_rx`).
