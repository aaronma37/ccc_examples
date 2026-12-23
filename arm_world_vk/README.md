# arm_world_vk

Layer 3 GPU-accelerated 7-DOF articulated arm simulator (`arm_world_vk.so`) and compute orchestrator (`arm_gpu_orchestrator.so`):
- Batched Vulkan 1.3 compute forward kinematics, damped joint dynamics, moving workspace obstacles, and capsule-capsule collision checking for 1 to 1,024 arms.
- Tier-2 VRAM `save_state` / `load_state` hooks.
- Zero-copy SSBO sharing with planners via `VkContext@v1` and `ArmWorldApi@v1`.
