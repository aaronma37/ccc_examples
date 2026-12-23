# vk_compute_core

Reusable Layer 3 Vulkan 1.3 compute service plugin (`vk_context_svc.so`) providing:
- Worker-thread-owned `VkInstance`, `VkDevice`, compute queue, command pool, and staging ring (`on_thread_start` / `on_thread_stop`).
- Wave32 subgroup enforcement (`VK_PIPELINE_SHADER_STAGE_CREATE_REQUIRE_FULL_SUBGROUPS_BIT` + `requiredSubgroupSize = 32`).
- Zero-copy same-thread SSBO sharing across compute plugins via `VkContext@v1`.
