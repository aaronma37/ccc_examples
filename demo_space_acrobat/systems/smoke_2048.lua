-- M1 Smoke Test: 2,048-env Vulkan Compute Orbital RK4 + VRAM Snapshot/Fork
return {
    threads = {
        { id = "gpu_compute", priority = 60, hz = 50, allow_heap = true, deterministic = false },
    },

    plugins = {
        {
            id = "vk_ctx",
            plugin = "vk_context_svc.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            budget = { max_host_mb = 256 },
        },
        {
            id = "world",
            plugin = "space_sim_vk.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                env_count = 2048,
            },
        },
        {
            id = "orchestrator",
            plugin = "space_gpu_orchestrator.so",
            thread = "gpu_compute",
            config = {
                dt_s = 0.01,
                substeps = 2,
                log_every = 25,
                test_snap_tick = 20,
                test_fork_tick = 40,
            },
        },
    },

    wires = {
        { "vk_ctx.vk_api",   "world.vk" },
        { "world.world_api", "orchestrator.world" },
    },
}
