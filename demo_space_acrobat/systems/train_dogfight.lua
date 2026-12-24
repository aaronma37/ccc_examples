-- Headless SOTA 1,024-Match League Self-Play Training for 1v1 Space Dogfights
return {
    threads = {
        { id = "gpu_compute", priority = 60, hz = 1000, allow_heap = true, deterministic = false },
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
                env_count = 16384,
            },
        },
        {
            id = "orchestrator",
            plugin = "space_dogfight_orchestrator.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                dt_s = 0.01,
                substeps = 2,
                train_only = 1,
                train_horizon = 480,
                league_every = 20,
                lr = 0.022,
                sigma = 0.08,
                weight_decay = 0.004,
                checkpoint_path = "/home/aaron-ma/dc_repos/demo_space_acrobat/checkpoints/dogfight_league.bin",
            },
        },
    },

    wires = {
        { "vk_ctx.vk_api",   "world.vk" },
        { "vk_ctx.vk_api",   "orchestrator.vk" },
        { "world.world_api", "orchestrator.world" },
    },
}
