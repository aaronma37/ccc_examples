-- 4,096-Env Solo Orbital Acrobatics GPU Training + Live Training Dashboard (train_viz_gl.so)
return {
    threads = {
        { id = "gpu_compute", priority = 60, hz = 1000, allow_heap = true, deterministic = false },
        { id = "viz_bg",      priority = 20, hz = 60,   allow_heap = true, deterministic = false },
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
            id = "rl",
            plugin = "space_rl_vk.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                lr = 0.022,
                sigma = 0.08,
                weight_decay = 0.004,
                checkpoint_path = "/home/aaron-ma/dc_repos/demo_space_acrobat/checkpoints/acrobat_policy.bin",
            },
        },
        {
            id = "orchestrator",
            plugin = "space_rl_orchestrator.so",
            thread = "gpu_compute",
            config = {
                dt_s = 0.01,
                substeps = 2,
                train_only = 1,
                train_horizon = 550,
                log_every = 15,
            },
        },
        {
            id = "train_viz",
            plugin = "rl_train_dashboard.so",
            thread = "viz_bg",
            caps = { "CAP_VULKAN_COMPUTE" },
            budget = { max_host_mb = 256 },
            config = { width = 1400, height = 820 },
        },
    },

    wires = {
        { "vk_ctx.vk_api",       "world.vk" },
        { "vk_ctx.vk_api",       "rl.vk" },
        { "world.world_api",     "rl.world" },
        { "world.world_api",     "orchestrator.world" },
        { "rl.rl_api",           "orchestrator.rl" },
        { "train_viz.train_sink","rl.train_viz", bridge = "rl_train_viz", queue_depth = 16, overflow = "overwrite_oldest" },
    },
}
