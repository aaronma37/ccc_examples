-- M3 SOTA Demo: 2,048-Env GPU RL + Bullet-Time Ghost Multiverse Branching
return {
    threads = {
        { id = "gpu_compute", priority = 60, hz = 50, allow_heap = true, deterministic = false },
        { id = "viz_bg",      priority = 20, hz = 60, allow_heap = true, deterministic = false },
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
            id = "rl",
            plugin = "space_rl_vk.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                lr = 0.018,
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
                horizon_steps = 48,
                train_horizon = 250,
                pretrain_iters = 0,
                live_train = 0,
                log_every = 50,
            },
        },
        {
            id = "viz",
            plugin = "opengl_space_viz.so",
            thread = "viz_bg",
            caps = { "CAP_VULKAN_COMPUTE" },
            budget = { max_host_mb = 256 },
            config = { width = 1280, height = 720 },
        },
    },

    wires = {
        { "vk_ctx.vk_api",       "world.vk" },
        { "vk_ctx.vk_api",       "rl.vk" },
        { "world.world_api",     "rl.world" },
        { "world.world_api",     "orchestrator.world" },
        { "rl.rl_api",           "orchestrator.rl" },
        { "viz.viz_sink",        "orchestrator.viz_out", bridge = "space_viz",  queue_depth = 8,  overflow = "overwrite_oldest" },
        { "orchestrator.ctrl_in","viz.ctrl_out",         bridge = "space_ctrl", queue_depth = 16, overflow = "drop_newest" },
    },
}
