-- M4 SOTA Demo: 1v1 Space Dogfight (1,024-Match VRAM Self-Play + Counterfactual Kill-Cam)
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
            id = "orchestrator",
            plugin = "space_dogfight_orchestrator.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                dt_s = 0.01,
                substeps = 2,
                train_horizon = 220,
                league_every = 20,
                lr = 0.020,
                sigma = 0.08,
                live_train = 0,
                vs_ace_hero = 0,
                log_every = 50,
                checkpoint_path = "/home/aaron-ma/dc_repos/demo_space_acrobat/checkpoints/dogfight_league.bin",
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
        { "vk_ctx.vk_api",       "orchestrator.vk" },
        { "world.world_api",     "orchestrator.world" },
        { "viz.viz_sink",        "orchestrator.viz_out", bridge = "space_viz",  queue_depth = 8,  overflow = "overwrite_oldest" },
        { "orchestrator.ctrl_in","viz.ctrl_out",         bridge = "space_ctrl", queue_depth = 16, overflow = "drop_newest" },
    },
}
