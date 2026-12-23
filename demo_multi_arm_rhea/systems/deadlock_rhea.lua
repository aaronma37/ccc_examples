-- Scenario B (Wave32 RHEA): Tight-Workspace Barrier Deadlock Challenge
-- Compare with deadlock_ik_apf.lua (1-line plugin swap from rhea_planner_vk.so -> ik_apf_baseline.so)
return {
    threads = {
        { id = "gpu_compute", priority = 60, hz = 60,  allow_heap = true,  deterministic = false },
        { id = "safety_rt",   priority = 90, hz = 200, allow_heap = false, deterministic = true  },
        { id = "viz_bg",      priority = 10, hz = 60,  allow_heap = true,  deterministic = false },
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
            plugin = "arm_world_vk.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                scenario = 1,
                agent_count = 8,
                auto_swap = 0,
                readback_every = 1,
            },
        },
        {
            id = "planner",
            plugin = "rhea_planner_vk.so",
            thread = "gpu_compute",
            caps = { "CAP_VULKAN_COMPUTE" },
            config = {
                generations = 6,
                dt_roll = 0.06,
                mutation_scale = 1.15,
            },
        },
        {
            id = "orchestrator",
            plugin = "arm_gpu_orchestrator.so",
            thread = "gpu_compute",
            config = {
                dt_s = 0.0166667,
                viz_decimate = 1,
                log_every = 30,
            },
        },
        {
            id = "safety",
            plugin = "arm_safety_shield.so",
            thread = "safety_rt",
            config = {
                dt_s = 0.005,
                max_qd = 2.4,
                max_qdd = 14.0,
                watchdog_ticks = 30,
            },
        },
        {
            id = "viz",
            plugin = "opengl_arm_viz.so",
            thread = "viz_bg",
            caps = { "CAP_VULKAN_COMPUTE" },
            budget = { max_host_mb = 256 },
            config = {
                width = 1280,
                height = 780,
                cam_dist = 3.2,
            },
        },
    },

    wires = {
        { "vk_ctx.vk_api",            "world.vk" },
        { "vk_ctx.vk_api",            "planner.vk" },
        { "world.world_api",          "orchestrator.world" },
        { "planner.planner_api",      "orchestrator.planner" },
        { "safety.cmd_in",            "orchestrator.safety_out", bridge = "arm_cmd",    queue_depth = 16, overflow = "overwrite_oldest" },
        { "orchestrator.safe_cmd_in", "safety.safe_cmd_out",     bridge = "arm_cmd",    queue_depth = 16, overflow = "overwrite_oldest" },
        { "viz.frame_in",             "orchestrator.viz_out",    bridge = "arm_viz",    queue_depth = 16, overflow = "overwrite_oldest" },
        { "viz.rhea_in",              "orchestrator.rhea_viz_out", bridge = "rhea_debug", queue_depth = 16, overflow = "overwrite_oldest" },
    },
}
