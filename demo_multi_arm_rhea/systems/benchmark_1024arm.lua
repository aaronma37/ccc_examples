-- Scenario C: 1,024-Arm Headless Throughput Stress Benchmark
-- 1,024 arms x 32 lanes x 6 gens x 16 steps = ~3.15M FK + collision evals per tick on GPU!
return {
    threads = {
        { id = "gpu_compute", priority = 60, hz = 60, allow_heap = true, deterministic = false },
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
                scenario = 3,
                agent_count = 1024,
                auto_swap = 1,
                readback_every = 20,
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
                mutation_scale = 1.0,
            },
        },
        {
            id = "orchestrator",
            plugin = "arm_gpu_orchestrator.so",
            thread = "gpu_compute",
            config = {
                dt_s = 0.0166667,
                viz_decimate = 60,
                log_every = 20,
            },
        },
    },

    wires = {
        { "vk_ctx.vk_api",       "world.vk" },
        { "vk_ctx.vk_api",       "planner.vk" },
        { "world.world_api",     "orchestrator.world" },
        { "planner.planner_api", "orchestrator.planner" },
    },
}
