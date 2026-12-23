-- Layer 4 Integration Topology: Canonical General Robotics Core Stack Selftest
-- Composes all 6 canonical contracts & plugins across two threads (RT control + BG telemetry)
-- using auto-generated lock-free SPSC async bridges.

return {
    threads = {
        { id = "control_rt",   priority = 80, hz = 100, allow_heap = false, deterministic = true },
        { id = "telemetry_bg", priority = 20, hz = 50,  allow_heap = false, deterministic = true },
    },

    plugins = {
        { id = "tf",       plugin = "tf_tree_rt.so",            thread = "control_rt" },
        { id = "est",      plugin = "ekf_state_estimator.so",   thread = "control_rt" },
        { id = "safety",   plugin = "safety_supervisor_rt.so",  thread = "control_rt" },
        { id = "ctrl",     plugin = "pid_bank_rt.so",           thread = "control_rt" },
        { id = "profiler", plugin = "trapezoid_profiler_rt.so", thread = "control_rt" },
        { id = "selftest", plugin = "robotics_core_selftest.so", thread = "control_rt" },

        {
            id = "diag_agg",
            plugin = "diag_aggregator.so",
            thread = "telemetry_bg",
            config = { log_min_level = 5 }, -- keep test output clean
        },
        {
            id = "telem_check",
            plugin = "robotics_core_telemetry_check.so",
            thread = "telemetry_bg",
        },
    },

    wires = {
        -- Same-thread direct C-ABI vtable wires (zero overhead on control_rt)
        { "tf.tf_api",              "selftest.tf" },
        { "est.estimator_api",      "selftest.est" },
        { "safety.safety_api",      "selftest.safety" },
        { "ctrl.axis_ctrl_api",     "selftest.ctrl" },
        { "profiler.profiler_api",  "selftest.profiler" },

        -- Cross-thread lock-free SPSC async bridges (control_rt -> telemetry_bg)
        { "telem_check.state_in",   "est.state_out",     bridge = "state_estimate", queue_depth = 512, overflow = "overwrite_oldest" },
        { "telem_check.safety_in",  "safety.status_out", bridge = "safety_monitor", queue_depth = 256, overflow = "overwrite_oldest" },
        { "diag_agg.diag_sink",     "safety.diag_out",   bridge = "diagnostics",    queue_depth = 256, overflow = "overwrite_oldest" },
        { "diag_agg.diag_sink",     "selftest.diag",     bridge = "diagnostics",    queue_depth = 256, overflow = "overwrite_oldest" },

        -- Same-thread query wire on telemetry_bg
        { "diag_agg.diag_query",    "telem_check.diag_query" },
    },
}
