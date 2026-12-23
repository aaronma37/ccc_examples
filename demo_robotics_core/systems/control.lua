-- Side-by-side deterministic LQR instances over one canonical plant provider.
return {
    threads = {
        { id = "control_rt", priority = 70, hz = 100, allow_heap = false, deterministic = true },
    },
    plugins = {
        { id = "plant", plugin = "dynamics_models.so", thread = "control_rt", config = { model = "double_integrator", dim = 1, accel_max = 2.0 } },
        { id = "lqr_a", plugin = "lqr_controller.so", thread = "control_rt", config = { dt_s = 0.02 } },
        { id = "lqr_b", plugin = "lqr_controller.so", thread = "control_rt", config = { dt_s = 0.02 } },
        { id = "mpc", plugin = "mpc_linear.so", thread = "control_rt", config = { dt_s = 0.02, horizon_steps = 8, solver_iterations = 32 } },
        { id = "ilqr", plugin = "ilqr_controller.so", thread = "control_rt", config = { dt_s = 0.02, horizon_steps = 6, solver_iterations = 4 } },
        { id = "selftest", plugin = "control_selftest.so", thread = "control_rt" },
    },
    wires = {
        { "plant.dynamics_api", "lqr_a.dynamics" },
        { "plant.dynamics_api", "lqr_b.dynamics" },
        { "plant.dynamics_api", "mpc.dynamics" },
        { "plant.dynamics_api", "ilqr.dynamics" },
        { "lqr_a.controller_api", "selftest.lqr_a" },
        { "lqr_b.controller_api", "selftest.lqr_b" },
        { "mpc.controller_api", "selftest.mpc" },
        { "ilqr.controller_api", "selftest.ilqr" },
    },
}
