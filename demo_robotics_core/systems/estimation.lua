-- Two identical EKF instances share canonical plant and observation providers.
return {
    threads = {
        { id = "estimation_rt", priority = 70, hz = 100, allow_heap = false, deterministic = true },
    },
    plugins = {
        { id = "plant", plugin = "dynamics_models.so", thread = "estimation_rt", config = { model = "double_integrator", dim = 1 } },
        { id = "sensor", plugin = "observation_models.so", thread = "estimation_rt", config = { state_dim = 2, meas_dim = 1, state_offset = 0, sensor_id = 1, noise_var = 0.0025 } },
        { id = "ekf_a", plugin = "ekf_generic.so", thread = "estimation_rt" },
        { id = "ekf_b", plugin = "ekf_generic.so", thread = "estimation_rt" },
        { id = "ukf_a", plugin = "ukf_generic.so", thread = "estimation_rt" },
        { id = "ukf_b", plugin = "ukf_generic.so", thread = "estimation_rt" },
        { id = "ins", plugin = "eskf_ins.so", thread = "estimation_rt" },
        { id = "selftest", plugin = "estimation_selftest.so", thread = "estimation_rt" },
    },
    wires = {
        { "plant.dynamics_api", "ekf_a.dynamics" },
        { "plant.dynamics_api", "ekf_b.dynamics" },
        { "sensor.observation_api", "ekf_a.observation" },
        { "sensor.observation_api", "ekf_b.observation" },
        { "plant.dynamics_api", "ukf_a.dynamics" },
        { "plant.dynamics_api", "ukf_b.dynamics" },
        { "sensor.observation_api", "ukf_a.observation" },
        { "sensor.observation_api", "ukf_b.observation" },
        { "ekf_a.filter_api", "selftest.ekf_a" },
        { "ekf_b.filter_api", "selftest.ekf_b" },
        { "ukf_a.filter_api", "selftest.ukf_a" },
        { "ukf_b.filter_api", "selftest.ukf_b" },
        { "ins.estimator_api", "selftest.ins" },
    },
}
