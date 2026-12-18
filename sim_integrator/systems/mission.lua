-- Integrator Mission Topology (Pure Layer 4 Lua — zero C++ in this repo!)
-- Pulls compiled plugins from the shared ccc prefix (~/.local/ccc/lib/ccc/plugins)
-- and configures a custom high-thrust climb scenario.

return {
    threads = {
        { id = "physics_rt", priority = 80, hz = 100, allow_heap = false, deterministic = true },
        { id = "telemetry_bg", priority = 10, hz = 20, allow_heap = false, deterministic = true },
    },

    plugins = {
        { id = "vehicle", plugin = "rigid_body_6dof.so", thread = "physics_rt", config = { init_vx = 0, init_vy = 0, init_vz = 0, init_wx = 0, init_wy = 0.1, init_wz = 0.2, init_x = 0, init_y = 0, init_z = 0, ixx = 0.04, iyy = 0.04, izz = 0.06, mass_kg = 2 } },
        { id = "forces", plugin = "gravity_drag_model.so", thread = "physics_rt", config = { angular_drag = 0.01, gravity = 9.81, linear_drag = 0.05, mass_kg = 2, thrust_z_n = 24 } },
        { id = "stepper", plugin = "sim_stepper.so", thread = "physics_rt", config = { dt_s = 0.01, telemetry_decimate = 10 } },
        { id = "logger", plugin = "telemetry_sink.so", thread = "telemetry_bg" },
    },

    wires = {
        { "vehicle.body_api", "stepper.body" },
        { "forces.force_api", "stepper.forces" },
        { "logger.sink_api", "stepper.telemetry", bridge = "sim_telemetry", queue_depth = 32 },
    },
}
