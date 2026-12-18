-- 6-DOF Rigid-Body Simulation Topology
-- Physics runs deterministically at 100 Hz on `physics_rt`; telemetry streams
-- asynchronously to `telemetry_bg` via auto-generated SPSC `sim_telemetry` bridge.

return {
    threads = {
        { id = "physics_rt", priority = 80, hz = 100, allow_heap = false, deterministic = true },
        { id = "telemetry_bg", priority = 10, hz = 20, allow_heap = false, deterministic = true },
    },

    plugins = {
        { id = "body", plugin = "rigid_body_6dof.so", thread = "physics_rt", config = { init_vx = 2, init_vy = 0, init_vz = 0, init_wx = 0, init_wy = 0.5, init_wz = 0.1, init_x = 0, init_y = 0, init_z = 10, ixx = 0.03, iyy = 0.03, izz = 0.05, mass_kg = 1.5 } },
        { id = "forces", plugin = "gravity_drag_model.so", thread = "physics_rt", config = { angular_drag = 0.01, gravity = 9.81, linear_drag = 0.08, mass_kg = 1.5, thrust_z_n = 15 } },
        { id = "stepper", plugin = "sim_stepper.so", thread = "physics_rt", config = { dt_s = 0.01, telemetry_decimate = 5 } },
        { id = "logger", plugin = "telemetry_sink.so", thread = "telemetry_bg" },
    },

    wires = {
        { "body.body_api", "stepper.body" },
        { "forces.force_api", "stepper.forces" },
        { "logger.sink_api", "stepper.telemetry", bridge = "sim_telemetry", queue_depth = 32 },
    },
}
