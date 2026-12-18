-- Integrator Mission Topology with Live OpenGL 3D Visualizer!
-- Composes plugins from TWO independent repos (`sim_6dof` + `viz_opengl`)
-- installed into ~/.local/ccc/lib/ccc/plugins.

return {
    threads = {
        { id = "physics_rt", priority = 80, hz = 100, allow_heap = false, deterministic = true },
        { id = "viz_bg", priority = 10, hz = 60, allow_heap = true, deterministic = false },
    },

    plugins = {
        { id = "vehicle", plugin = "rigid_body_6dof.so", thread = "physics_rt", config = { init_vx = 1.5, init_vy = 0, init_vz = 0.5, init_wx = 0.2, init_wy = 0.4, init_wz = 0.3, init_x = 0, init_y = 0, init_z = 2, ixx = 0.04, iyy = 0.04, izz = 0.06, mass_kg = 2 } },
        { id = "forces", plugin = "gravity_drag_model.so", thread = "physics_rt", config = { angular_drag = 0.02, gravity = 9.81, linear_drag = 0.08, mass_kg = 2, thrust_z_n = 21 } },
        { id = "stepper", plugin = "sim_stepper.so", thread = "physics_rt", config = { dt_s = 0.01, telemetry_decimate = 2 } },
        { id = "viz", plugin = "opengl_6dof_viz.so", thread = "viz_bg", caps = { "CAP_VULKAN_COMPUTE" }, budget = { max_host_mb = 256 }, config = { follow_camera = true, height = 640, width = 960 } },
    },

    wires = {
        { "vehicle.body_api", "stepper.body" },
        { "forces.force_api", "stepper.forces" },
        { "viz.sink_api", "stepper.telemetry", bridge = "sim_telemetry", queue_depth = 64, overflow = "overwrite_oldest" },
    },
}
