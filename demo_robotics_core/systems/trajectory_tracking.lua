-- Provider comparison for cubic/min-jerk generation, Pure Pursuit/Stanley tracking,
-- and the scalar signal filter bank.
return {
    threads = {
        { id = "motion_rt", priority = 60, hz = 100, allow_heap = false, deterministic = true },
    },
    plugins = {
        { id = "cubic", plugin = "traj_cubic_spline.so", thread = "motion_rt" },
        { id = "minjerk", plugin = "traj_min_jerk.so", thread = "motion_rt" },
        { id = "pure", plugin = "pure_pursuit_tracker.so", thread = "motion_rt", config = { lookahead_m = 1.0, wheelbase_m = 0.5 } },
        { id = "stanley", plugin = "stanley_tracker.so", thread = "motion_rt", config = { cross_track_gain = 1.0, wheelbase_m = 0.5 } },
        { id = "filter", plugin = "biquad_filter_bank.so", thread = "motion_rt" },
        { id = "selftest", plugin = "trajectory_tracking_selftest.so", thread = "motion_rt" },
    },
    wires = {
        { "cubic.trajectory_api", "selftest.cubic" },
        { "minjerk.trajectory_api", "selftest.minjerk" },
        { "pure.tracker_api", "selftest.pure" },
        { "stanley.tracker_api", "selftest.stanley" },
        { "filter.filter_api", "selftest.filter" },
    },
}
