cmake_minimum_required(VERSION 3.20)
project(robotics_core_plugins VERSION 0.2.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# ---------------------------------------------------------------------------
# Locate installed Layer 2 canonical robotics contracts
# ---------------------------------------------------------------------------
set(ROBOTICS_CORE_CONTRACTS
    transform_tree state_estimate safety_monitor axis_control motion_profile diagnostics
    system_model state_filter signal_filter config_space path_planning
    trajectory_generation feedback_control path_tracking
)
foreach(c IN LISTS ROBOTICS_CORE_CONTRACTS)
    string(TOUPPER "${c}" C_UP)
    find_file(${C_UP}_IDL NAMES ${c}.idl PATH_SUFFIXES share/ccc/contracts/robotics_core_contracts REQUIRED)
    ccc_add_contract(${c} "${${C_UP}_IDL}")
endforeach()

# ---------------------------------------------------------------------------
# Depth-1 Leaf Libraries (zero dependencies, verified via ccc_host --verify-leaf)
# ---------------------------------------------------------------------------
ccc_add_leaf_lib(se3_c99    INCLUDE_DIR leaf_libs/se3_c99    SOURCES leaf_libs/se3_c99/se3_c99.c)
ccc_add_leaf_lib(ctrl_c99   INCLUDE_DIR leaf_libs/ctrl_c99   SOURCES leaf_libs/ctrl_c99/ctrl_c99.c)
ccc_add_leaf_lib(linalg_c99 INCLUDE_DIR leaf_libs/linalg_c99 SOURCES leaf_libs/linalg_c99/linalg_c99.c)
ccc_add_leaf_lib(traj_c99   INCLUDE_DIR leaf_libs/traj_c99   SOURCES leaf_libs/traj_c99/traj_c99.c)

# ---------------------------------------------------------------------------
# Layer 3 plugins (all CCC_MEM_STATIC_ONLY, deterministic)
# ---------------------------------------------------------------------------
set(ROBOTICS_CORE_PLUGIN_TARGETS)
macro(core_plugin NAME SRC)
    cmake_parse_arguments(CP "" "" "CONTRACTS;STATIC_LIBS" ${ARGN})
    ccc_add_plugin(${NAME} SOURCES ${SRC} CONTRACTS ${CP_CONTRACTS} STATIC_LIBS ${CP_STATIC_LIBS})
    list(APPEND ROBOTICS_CORE_PLUGIN_TARGETS ${NAME})
endmacro()

# -- Foundation (frames, safety, diagnostics, SISO control, 1D/3D profiles)
core_plugin(tf_tree_rt            plugins/tf_tree_rt/tf_tree_rt.cpp                       CONTRACTS transform_tree                 STATIC_LIBS se3_c99)
core_plugin(ekf_state_estimator   plugins/ekf_state_estimator/ekf_state_estimator.cpp     CONTRACTS state_estimate                 STATIC_LIBS se3_c99)
core_plugin(safety_supervisor_rt  plugins/safety_supervisor_rt/safety_supervisor_rt.cpp   CONTRACTS safety_monitor diagnostics     STATIC_LIBS se3_c99)
core_plugin(pid_bank_rt           plugins/pid_bank_rt/pid_bank_rt.cpp                     CONTRACTS axis_control                   STATIC_LIBS ctrl_c99)
core_plugin(trapezoid_profiler_rt plugins/trapezoid_profiler_rt/trapezoid_profiler_rt.cpp CONTRACTS motion_profile                 STATIC_LIBS ctrl_c99)
core_plugin(diag_aggregator       plugins/diag_aggregator/diag_aggregator.cpp             CONTRACTS diagnostics)

# -- Models (SystemModel@v1): shared by estimators AND controllers
core_plugin(dynamics_models       plugins/models/dynamics_models/dynamics_models.cpp         CONTRACTS system_model STATIC_LIBS linalg_c99)
core_plugin(observation_models    plugins/models/observation_models/observation_models.cpp   CONTRACTS system_model STATIC_LIBS linalg_c99)

# -- Estimation (StateFilter@v1, StateEstimate@v1, SignalFilter@v1)
core_plugin(ekf_generic           plugins/estimation/ekf_generic/ekf_generic.cpp             CONTRACTS state_filter system_model STATIC_LIBS linalg_c99)
core_plugin(ukf_generic           plugins/estimation/ukf_generic/ukf_generic.cpp             CONTRACTS state_filter system_model STATIC_LIBS linalg_c99)
core_plugin(eskf_ins              plugins/estimation/eskf_ins/eskf_ins.cpp                   CONTRACTS state_estimate STATIC_LIBS linalg_c99 se3_c99)
core_plugin(biquad_filter_bank    plugins/estimation/biquad_filter_bank/biquad_filter_bank.cpp CONTRACTS signal_filter)

# -- Planning (ConfigSpace@v1, PathPlanning@v1)
core_plugin(cspace_geometric      plugins/planning/cspace_geometric/cspace_geometric.cpp     CONTRACTS config_space)
core_plugin(planner_astar         plugins/planning/planner_astar/planner_astar.cpp           CONTRACTS path_planning config_space)
core_plugin(planner_rrt_star      plugins/planning/planner_rrt_star/planner_rrt_star.cpp     CONTRACTS path_planning config_space)
core_plugin(planner_prm           plugins/planning/planner_prm/planner_prm.cpp               CONTRACTS path_planning config_space)

# -- Trajectory generation & path tracking (TrajectoryGeneration@v1, PathTracking@v1)
core_plugin(traj_cubic_spline     plugins/trajectory/traj_cubic_spline/traj_cubic_spline.cpp CONTRACTS trajectory_generation STATIC_LIBS traj_c99)
core_plugin(traj_min_jerk         plugins/trajectory/traj_min_jerk/traj_min_jerk.cpp         CONTRACTS trajectory_generation STATIC_LIBS traj_c99)
core_plugin(pure_pursuit_tracker  plugins/control/pure_pursuit_tracker/pure_pursuit_tracker.cpp CONTRACTS path_tracking)
core_plugin(stanley_tracker       plugins/control/stanley_tracker/stanley_tracker.cpp        CONTRACTS path_tracking)

# -- Model-based MIMO control (FeedbackControl@v1)
core_plugin(lqr_controller        plugins/control/lqr_controller/lqr_controller.cpp          CONTRACTS feedback_control system_model STATIC_LIBS linalg_c99)
core_plugin(mpc_linear            plugins/control/mpc_linear/mpc_linear.cpp                  CONTRACTS feedback_control system_model STATIC_LIBS linalg_c99)
core_plugin(ilqr_controller       plugins/control/ilqr_controller/ilqr_controller.cpp        CONTRACTS feedback_control system_model STATIC_LIBS linalg_c99)

include(GNUInstallDirs)
install(TARGETS ${ROBOTICS_CORE_PLUGIN_TARGETS}
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
