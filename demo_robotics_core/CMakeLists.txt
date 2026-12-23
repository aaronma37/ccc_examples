cmake_minimum_required(VERSION 3.20)
project(demo_robotics_core VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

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

ccc_add_plugin(robotics_core_selftest
    SOURCES plugins/robotics_core_selftest.cpp
    CONTRACTS transform_tree state_estimate safety_monitor axis_control motion_profile diagnostics
    OUTPUT_DIR "${CMAKE_SOURCE_DIR}/local_plugins"
)

ccc_add_plugin(robotics_core_telemetry_check
    SOURCES plugins/robotics_core_telemetry_check.cpp
    CONTRACTS state_estimate safety_monitor diagnostics
    OUTPUT_DIR "${CMAKE_SOURCE_DIR}/local_plugins"
)

# Domain selftests for the estimation / planning / trajectory+tracking / control layers
ccc_add_plugin(estimation_selftest
    SOURCES plugins/estimation_selftest.cpp
    CONTRACTS state_filter system_model state_estimate
    OUTPUT_DIR "${CMAKE_SOURCE_DIR}/local_plugins"
)

ccc_add_plugin(planning_selftest
    SOURCES plugins/planning_selftest.cpp
    CONTRACTS config_space path_planning
    OUTPUT_DIR "${CMAKE_SOURCE_DIR}/local_plugins"
)

ccc_add_plugin(trajectory_tracking_selftest
    SOURCES plugins/trajectory_tracking_selftest.cpp
    CONTRACTS trajectory_generation path_tracking signal_filter
    OUTPUT_DIR "${CMAKE_SOURCE_DIR}/local_plugins"
)

ccc_add_plugin(control_selftest
    SOURCES plugins/control_selftest.cpp
    CONTRACTS feedback_control system_model
    OUTPUT_DIR "${CMAKE_SOURCE_DIR}/local_plugins"
)
