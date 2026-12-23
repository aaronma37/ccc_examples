cmake_minimum_required(VERSION 3.20)
project(robotics_core_contracts VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Layer 2: Canonical CONOPS-Agnostic General Robotics Contracts
ccc_add_contract(transform_tree contracts/transform_tree.idl)
ccc_add_contract(state_estimate contracts/state_estimate.idl)
ccc_add_contract(safety_monitor contracts/safety_monitor.idl)
ccc_add_contract(axis_control   contracts/axis_control.idl)
ccc_add_contract(motion_profile contracts/motion_profile.idl)
ccc_add_contract(diagnostics    contracts/diagnostics.idl)

# Estimation, planning & control abstraction layers (model / algorithm separation)
ccc_add_contract(system_model          contracts/system_model.idl)
ccc_add_contract(state_filter          contracts/state_filter.idl)
ccc_add_contract(signal_filter         contracts/signal_filter.idl)
ccc_add_contract(config_space          contracts/config_space.idl)
ccc_add_contract(path_planning         contracts/path_planning.idl)
ccc_add_contract(trajectory_generation contracts/trajectory_generation.idl)
ccc_add_contract(feedback_control      contracts/feedback_control.idl)
ccc_add_contract(path_tracking         contracts/path_tracking.idl)

# Auto-generated cross-thread SPSC async bridges for push-style sink interfaces
ccc_add_async_bridge(state_estimate contracts/state_estimate.idl INTERFACE IStateSink)
ccc_add_async_bridge(safety_monitor contracts/safety_monitor.idl INTERFACE ISafetyStatusSink)
ccc_add_async_bridge(diagnostics    contracts/diagnostics.idl    INTERFACE IDiagnosticsSink)
ccc_add_async_bridge(state_filter   contracts/state_filter.idl   INTERFACE IFilterStatusSink)

include(GNUInstallDirs)
install(TARGETS
    state_estimate_tx
    state_estimate_rx
    safety_monitor_tx
    safety_monitor_rx
    diagnostics_tx
    diagnostics_rx
    state_filter_tx
    state_filter_rx
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/transform_tree.idl
    contracts/state_estimate.idl
    contracts/safety_monitor.idl
    contracts/axis_control.idl
    contracts/motion_profile.idl
    contracts/diagnostics.idl
    contracts/system_model.idl
    contracts/state_filter.idl
    contracts/signal_filter.idl
    contracts/config_space.idl
    contracts/path_planning.idl
    contracts/trajectory_generation.idl
    contracts/feedback_control.idl
    contracts/path_tracking.idl
    contracts/contracts.lock
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/robotics_core_contracts"
)
