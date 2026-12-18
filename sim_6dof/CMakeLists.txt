cmake_minimum_required(VERSION 3.20)
project(sim_6dof VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Layer 2: Flat POD & Functional Interface Contracts
ccc_add_contract(rigid_body    contracts/rigid_body.idl)
ccc_add_contract(force_model   contracts/force_model.idl)
ccc_add_contract(sim_telemetry contracts/sim_telemetry.idl)

# Auto-generated cross-thread SPSC async bridge for SimTelemetry::ISimTelemetrySink
ccc_add_async_bridge(sim_telemetry contracts/sim_telemetry.idl)

# Depth-1 Zero-Dependency Leaf Library (quaternion & vector math)
ccc_add_leaf_lib(math6dof
    INCLUDE_DIR leaf_libs/math6dof
    SOURCES leaf_libs/math6dof/math6dof.c
)

# Layer 3: Self-Contained Plugins
ccc_add_plugin(rigid_body_6dof
    SOURCES plugins/rigid_body_6dof/rigid_body_6dof.cpp
    CONTRACTS rigid_body
    STATIC_LIBS math6dof
)

ccc_add_plugin(gravity_drag_model
    SOURCES plugins/gravity_drag_model/gravity_drag_model.cpp
    CONTRACTS force_model
    STATIC_LIBS math6dof
)

ccc_add_plugin(sim_stepper
    SOURCES plugins/sim_stepper/sim_stepper.cpp
    CONTRACTS rigid_body force_model sim_telemetry
)

ccc_add_plugin(telemetry_sink
    SOURCES plugins/telemetry_sink/telemetry_sink.cpp
    CONTRACTS sim_telemetry
)

# Install plugins + contracts into the shared ccc prefix (e.g. ~/.local/ccc)
include(GNUInstallDirs)
install(TARGETS
    rigid_body_6dof
    gravity_drag_model
    sim_stepper
    telemetry_sink
    sim_telemetry_tx
    sim_telemetry_rx
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/rigid_body.idl
    contracts/force_model.idl
    contracts/sim_telemetry.idl
    contracts/contracts.lock
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/sim_6dof"
)
