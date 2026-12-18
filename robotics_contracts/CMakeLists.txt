cmake_minimum_required(VERSION 3.20)
project(robotics_contracts VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Layer 2: Reusable Stack-Agnostic Robotics Contracts
ccc_add_contract(world_scene    contracts/world_scene.idl)
ccc_add_contract(range_scan     contracts/range_scan.idl)
ccc_add_contract(obstacle_map   contracts/obstacle_map.idl)
ccc_add_contract(motion_control contracts/motion_control.idl)
ccc_add_contract(viz_stream     contracts/viz_stream.idl)
ccc_add_contract(sim_control    contracts/sim_control.idl)

# Auto-generated cross-thread SPSC async bridges
ccc_add_async_bridge(viz_stream  contracts/viz_stream.idl)
ccc_add_async_bridge(sim_control contracts/sim_control.idl)

include(GNUInstallDirs)
install(TARGETS
    viz_stream_tx
    viz_stream_rx
    sim_control_tx
    sim_control_rx
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/world_scene.idl
    contracts/range_scan.idl
    contracts/obstacle_map.idl
    contracts/motion_control.idl
    contracts/viz_stream.idl
    contracts/sim_control.idl
    contracts/contracts.lock
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/robotics_contracts"
)
