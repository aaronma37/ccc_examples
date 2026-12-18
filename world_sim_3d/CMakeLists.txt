cmake_minimum_required(VERSION 3.20)
project(world_sim_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Locate shared robotics_contracts IDL files from the installed ccc prefix
foreach(_idl world_scene range_scan obstacle_map motion_control viz_stream sim_control)
    string(TOUPPER "${_idl}" _var)
    find_file(${_var}_IDL
        NAMES "${_idl}.idl"
        PATH_SUFFIXES share/ccc/contracts/robotics_contracts
        REQUIRED
    )
    ccc_add_contract(${_idl} "${${_var}_IDL}")
endforeach()

# Depth-1 Zero-Dependency Leaf Library (3D raycasting, quaternion & PRNG math)
ccc_add_leaf_lib(geom3d
    INCLUDE_DIR leaf_libs/geom3d
    SOURCES leaf_libs/geom3d/geom3d.c
)

# Layer 3 Reusable Plugins
ccc_add_plugin(multi_agent_world
    SOURCES plugins/multi_agent_world/multi_agent_world.cpp
    CONTRACTS world_scene
    STATIC_LIBS geom3d
)

ccc_add_plugin(lidar_raycaster
    SOURCES plugins/lidar_raycaster/lidar_raycaster.cpp
    CONTRACTS world_scene range_scan
    STATIC_LIBS geom3d
)

ccc_add_plugin(sim_orchestrator
    SOURCES plugins/sim_orchestrator/sim_orchestrator.cpp
    CONTRACTS world_scene range_scan obstacle_map motion_control viz_stream sim_control
)

include(GNUInstallDirs)
install(TARGETS
    multi_agent_world
    lidar_raycaster
    sim_orchestrator
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
