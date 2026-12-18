cmake_minimum_required(VERSION 3.20)
project(perception_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

find_file(OBSTACLE_MAP_IDL
    NAMES obstacle_map.idl
    PATH_SUFFIXES share/ccc/contracts/robotics_contracts
    REQUIRED
)
ccc_add_contract(obstacle_map "${OBSTACLE_MAP_IDL}")

ccc_add_leaf_lib(cluster3d
    INCLUDE_DIR leaf_libs/cluster3d
    SOURCES leaf_libs/cluster3d/cluster3d.c
)

ccc_add_plugin(lidar_cluster_tracker
    SOURCES plugins/lidar_cluster_tracker/lidar_cluster_tracker.cpp
    CONTRACTS obstacle_map
    STATIC_LIBS cluster3d
)

include(GNUInstallDirs)
install(TARGETS lidar_cluster_tracker
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
