cmake_minimum_required(VERSION 3.20)
project(nav_local_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

find_file(MOTION_CONTROL_IDL
    NAMES motion_control.idl
    PATH_SUFFIXES share/ccc/contracts/robotics_contracts
    REQUIRED
)
ccc_add_contract(motion_control "${MOTION_CONTROL_IDL}")

ccc_add_leaf_lib(cbf3d
    INCLUDE_DIR leaf_libs/cbf3d
    SOURCES leaf_libs/cbf3d/cbf3d.c
)

ccc_add_plugin(nav_cbf_orca
    SOURCES plugins/nav_cbf_orca/nav_cbf_orca.cpp
    CONTRACTS motion_control
    STATIC_LIBS cbf3d
)

ccc_add_plugin(nav_apf
    SOURCES plugins/nav_apf/nav_apf.cpp
    CONTRACTS motion_control
)

include(GNUInstallDirs)
install(TARGETS
    nav_cbf_orca
    nav_apf
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
