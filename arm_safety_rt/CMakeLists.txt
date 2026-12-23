cmake_minimum_required(VERSION 3.20)
project(arm_safety_rt VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

find_file(ARM_CMD_IDL
    NAMES arm_cmd.idl
    PATH_SUFFIXES share/ccc/contracts/arm_contracts
    REQUIRED
)
ccc_add_contract(arm_cmd "${ARM_CMD_IDL}")

# Depth-1 Zero-Dependency Leaf Library (7-DOF FK, capsule distance, RT joint clamp)
ccc_add_leaf_lib(kinematics_c99
    INCLUDE_DIR leaf_libs/kinematics_c99
    SOURCES leaf_libs/kinematics_c99/kin99.c
)

# Zero-Heap Deterministic RT Safety Shield Plugin
ccc_add_plugin(arm_safety_shield
    SOURCES plugins/arm_safety_shield/arm_safety_shield.cpp
    CONTRACTS arm_cmd
    STATIC_LIBS kinematics_c99
)

include(GNUInstallDirs)
install(TARGETS arm_safety_shield
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
