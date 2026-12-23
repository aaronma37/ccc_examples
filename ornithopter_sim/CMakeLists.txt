cmake_minimum_required(VERSION 3.20)
project(ornithopter_sim VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Ornithopter-specific contracts
find_file(ORNITHOPTER_SIM_IDL NAMES ornithopter_sim.idl PATH_SUFFIXES share/ccc/contracts/ornithopter_contracts REQUIRED)
find_file(ORNITHOPTER_UI_IDL  NAMES ornithopter_ui.idl  PATH_SUFFIXES share/ccc/contracts/ornithopter_contracts REQUIRED)
ccc_add_contract(ornithopter_sim "${ORNITHOPTER_SIM_IDL}")
ccc_add_contract(ornithopter_ui  "${ORNITHOPTER_UI_IDL}")

# Canonical general-robotics core contracts
set(CORE_CONTRACTS
    signal_filter state_estimate transform_tree config_space
    path_planning trajectory_generation path_tracking
    axis_control safety_monitor diagnostics
)
foreach(c IN LISTS CORE_CONTRACTS)
    string(TOUPPER "${c}" C_UP)
    find_file(${C_UP}_IDL NAMES ${c}.idl PATH_SUFFIXES share/ccc/contracts/robotics_core_contracts REQUIRED)
    ccc_add_contract(${c} "${${C_UP}_IDL}")
endforeach()

# Depth-1 Leaf Library (pure C99 blade-element flapping-wing aerodynamics + sensors)
ccc_add_leaf_lib(ornithopter_aero_c99
    INCLUDE_DIR leaf_libs/ornithopter_aero_c99
    SOURCES     leaf_libs/ornithopter_aero_c99/orn_aero.c
)

# Layer 3 Plugins (CCC_MEM_STATIC_ONLY, deterministic)
ccc_add_plugin(ornithopter_plant
    SOURCES     plugins/ornithopter_plant/ornithopter_plant.cpp
    CONTRACTS   ornithopter_sim
    STATIC_LIBS ornithopter_aero_c99
)

ccc_add_plugin(ornithopter_autopilot
    SOURCES     plugins/ornithopter_autopilot/ornithopter_autopilot.cpp
    CONTRACTS   ornithopter_sim ornithopter_ui
                signal_filter state_estimate transform_tree config_space
                path_planning trajectory_generation path_tracking
                axis_control safety_monitor diagnostics
)

include(GNUInstallDirs)
install(TARGETS ornithopter_plant ornithopter_autopilot
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
