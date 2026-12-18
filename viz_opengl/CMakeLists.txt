cmake_minimum_required(VERSION 3.20)
project(viz_opengl VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
find_package(OpenGL REQUIRED)

# Locate the shared SimTelemetry@v1 IDL installed by sim_6dof in the ccc prefix
find_file(SIM_TELEMETRY_IDL
    NAMES sim_telemetry.idl
    PATH_SUFFIXES share/ccc/contracts/sim_6dof
    REQUIRED
)

ccc_add_contract(sim_telemetry "${SIM_TELEMETRY_IDL}")

ccc_add_plugin(opengl_6dof_viz
    SOURCES src/opengl_6dof_viz.cpp
    CONTRACTS sim_telemetry
)
target_link_libraries(opengl_6dof_viz PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

include(GNUInstallDirs)
install(TARGETS opengl_6dof_viz
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
