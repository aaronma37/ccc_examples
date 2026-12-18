cmake_minimum_required(VERSION 3.20)
project(viz_robotics_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
find_package(OpenGL REQUIRED)

find_file(VIZ_STREAM_IDL
    NAMES viz_stream.idl
    PATH_SUFFIXES share/ccc/contracts/robotics_contracts
    REQUIRED
)
find_file(SIM_CONTROL_IDL
    NAMES sim_control.idl
    PATH_SUFFIXES share/ccc/contracts/robotics_contracts
    REQUIRED
)
ccc_add_contract(viz_stream  "${VIZ_STREAM_IDL}")
ccc_add_contract(sim_control "${SIM_CONTROL_IDL}")

ccc_add_plugin(opengl_robotics_viz
    SOURCES src/opengl_robotics_viz.cpp
    CONTRACTS viz_stream sim_control
)
target_link_libraries(opengl_robotics_viz PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

include(GNUInstallDirs)
install(TARGETS opengl_robotics_viz
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
