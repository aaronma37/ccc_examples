cmake_minimum_required(VERSION 3.20)
project(viz_ornithopter_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
find_package(OpenGL REQUIRED)

find_file(ORNITHOPTER_SIM_IDL NAMES ornithopter_sim.idl PATH_SUFFIXES share/ccc/contracts/ornithopter_contracts REQUIRED)
find_file(ORNITHOPTER_UI_IDL  NAMES ornithopter_ui.idl  PATH_SUFFIXES share/ccc/contracts/ornithopter_contracts REQUIRED)
ccc_add_contract(ornithopter_sim "${ORNITHOPTER_SIM_IDL}")
ccc_add_contract(ornithopter_ui  "${ORNITHOPTER_UI_IDL}")

ccc_add_plugin(opengl_ornithopter_viz
    SOURCES   src/opengl_ornithopter_viz.cpp
    CONTRACTS ornithopter_sim ornithopter_ui
)
target_link_libraries(opengl_ornithopter_viz PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

include(GNUInstallDirs)
install(TARGETS opengl_ornithopter_viz
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
