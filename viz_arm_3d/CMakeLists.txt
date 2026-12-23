cmake_minimum_required(VERSION 3.20)
project(viz_arm_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
find_package(OpenGL REQUIRED)

foreach(_idl arm_viz rhea_debug)
    string(TOUPPER "${_idl}" _var)
    find_file(${_var}_IDL
        NAMES "${_idl}.idl"
        PATH_SUFFIXES share/ccc/contracts/arm_contracts
        REQUIRED
    )
    ccc_add_contract(${_idl} "${${_var}_IDL}")
endforeach()

ccc_add_plugin(opengl_arm_viz
    SOURCES src/opengl_arm_viz.cpp
    CONTRACTS arm_viz rhea_debug
)
target_link_libraries(opengl_arm_viz PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

include(GNUInstallDirs)
install(TARGETS opengl_arm_viz
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
