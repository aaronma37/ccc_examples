cmake_minimum_required(VERSION 3.20)
project(viz_space_3d VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
find_package(OpenGL REQUIRED)

foreach(_idl space_viz space_train_viz space_ctrl)
    string(TOUPPER "${_idl}" _var)
    find_file(${_var}_IDL
        NAMES "${_idl}.idl"
        PATH_SUFFIXES share/ccc/contracts/space_contracts
        REQUIRED
    )
    ccc_add_contract(${_idl} "${${_var}_IDL}")
endforeach()

ccc_add_plugin(opengl_space_viz
    SOURCES src/opengl_space_viz.cpp
    CONTRACTS space_viz space_ctrl
)
target_link_libraries(opengl_space_viz PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

ccc_add_plugin(train_viz_gl
    SOURCES src/train_viz_gl.cpp
    CONTRACTS space_train_viz
)
target_link_libraries(train_viz_gl PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

include(GNUInstallDirs)
install(TARGETS opengl_space_viz train_viz_gl
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
