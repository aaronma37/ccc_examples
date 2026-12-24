cmake_minimum_required(VERSION 3.20)
project(rl_train_viz VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
find_package(OpenGL REQUIRED)

# Layer 2: Generic RL Training Dashboard Contract + Async SPSC Bridge
ccc_add_contract(rl_train_viz contracts/rl_train_viz.idl)
ccc_add_async_bridge(rl_train_viz contracts/rl_train_viz.idl)

# Layer 3: Reusable TrueType-Rendered Live RL Training Dashboard + Best-Model Eval Viewer
ccc_add_plugin(rl_train_dashboard
    SOURCES src/rl_train_dashboard.cpp
    CONTRACTS rl_train_viz
)
target_include_directories(rl_train_dashboard PRIVATE "${CMAKE_SOURCE_DIR}/third_party")
target_link_libraries(rl_train_dashboard PRIVATE
    PkgConfig::SDL2
    OpenGL::GL
)

include(GNUInstallDirs)
install(TARGETS
    rl_train_viz_tx
    rl_train_viz_rx
    rl_train_dashboard
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/rl_train_viz.idl
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/rl_train_viz"
)
