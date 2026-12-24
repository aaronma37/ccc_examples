cmake_minimum_required(VERSION 3.20)
project(space_sim_vk VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_program(GLSLC_BIN glslc REQUIRED)

find_file(VK_CONTEXT_IDL NAMES vk_context.idl PATH_SUFFIXES share/ccc/contracts/arm_contracts REQUIRED)
find_file(SPACE_WORLD_API_IDL NAMES space_world_api.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
find_file(SPACE_VIZ_IDL NAMES space_viz.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
find_file(SPACE_CTRL_IDL NAMES space_ctrl.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
ccc_add_contract(vk_context "${VK_CONTEXT_IDL}")
ccc_add_contract(space_world_api "${SPACE_WORLD_API_IDL}")
ccc_add_contract(space_viz "${SPACE_VIZ_IDL}")
ccc_add_contract(space_ctrl "${SPACE_CTRL_IDL}")

# Depth-1 Leaf Library (pure C99 RK4 multi-body gravity + complex spacecraft dynamics)
ccc_add_leaf_lib(orbital_c99
    INCLUDE_DIR leaf_libs/orbital_c99
    SOURCES     leaf_libs/orbital_c99/orbital_c99.c
)

# Compile space_step.comp -> SPIR-V -> embedded C++ header
set(SPACE_STEP_SPV "${CMAKE_BINARY_DIR}/generated/shaders/space_step.spv")
set(SPACE_STEP_HDR "${CMAKE_BINARY_DIR}/generated/shaders/space_step_spv.h")
add_custom_command(
    OUTPUT "${SPACE_STEP_SPV}" "${SPACE_STEP_HDR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated/shaders"
    COMMAND "${GLSLC_BIN}" --target-env=vulkan1.3 -O "${CMAKE_SOURCE_DIR}/shaders/space_step.comp" -o "${SPACE_STEP_SPV}"
    COMMAND "${CMAKE_COMMAND}"
        "-DSPV_FILE=${SPACE_STEP_SPV}"
        "-DOUT_HEADER=${SPACE_STEP_HDR}"
        "-DVAR_NAME=kSpaceStepSpv"
        -P "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    DEPENDS "${CMAKE_SOURCE_DIR}/shaders/space_step.comp" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    COMMENT "Compiling SPIR-V compute shader: space_step.comp"
    VERBATIM
)
add_custom_target(space_step_shader_gen DEPENDS "${SPACE_STEP_HDR}")

# Layer 3 Vulkan Compute Plugin (2,048-env batch RK4 + Tier-2 VRAM snapshots)
ccc_add_plugin(space_sim_vk
    SOURCES     plugins/space_sim_vk/space_sim_vk.cpp
    CONTRACTS   vk_context space_world_api
    STATIC_LIBS orbital_c99
)
add_dependencies(space_sim_vk space_step_shader_gen)
target_include_directories(space_sim_vk PRIVATE "${CMAKE_BINARY_DIR}/generated/shaders")

ccc_add_plugin(space_gpu_orchestrator
    SOURCES     plugins/space_gpu_orchestrator/space_gpu_orchestrator.cpp
    CONTRACTS   space_world_api space_viz space_ctrl
    STATIC_LIBS orbital_c99
)

# Standalone C99 verification test for M0
add_executable(test_orbital_c99 tests/test_orbital_c99.c)
target_link_libraries(test_orbital_c99 PRIVATE orbital_c99 m)
target_include_directories(test_orbital_c99 PRIVATE leaf_libs/orbital_c99)

include(GNUInstallDirs)
install(TARGETS orbital_c99
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
install(TARGETS space_sim_vk space_gpu_orchestrator
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
