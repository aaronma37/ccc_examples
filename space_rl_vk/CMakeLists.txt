cmake_minimum_required(VERSION 3.20)
project(space_rl_vk VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_program(GLSLC_BIN glslc REQUIRED)

find_file(VK_CONTEXT_IDL NAMES vk_context.idl PATH_SUFFIXES share/ccc/contracts/arm_contracts REQUIRED)
find_file(SPACE_WORLD_API_IDL NAMES space_world_api.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
find_file(SPACE_RL_API_IDL NAMES space_rl_api.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
find_file(SPACE_VIZ_IDL NAMES space_viz.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
find_file(RL_TRAIN_VIZ_IDL NAMES rl_train_viz.idl PATH_SUFFIXES share/ccc/contracts/rl_train_viz REQUIRED)
find_file(SPACE_CTRL_IDL NAMES space_ctrl.idl PATH_SUFFIXES share/ccc/contracts/space_contracts REQUIRED)
ccc_add_contract(vk_context "${VK_CONTEXT_IDL}")
ccc_add_contract(space_world_api "${SPACE_WORLD_API_IDL}")
ccc_add_contract(space_rl_api "${SPACE_RL_API_IDL}")
ccc_add_contract(space_viz "${SPACE_VIZ_IDL}")
ccc_add_contract(rl_train_viz "${RL_TRAIN_VIZ_IDL}")
ccc_add_contract(space_ctrl "${SPACE_CTRL_IDL}")

set(RL_POLICY_SPV "${CMAKE_BINARY_DIR}/generated/shaders/rl_policy.spv")
set(RL_POLICY_HDR "${CMAKE_BINARY_DIR}/generated/shaders/rl_policy_spv.h")
add_custom_command(
    OUTPUT "${RL_POLICY_SPV}" "${RL_POLICY_HDR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated/shaders"
    COMMAND "${GLSLC_BIN}" --target-env=vulkan1.3 -O "${CMAKE_SOURCE_DIR}/shaders/rl_policy.comp" -o "${RL_POLICY_SPV}"
    COMMAND "${CMAKE_COMMAND}"
        "-DSPV_FILE=${RL_POLICY_SPV}"
        "-DOUT_HEADER=${RL_POLICY_HDR}"
        "-DVAR_NAME=kRlPolicySpv"
        -P "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    DEPENDS "${CMAKE_SOURCE_DIR}/shaders/rl_policy.comp" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    COMMENT "Compiling SPIR-V compute shader: rl_policy.comp"
    VERBATIM
)
add_custom_target(rl_policy_shader_gen DEPENDS "${RL_POLICY_HDR}")

set(DF_RL_SPV "${CMAKE_BINARY_DIR}/generated/shaders/dogfight_rl.spv")
set(DF_RL_HDR "${CMAKE_BINARY_DIR}/generated/shaders/dogfight_rl_spv.h")
add_custom_command(
    OUTPUT "${DF_RL_SPV}" "${DF_RL_HDR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated/shaders"
    COMMAND "${GLSLC_BIN}" --target-env=vulkan1.3 -O "${CMAKE_SOURCE_DIR}/shaders/dogfight_rl.comp" -o "${DF_RL_SPV}"
    COMMAND "${CMAKE_COMMAND}"
        "-DSPV_FILE=${DF_RL_SPV}"
        "-DOUT_HEADER=${DF_RL_HDR}"
        "-DVAR_NAME=kDogfightRlSpv"
        -P "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    DEPENDS "${CMAKE_SOURCE_DIR}/shaders/dogfight_rl.comp" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    COMMENT "Compiling SPIR-V compute shader: dogfight_rl.comp"
    VERBATIM
)
add_custom_target(dogfight_rl_shader_gen DEPENDS "${DF_RL_HDR}")

set(ES_ADAM_SPV "${CMAKE_BINARY_DIR}/generated/shaders/es_adam_update.spv")
set(ES_ADAM_HDR "${CMAKE_BINARY_DIR}/generated/shaders/es_adam_update_spv.h")
add_custom_command(
    OUTPUT "${ES_ADAM_SPV}" "${ES_ADAM_HDR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated/shaders"
    COMMAND "${GLSLC_BIN}" --target-env=vulkan1.3 -O "${CMAKE_SOURCE_DIR}/shaders/es_adam_update.comp" -o "${ES_ADAM_SPV}"
    COMMAND "${CMAKE_COMMAND}"
        "-DSPV_FILE=${ES_ADAM_SPV}"
        "-DOUT_HEADER=${ES_ADAM_HDR}"
        "-DVAR_NAME=kEsAdamUpdateSpv"
        -P "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    DEPENDS "${CMAKE_SOURCE_DIR}/shaders/es_adam_update.comp" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    COMMENT "Compiling SPIR-V compute shader: es_adam_update.comp"
    VERBATIM
)
add_custom_target(es_adam_shader_gen DEPENDS "${ES_ADAM_HDR}")

ccc_add_plugin(space_rl_vk
    SOURCES     plugins/space_rl_vk/space_rl_vk.cpp
    CONTRACTS   vk_context space_world_api space_rl_api rl_train_viz
)
add_dependencies(space_rl_vk rl_policy_shader_gen es_adam_shader_gen)
target_include_directories(space_rl_vk PRIVATE
    "${CMAKE_BINARY_DIR}/generated/shaders"
    "${CMAKE_SOURCE_DIR}/../space_sim_vk/build/generated/shaders"
    "${CMAKE_SOURCE_DIR}/../space_sim_vk/leaf_libs/orbital_c99"
)

find_library(ORBITAL_C99_LIB orbital_c99 PATH_SUFFIXES lib REQUIRED)
target_link_libraries(space_rl_vk PRIVATE "${ORBITAL_C99_LIB}")

ccc_add_plugin(space_rl_orchestrator
    SOURCES     plugins/space_rl_orchestrator/space_rl_orchestrator.cpp
    CONTRACTS   space_world_api space_rl_api space_viz space_ctrl
    STATIC_LIBS "${ORBITAL_C99_LIB}"
)
target_include_directories(space_rl_orchestrator PRIVATE "${CMAKE_SOURCE_DIR}/../space_sim_vk/leaf_libs/orbital_c99")

ccc_add_plugin(space_dogfight_orchestrator
    SOURCES     plugins/space_dogfight_orchestrator/space_dogfight_orchestrator.cpp
    CONTRACTS   vk_context space_world_api space_viz space_ctrl rl_train_viz
    STATIC_LIBS "${ORBITAL_C99_LIB}"
)
add_dependencies(space_dogfight_orchestrator dogfight_rl_shader_gen es_adam_shader_gen)
target_include_directories(space_dogfight_orchestrator PRIVATE
    "${CMAKE_BINARY_DIR}/generated/shaders"
    "${CMAKE_SOURCE_DIR}/../space_sim_vk/build/generated/shaders"
    "${CMAKE_SOURCE_DIR}/../space_sim_vk/leaf_libs/orbital_c99"
)

include(GNUInstallDirs)
install(TARGETS space_rl_vk space_rl_orchestrator space_dogfight_orchestrator
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
