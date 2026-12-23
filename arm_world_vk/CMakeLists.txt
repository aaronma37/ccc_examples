cmake_minimum_required(VERSION 3.20)
project(arm_world_vk VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_program(GLSLC_BIN glslc REQUIRED)

foreach(_idl vk_context arm_world_api arm_cmd arm_viz rhea_debug)
    string(TOUPPER "${_idl}" _var)
    find_file(${_var}_IDL
        NAMES "${_idl}.idl"
        PATH_SUFFIXES share/ccc/contracts/arm_contracts
        REQUIRED
    )
    ccc_add_contract(${_idl} "${${_var}_IDL}")
endforeach()

# Compile arm_step.comp -> SPIR-V -> embedded C++ header
set(ARM_STEP_SPV "${CMAKE_BINARY_DIR}/generated/shaders/arm_step.spv")
set(ARM_STEP_HDR "${CMAKE_BINARY_DIR}/generated/shaders/arm_step_spv.h")
add_custom_command(
    OUTPUT "${ARM_STEP_SPV}" "${ARM_STEP_HDR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated/shaders"
    COMMAND "${GLSLC_BIN}" --target-env=vulkan1.3 -O "${CMAKE_SOURCE_DIR}/shaders/arm_step.comp" -o "${ARM_STEP_SPV}"
    COMMAND "${CMAKE_COMMAND}"
        "-DSPV_FILE=${ARM_STEP_SPV}"
        "-DOUT_HEADER=${ARM_STEP_HDR}"
        "-DVAR_NAME=kArmStepSpv"
        -P "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    DEPENDS "${CMAKE_SOURCE_DIR}/shaders/arm_step.comp" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
    COMMENT "Compiling SPIR-V compute shader: arm_step.comp"
    VERBATIM
)
add_custom_target(arm_step_shader_gen DEPENDS "${ARM_STEP_HDR}")

ccc_add_plugin(arm_world_vk
    SOURCES plugins/arm_world_vk/arm_world_vk.cpp
    CONTRACTS vk_context arm_world_api
)
add_dependencies(arm_world_vk arm_step_shader_gen)
target_include_directories(arm_world_vk PRIVATE "${CMAKE_BINARY_DIR}/generated/shaders")

ccc_add_plugin(arm_gpu_orchestrator
    SOURCES plugins/arm_gpu_orchestrator/arm_gpu_orchestrator.cpp
    CONTRACTS arm_world_api arm_cmd arm_viz rhea_debug
)

include(GNUInstallDirs)
install(TARGETS
    arm_world_vk
    arm_gpu_orchestrator
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
