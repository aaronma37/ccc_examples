cmake_minimum_required(VERSION 3.20)
project(rhea_planner_vk VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_program(GLSLC_BIN glslc REQUIRED)

foreach(_idl vk_context arm_world_api)
    string(TOUPPER "${_idl}" _var)
    find_file(${_var}_IDL
        NAMES "${_idl}.idl"
        PATH_SUFFIXES share/ccc/contracts/arm_contracts
        REQUIRED
    )
    ccc_add_contract(${_idl} "${${_var}_IDL}")
endforeach()

set(SHADER_HEADERS "")
function(compile_comp_shader NAME VAR_NAME)
    set(SRC "${CMAKE_SOURCE_DIR}/shaders/${NAME}.comp")
    set(SPV "${CMAKE_BINARY_DIR}/generated/shaders/${NAME}.spv")
    set(HDR "${CMAKE_BINARY_DIR}/generated/shaders/${NAME}_spv.h")
    add_custom_command(
        OUTPUT "${SPV}" "${HDR}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated/shaders"
        COMMAND "${GLSLC_BIN}" --target-env=vulkan1.3 -O "${SRC}" -o "${SPV}"
        COMMAND "${CMAKE_COMMAND}"
            "-DSPV_FILE=${SPV}"
            "-DOUT_HEADER=${HDR}"
            "-DVAR_NAME=${VAR_NAME}"
            -P "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
        DEPENDS "${SRC}" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.cmake"
        COMMENT "Compiling SPIR-V compute shader: ${NAME}.comp"
        VERBATIM
    )
    list(APPEND SHADER_HEADERS "${HDR}")
    set(SHADER_HEADERS "${SHADER_HEADERS}" PARENT_SCOPE)
endfunction()

compile_comp_shader(grid_clear  kGridClearSpv)
compile_comp_shader(grid_insert kGridInsertSpv)
compile_comp_shader(grid_query  kGridQuerySpv)
compile_comp_shader(rhea_wave32 kRheaWave32Spv)

add_custom_target(rhea_shaders_gen DEPENDS ${SHADER_HEADERS})

ccc_add_plugin(rhea_planner_vk
    SOURCES plugins/rhea_planner_vk/rhea_planner_vk.cpp
    CONTRACTS vk_context arm_world_api
)
add_dependencies(rhea_planner_vk rhea_shaders_gen)
target_include_directories(rhea_planner_vk PRIVATE "${CMAKE_BINARY_DIR}/generated/shaders")

ccc_add_plugin(ik_apf_baseline
    SOURCES plugins/ik_apf_baseline/ik_apf_baseline.cpp
    CONTRACTS vk_context arm_world_api
)

include(GNUInstallDirs)
install(TARGETS
    rhea_planner_vk
    ik_apf_baseline
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
