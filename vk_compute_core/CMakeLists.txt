cmake_minimum_required(VERSION 3.20)
project(vk_compute_core VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)
find_package(Vulkan REQUIRED)

find_file(VK_CONTEXT_IDL
    NAMES vk_context.idl
    PATH_SUFFIXES share/ccc/contracts/arm_contracts
    REQUIRED
)
ccc_add_contract(vk_context "${VK_CONTEXT_IDL}")

ccc_add_plugin(vk_context_svc
    SOURCES src/vk_context_svc.cpp
    CONTRACTS vk_context
)
target_link_libraries(vk_context_svc PRIVATE Vulkan::Vulkan)

include(GNUInstallDirs)
install(TARGETS vk_context_svc
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
