cmake_minimum_required(VERSION 3.20)
project(arm_contracts VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Layer 2: Multi-Agent Articulated Arm & Vulkan Wave32 RHEA Contracts
ccc_add_contract(vk_context    contracts/vk_context.idl)
ccc_add_contract(arm_world_api contracts/arm_world_api.idl)
ccc_add_contract(arm_cmd       contracts/arm_cmd.idl)
ccc_add_contract(arm_viz       contracts/arm_viz.idl)
ccc_add_contract(rhea_debug    contracts/rhea_debug.idl)

# Auto-generated cross-thread SPSC async bridges
ccc_add_async_bridge(arm_cmd    contracts/arm_cmd.idl)
ccc_add_async_bridge(arm_viz    contracts/arm_viz.idl)
ccc_add_async_bridge(rhea_debug contracts/rhea_debug.idl)

include(GNUInstallDirs)
install(TARGETS
    arm_cmd_tx
    arm_cmd_rx
    arm_viz_tx
    arm_viz_rx
    rhea_debug_tx
    rhea_debug_rx
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/vk_context.idl
    contracts/arm_world_api.idl
    contracts/arm_cmd.idl
    contracts/arm_viz.idl
    contracts/rhea_debug.idl
    contracts/contracts.lock
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/arm_contracts"
)
