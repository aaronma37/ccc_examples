cmake_minimum_required(VERSION 3.20)
project(space_contracts VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

# Layer 2: Orbital Acrobatics & 1v1 Gravity Dogfight Contracts
ccc_add_contract(space_cmd       contracts/space_cmd.idl)
ccc_add_contract(space_obs       contracts/space_obs.idl)
ccc_add_contract(space_ctrl      contracts/space_ctrl.idl)
ccc_add_contract(space_viz       contracts/space_viz.idl)
ccc_add_contract(space_train_viz contracts/space_train_viz.idl)
ccc_add_contract(space_world_api contracts/space_world_api.idl)
ccc_add_contract(space_rl_api    contracts/space_rl_api.idl)

# Auto-generated cross-thread SPSC async bridges
ccc_add_async_bridge(space_cmd       contracts/space_cmd.idl)
ccc_add_async_bridge(space_obs       contracts/space_obs.idl)
ccc_add_async_bridge(space_ctrl      contracts/space_ctrl.idl)
ccc_add_async_bridge(space_viz       contracts/space_viz.idl)
ccc_add_async_bridge(space_train_viz contracts/space_train_viz.idl)

include(GNUInstallDirs)
install(TARGETS
    space_cmd_tx
    space_cmd_rx
    space_obs_tx
    space_obs_rx
    space_ctrl_tx
    space_ctrl_rx
    space_viz_tx
    space_viz_rx
    space_train_viz_tx
    space_train_viz_rx
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/space_cmd.idl
    contracts/space_obs.idl
    contracts/space_ctrl.idl
    contracts/space_viz.idl
    contracts/space_train_viz.idl
    contracts/space_world_api.idl
    contracts/space_rl_api.idl
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/space_contracts"
)
