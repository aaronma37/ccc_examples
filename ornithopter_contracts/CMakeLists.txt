cmake_minimum_required(VERSION 3.20)
project(ornithopter_contracts VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ccc REQUIRED)

ccc_add_contract(ornithopter_sim contracts/ornithopter_sim.idl)
ccc_add_contract(ornithopter_ui  contracts/ornithopter_ui.idl)

ccc_add_async_bridge(ornithopter_sim contracts/ornithopter_sim.idl INTERFACE IOrnithopterVizSink)
ccc_add_async_bridge(ornithopter_ui  contracts/ornithopter_ui.idl  INTERFACE IOrnithopterUiSink)

include(GNUInstallDirs)
install(TARGETS
    ornithopter_sim_tx
    ornithopter_sim_rx
    ornithopter_ui_tx
    ornithopter_ui_rx
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/ccc/plugins"
)
install(FILES
    contracts/ornithopter_sim.idl
    contracts/ornithopter_ui.idl
    contracts/contracts.lock
    DESTINATION "${CMAKE_INSTALL_DATADIR}/ccc/contracts/ornithopter_contracts"
)
