# SPDX-License-Identifier: AGPL-3.0-or-later
cmake_minimum_required(VERSION 3.16)
project(nomodem_cell_scan_host_tests C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON) # matches m5stack:esp32@2.1.4 -std=gnu++11

option(NOMODEM_ENABLE_SANITIZERS "Enable ASan/UBSan on host tests" ON)

find_package(Threads REQUIRED)

set(MAIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../main")
set(LTE20_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../components/lte20")

add_compile_options(-Wall -Wextra -Werror)
if(NOMODEM_ENABLE_SANITIZERS)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()

enable_testing()

# Legacy standalone regression tests
add_executable(sib16_test
    sib16_test.c
    "${MAIN_DIR}/sib1.c"
    "${MAIN_DIR}/sib16.c"
)
target_include_directories(sib16_test PRIVATE "${MAIN_DIR}")
add_test(NAME sib16_test COMMAND sib16_test)

add_executable(timing_test timing_test.c)
target_include_directories(timing_test PRIVATE "${MAIN_DIR}")
add_test(NAME timing_test COMMAND timing_test)

add_executable(bands_test
    bands_test.c
    "${MAIN_DIR}/bands.c"
)
target_include_directories(bands_test PRIVATE "${MAIN_DIR}")
add_test(NAME bands_test COMMAND bands_test)

add_executable(distributed_grid_test distributed_grid_test.c)
target_include_directories(distributed_grid_test PRIVATE "${LTE20_DIR}")
add_test(NAME distributed_grid_test COMMAND distributed_grid_test)

# Milestone 1: ETWS UPER decode, CBS text, dedup/reassembly, clock
add_executable(etws_decode_test
    etws_decode_test.c
    "${MAIN_DIR}/sib1.c"
    "${MAIN_DIR}/sib16.c"
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/etws_rx.c"
)
target_include_directories(etws_decode_test PRIVATE "${MAIN_DIR}")
target_link_libraries(etws_decode_test PRIVATE Threads::Threads m)
add_test(NAME etws_decode_test COMMAND etws_decode_test)

# Milestone 2: Simulated UPER triggers, OLED alert UI, M5STACK-U132 buzzer HAL, button
add_executable(etws_hw_ui_test
    etws_hw_ui_test.c
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/etws_sim.c"
    "${MAIN_DIR}/oled_meter.c"
    "${MAIN_DIR}/buzzer_u132.c"
    "${MAIN_DIR}/etws_button.c"
)
target_include_directories(etws_hw_ui_test PRIVATE "${MAIN_DIR}")
target_link_libraries(etws_hw_ui_test PRIVATE Threads::Threads m)
add_test(NAME etws_hw_ui_test COMMAND etws_hw_ui_test)

# Milestone 3: Home Assistant API, rule engine, secret redaction, fault isolation
add_executable(etws_api_test
    etws_api_test.c
    etws_transport_posix.c
    "${MAIN_DIR}/sib1.c"
    "${MAIN_DIR}/sib16.c"
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/etws_rx.c"
    "${MAIN_DIR}/etws_config.c"
    "${MAIN_DIR}/etws_rule.c"
    "${MAIN_DIR}/etws_api.c"
    "${MAIN_DIR}/etws_dispatcher.c"
    "${MAIN_DIR}/radio_arbiter.c"
    "${MAIN_DIR}/oled_meter.c"
    "${MAIN_DIR}/buzzer_u132.c"
)
target_include_directories(etws_api_test PRIVATE "${MAIN_DIR}")
target_compile_definitions(etws_api_test PRIVATE
    MOCK_HA_SERVER_PATH="${CMAKE_CURRENT_SOURCE_DIR}/mock_ha_server.py"
)
target_link_libraries(etws_api_test PRIVATE Threads::Threads m)
add_test(NAME etws_api_test COMMAND etws_api_test)

# Milestone 4: End-to-end host integration test
add_executable(etws_integration_test
    etws_integration_test.c
    etws_transport_posix.c
    "${MAIN_DIR}/sib1.c"
    "${MAIN_DIR}/sib16.c"
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/etws_rx.c"
    "${MAIN_DIR}/etws_sim.c"
    "${MAIN_DIR}/etws_config.c"
    "${MAIN_DIR}/etws_rule.c"
    "${MAIN_DIR}/etws_api.c"
    "${MAIN_DIR}/etws_dispatcher.c"
    "${MAIN_DIR}/radio_arbiter.c"
    "${MAIN_DIR}/oled_meter.c"
    "${MAIN_DIR}/buzzer_u132.c"
    "${MAIN_DIR}/etws_button.c"
)
target_include_directories(etws_integration_test PRIVATE "${MAIN_DIR}")
target_compile_definitions(etws_integration_test PRIVATE
    MOCK_HA_SERVER_PATH="${CMAKE_CURRENT_SOURCE_DIR}/mock_ha_server.py"
)
target_link_libraries(etws_integration_test PRIVATE Threads::Threads m)
add_test(NAME etws_integration_test COMMAND etws_integration_test)

# 2-chip UART bridge: cycle-accurate 8N1 bit timing, wraparound, and NDJSON framing
add_executable(etws_uart_test
    etws_uart_test.c
    "${MAIN_DIR}/sib1.c"
    "${MAIN_DIR}/sib16.c"
    "${MAIN_DIR}/etws_uart.c"
    "${MAIN_DIR}/etws_rx.c"
    "${MAIN_DIR}/etws_api.c"
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/etws_config.c"
    "${MAIN_DIR}/etws_rule.c"
)
target_include_directories(etws_uart_test PRIVATE "${MAIN_DIR}")
target_link_libraries(etws_uart_test PRIVATE Threads::Threads m)
add_test(NAME etws_uart_test COMMAND etws_uart_test)

# C++11 ATOM Lite bridge core unit tests (round-trip with XIAO etws_uart)
set(BRIDGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../atom_lite_bridge")
add_executable(atom_bridge_test
    atom_bridge_test.cpp
    "${MAIN_DIR}/sib1.c"
    "${MAIN_DIR}/sib16.c"
    "${MAIN_DIR}/etws_uart.c"
    "${MAIN_DIR}/etws_rx.c"
    "${MAIN_DIR}/etws_api.c"
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/etws_config.c"
    "${MAIN_DIR}/etws_rule.c"
)
target_include_directories(atom_bridge_test PRIVATE "${MAIN_DIR}" "${BRIDGE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(atom_bridge_test PRIVATE Threads::Threads m)
add_test(NAME atom_bridge_test COMMAND atom_bridge_test)

# JP LTE auto scan, cell ranking, fixed-frequency lock mode, NVS persistence & OLED integration
add_executable(autoscan_test
    autoscan_test.c
    "${MAIN_DIR}/autoscan.c"
    "${MAIN_DIR}/etws_config.c"
    "${MAIN_DIR}/etws_decode.c"
    "${MAIN_DIR}/oled_meter.c"
)
target_include_directories(autoscan_test PRIVATE "${MAIN_DIR}")
target_link_libraries(autoscan_test PRIVATE Threads::Threads m)
add_test(NAME autoscan_test COMMAND autoscan_test)

# Portable CLI parser, URL validator, and help/usage formatter unit tests
add_executable(cell_scan_cli_test
    cell_scan_cli_test.c
    "${MAIN_DIR}/cell_scan_cli.c"
)
target_include_directories(cell_scan_cli_test PRIVATE "${MAIN_DIR}")
target_link_libraries(cell_scan_cli_test PRIVATE m)
add_test(NAME cell_scan_cli_test COMMAND cell_scan_cli_test)

# Candidate priority (PR #30), MIB eligibility (PR #48), and TDD/FDD layout distinctness
add_executable(candidates_test candidates_test.c)
target_include_directories(candidates_test PRIVATE "${MAIN_DIR}")
add_test(NAME candidates_test COMMAND candidates_test)

# All four LTE sync layouts (FDD/TDD x normal/extended CP) + quiet-tail guard (PR #31, PR #65)
add_executable(sync_test
    sync_test.c
    "${MAIN_DIR}/pss.c"
    "${MAIN_DIR}/sss.c"
    "${MAIN_DIR}/synth.c"
)
target_include_directories(sync_test PRIVATE "${MAIN_DIR}")
target_compile_definitions(sync_test PRIVATE _GNU_SOURCE)
target_link_libraries(sync_test PRIVATE m)
add_test(NAME sync_test COMMAND sync_test)
