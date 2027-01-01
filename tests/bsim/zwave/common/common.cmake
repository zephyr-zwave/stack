# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

# Remote radios for the tests: include before find_package(Zephyr), then call
# zwave_bridge_sources() after project().

list(APPEND DTS_ROOT ${CMAKE_CURRENT_LIST_DIR})
set(ZWAVE_BSIM_COMMON ${CMAKE_CURRENT_LIST_DIR})

# What every test image needs: call after project()
function(zwave_test_sources)
  add_subdirectory(${ZEPHYR_BASE}/tests/bsim/babblekit babblekit)
  target_link_libraries(app PRIVATE babblekit)
  target_include_directories(app PRIVATE ${ZWAVE_BSIM_COMMON})
endfunction()

function(zwave_bridge_sources)
  zwave_test_sources()
  target_sources(app PRIVATE
    ${ZWAVE_BSIM_COMMON}/zwave_bridge.c
    ${ZWAVE_BSIM_COMMON}/zwave_radio_remote.c
  )
  target_include_directories(app PRIVATE
    ${BSIM_COMPONENTS_PATH}/libUtilv1/src
    ${BSIM_COMPONENTS_PATH}/libPhyComv1/src
  )
endfunction()
