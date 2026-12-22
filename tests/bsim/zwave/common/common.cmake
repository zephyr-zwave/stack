# SPDX-License-Identifier: Apache-2.0

# Remote radios for the tests: include before find_package(Zephyr), then call
# zwave_bridge_sources() after project().

list(APPEND DTS_ROOT ${CMAKE_CURRENT_LIST_DIR})
set(ZWAVE_BSIM_COMMON ${CMAKE_CURRENT_LIST_DIR})

function(zwave_bridge_sources)
  target_sources(app PRIVATE
    ${ZWAVE_BSIM_COMMON}/zwave_bridge.c
    ${ZWAVE_BSIM_COMMON}/zwave_radio_remote.c
  )
  target_include_directories(app PRIVATE
    ${ZWAVE_BSIM_COMMON}
    ${BSIM_COMPONENTS_PATH}/libUtilv1/src
    ${BSIM_COMPONENTS_PATH}/libPhyComv1/src
  )
  # The bridge sends beams, which the driver API cannot, through the driver's RAIL handle.
  target_link_options(app PUBLIC -Wl,--wrap=sl_rail_init)
endfunction()
