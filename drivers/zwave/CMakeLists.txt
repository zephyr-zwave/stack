# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(zwave_radio_common.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_RADIO_SHELL zwave_radio_shell.c)

if(CONFIG_ZWAVE_RADIO_SILABS_EFR32)
  zephyr_library_sources(zwave_radio_silabs_efr32.c)
  zephyr_library_include_directories(
    ${ZEPHYR_HAL_SILABS_MODULE_DIR}/simplicity_sdk/platform/radio/rail_lib/protocol/zwave)
endif()
