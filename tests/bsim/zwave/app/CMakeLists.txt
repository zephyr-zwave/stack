# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
include(../common/common.cmake)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_app)

zwave_bridge_sources()
target_sources(app PRIVATE src/main.c src/harness.c)
if(CONFIG_ZWAVE_APP_DOOR_LOCK)
  target_sources(app PRIVATE src/door_lock.c src/s0.c)
elseif(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
  target_sources(app PRIVATE src/sensor.c)
else()
  target_sources(app PRIVATE src/app.c src/app_common.c src/app_inclusion.c src/app_s2.c src/app_transport_service.c src/app_firmware.c src/lr.c src/s2_crypto.c)
  # The firmware update tests catch the reboot.
  target_link_options(app PUBLIC -Wl,--wrap=sys_reboot)
endif()
# The Transport Service test sends through the internal zwave_cc_send().
target_include_directories(app PRIVATE ${ZEPHYR_ZWAVE_MODULE_DIR}/subsys/zwave/app)
target_link_libraries(app PRIVATE MCUBOOT_BOOTUTIL)
