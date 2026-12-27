# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
include(../common/common.cmake)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_mac)

zwave_bridge_sources()
target_sources(app PRIVATE src/main.c src/mpdu.c src/mac.c src/lr.c)
