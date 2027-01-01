# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
include(../common/common.cmake)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_nwk)

zwave_bridge_sources()
target_sources(app PRIVATE src/main.c src/frames.c src/nwk.c src/nwk_common.c src/nwk_inclusion.c src/nwk_route.c src/nwk_explore.c)
target_include_directories(app PRIVATE ${ZEPHYR_ZWAVE_MODULE_DIR}/subsys/zwave/nwk)
