# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
include(../common/common.cmake)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_mac)

zwave_bridge_sources()
target_sources(app PRIVATE src/main.c src/mpdu.c src/mac.c src/mac_common.c src/mac_cca.c src/mac_beam.c src/lr.c src/lr_common.c src/lr_beam.c src/lr_mpdu.c src/tc5011.c)
