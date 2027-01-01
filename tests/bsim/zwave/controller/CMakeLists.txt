# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
include(../common/common.cmake)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_controller)

zwave_test_sources()
target_sources(app PRIVATE src/controller.c src/negative.c)
target_include_directories(app PRIVATE ${ZEPHYR_ZWAVE_MODULE_DIR}/subsys/zwave/nwk)
target_include_directories(app PRIVATE
  ${BSIM_COMPONENTS_PATH}/libUtilv1/src
  ${BSIM_COMPONENTS_PATH}/libPhyComv1/src
)
