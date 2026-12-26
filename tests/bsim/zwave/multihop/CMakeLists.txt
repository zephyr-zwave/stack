# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_multihop)

target_sources(app PRIVATE src/multihop.c)
target_include_directories(app PRIVATE
  ${ZEPHYR_ZWAVE_MODULE_DIR}/subsys/zwave/nwk
  ${BSIM_COMPONENTS_PATH}/libUtilv1/src
  ${BSIM_COMPONENTS_PATH}/libPhyComv1/src
)
