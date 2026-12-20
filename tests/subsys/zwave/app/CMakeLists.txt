# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zwave_app)

target_sources(app PRIVATE src/app.c src/s2_crypto.c)
# The Transport Service test sends through the internal zwave_cc_send().
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../../../subsys/zwave/app)
