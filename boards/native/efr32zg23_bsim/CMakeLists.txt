# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

find_package(BabbleSim)

# The embedded side.
zephyr_library()
zephyr_library_sources(
  board.c
  bstests.c
  cpu_wait.c
  irq_handler.c
  nsi_if.c
  trace_hook.c
)

# The native simulator's runner side.
target_sources(native_simulator INTERFACE
  bsim_args_runner.c
  trace_hook.c
)

zephyr_include_directories(
  .
  ${NSI_DIR}/common/src/include
  # For the headers of tests and babblekit
  ${BSIM_COMPONENTS_PATH}/libUtilv1/src
  ${BSIM_COMPONENTS_PATH}/libPhyComv1/src
)
zephyr_library_include_directories(
  ${ZEPHYR_BASE}/kernel/include
  ${ZEPHYR_BASE}/arch/posix/include
)

set(libpath ${BSIM_OUT_PATH}/lib)
set_property(TARGET native_simulator APPEND PROPERTY RUNNER_LINK_LIBRARIES
  ${libpath}/libUtilv1.32.a
  ${libpath}/libPhyComv1.32.a
  ${libpath}/libSubGPhyComv1.32.a
  ${libpath}/libRandv2.32.a
)

include(${ZEPHYR_BASE}/boards/native/common/natsim_config.cmake)
