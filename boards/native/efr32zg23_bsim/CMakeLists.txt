# SPDX-License-Identifier: Apache-2.0

find_package(BabbleSim)

# Zephyr's BabbleSim glue, most of which does not depend on the simulated SoC.
set(NRF_BSIM ${ZEPHYR_BASE}/boards/native/nrf_bsim)

zephyr_library()
zephyr_library_sources(
  board.c
  irq_handler.c
  ${NRF_BSIM}/argparse.c
  ${NRF_BSIM}/cpu_wait.c
  ${NRF_BSIM}/nsi_if.c
  ${NRF_BSIM}/common/bstests_entry.c
  ${NRF_BSIM}/common/trace_hook.c
)
# In the runner context, the nRF glue finds its HW models' headers in runner/.
target_sources(native_simulator INTERFACE
  ${NRF_BSIM}/common/bsim_args_runner.c
  ${NRF_BSIM}/common/bsim_extra_cpu_if_stubs.c
  ${NRF_BSIM}/common/phy_sync_ctrl.c
  ${NRF_BSIM}/common/runner_hooks.c
  ${NRF_BSIM}/common/posix_arch_if.c
  ${NRF_BSIM}/common/trace_hook.c
)
target_compile_options(native_simulator INTERFACE
  -I${CMAKE_CURRENT_SOURCE_DIR}/runner
  -DNSI_PRIMARY_MCU_N=${CONFIG_NATIVE_SIMULATOR_PRIMARY_MCU_INDEX}
)

zephyr_include_directories(
  .
  ${NRF_BSIM}/common
  ${NSI_DIR}/common/src/include
)
zephyr_library_include_directories(
  ${BSIM_COMPONENTS_PATH}/libUtilv1/src
  ${BSIM_COMPONENTS_PATH}/libPhyComv1/src
  ${BSIM_COMPONENTS_PATH}/libRandv2/src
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

add_subdirectory(${ZEPHYR_BASE}/boards/native/common/extra_args
  ${CMAKE_CURRENT_BINARY_DIR}/extra_args)

include(${ZEPHYR_BASE}/boards/native/common/natsim_config.cmake)
