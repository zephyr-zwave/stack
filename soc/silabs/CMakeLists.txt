# SPDX-License-Identifier: Apache-2.0
# Zephyr builds this folder because soc.yml names the SoC here; the SoC itself is Zephyr's
# EFR32ZG23, so hand over to Zephyr's Silicon Labs SoC code.

add_subdirectory(${ZEPHYR_BASE}/soc/silabs ${CMAKE_CURRENT_BINARY_DIR}/silabs)
