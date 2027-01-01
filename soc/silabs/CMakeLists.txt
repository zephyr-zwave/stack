# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
# Zephyr builds this folder because soc.yml names the series here; the rest of the SoC is
# Zephyr's Silicon Labs Series 2 code, so hand over to it.

add_subdirectory(${ZEPHYR_BASE}/soc/silabs ${CMAKE_CURRENT_BINARY_DIR}/silabs)
