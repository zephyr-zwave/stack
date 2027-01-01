# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

board_runner_args(jlink "--device=EFR32ZG23BxxxF512")
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)

board_runner_args(silabs_commander "--device=ZGM230SB27HGN")
include(${ZEPHYR_BASE}/boards/common/silabs_commander.board.cmake)
