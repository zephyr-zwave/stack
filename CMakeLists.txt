# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(include)
zephyr_syscall_include_directories(include)

add_subdirectory_ifdef(CONFIG_ZWAVE_RADIO drivers/zwave)
add_subdirectory_ifdef(CONFIG_ZWAVE subsys/zwave)
