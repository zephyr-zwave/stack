# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(mac.c mpdu.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_MAC_SHELL mac_shell.c)
