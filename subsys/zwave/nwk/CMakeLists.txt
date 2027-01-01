# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(frames.c lr.c nwk.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_NWK_CONTROLLER controller.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_NWK_TEST_LINK_CUT link_cut.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_NWK_SHELL nwk_shell.c)
