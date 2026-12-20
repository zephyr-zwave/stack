# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(zwave_radio_common.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_RADIO_SIM zwave_radio_sim.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_RADIO_SHELL zwave_radio_shell.c)
