# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(link.c serial_api.c)
# For the format of an image
zephyr_library_link_libraries_ifdef(CONFIG_ZWAVE_SERIAL_API_FIRMWARE_UPDATE MCUBOOT_BOOTUTIL)
