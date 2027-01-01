# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(
  app.c
  association.c
  indicator.c
  manufacturer_specific.c
  powerlevel.c
  transport_service.c
  version.c
  zwave_plus_info.c
)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_BATTERY battery.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR notification.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_WAKE_UP wake_up.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_BINARY_SWITCH binary_switch.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_DOOR_LOCK door_lock.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_FIRMWARE_UPDATE firmware_update.c)
zephyr_library_link_libraries_ifdef(CONFIG_ZWAVE_APP_FIRMWARE_UPDATE MCUBOOT_BOOTUTIL)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_SETTINGS storage.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_S0 security0.c)
zephyr_library_sources_ifdef(CONFIG_ZWAVE_APP_S2 s2_crypto.c security2.c smart_start.c)

zephyr_linker_sources(SECTIONS iterables.ld)
zephyr_iterable_section(NAME zwave_cc KVMA RAM_REGION GROUP RODATA_REGION)
