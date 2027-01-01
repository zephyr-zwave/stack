# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_ZWAVE_MAC mac)
add_subdirectory_ifdef(CONFIG_ZWAVE_NWK nwk)
add_subdirectory_ifdef(CONFIG_ZWAVE_APP app)
add_subdirectory_ifdef(CONFIG_ZWAVE_SERIAL_API serial_api)
