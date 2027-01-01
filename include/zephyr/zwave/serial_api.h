/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Serial API: a Z-Wave controller that a host drives over a UART.
 */

#ifndef ZEPHYR_INCLUDE_ZWAVE_SERIAL_API_H_
#define ZEPHYR_INCLUDE_ZWAVE_SERIAL_API_H_

#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup zwave_serial_api Z-Wave Serial API
 * @ingroup zwave_ctl
 * @brief The module side of the Z-Wave Host API Specification (5023), controller role.
 * @{
 */

/** What the module is, and what it runs on. */
struct zwave_serial_api_config {
	/** The radio. */
	const struct device *radio;
	/** The UART to the host; nothing else may use it. */
	const struct device *uart;
	/** Manufacturer ID, assigned by the Z-Wave Alliance. */
	uint16_t manufacturer_id;
	/** Product Type ID, of the manufacturer's choice. */
	uint16_t product_type_id;
	/** Product ID, of the manufacturer's choice. */
	uint16_t product_id;
	/** Version of the application. */
	uint8_t version;
	/** Revision of the application. */
	uint8_t revision;
};

/**
 * @brief Load or form the network, start the radio and serve the host.
 *
 * Call once.
 *
 * @param config What to run on; must stay valid.
 * @retval 0 Done; the host was told so.
 * @retval -ENODEV The UART is not ready.
 * @return Another error of the UART, of zwave_ctl_init() or of zwave_ctl_start().
 */
int zwave_serial_api_start(const struct zwave_serial_api_config *config);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ZWAVE_SERIAL_API_H_ */
