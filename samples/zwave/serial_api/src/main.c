/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A Z-Wave controller for a host such as zwave-js, on the UART chosen as
 *	  zephyr,zwave-serial-api.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zwave/serial_api.h>

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

int main(void)
{
	/* A real product needs its own IDs, assigned by the Z-Wave Alliance. */
	static const struct zwave_serial_api_config config = {
		.radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio)),
		.uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_serial_api)),
		.version = 1,
	};
	int ret = zwave_serial_api_start(&config);

	if (ret != 0) {
		LOG_ERR("cannot start: %d", ret);
	}

	return ret;
}
