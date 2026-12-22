/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A Serial API controller and a light, each on a radio of its own.
 *
 * Device 0 is the controller; the test is its host, a program outside the simulation. Device 1
 * is a light that enters learn mode over and over, for the host to add and remove it.
 */

#include <bsim_args_runner.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/zwave/app.h>
#include <zephyr/zwave/serial_api.h>

/** Device number of the controller. */
#define DEV_CONTROLLER        0
/** Time for the host to open the port, whose name device 0 prints when it starts. */
#define HOST_DELAY            K_MSEC(100)
/** Time between two learn modes of the light: more than one lasts. */
#define LEARN_PERIOD          K_SECONDS(60)
/** Generic Device Class: Binary Switch (5046 clause 7.3.5). */
#define GENERIC_SWITCH_BINARY 0x10
/** What the controller says it is; the host checks it. */
#define MANUFACTURER_ID       0x1234
#define PRODUCT_TYPE_ID       0x5678
#define PRODUCT_ID            0x9ABC

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

static void light_switch(bool on)
{
	printk("light %s\n", on ? "on" : "off");
}

/** Be the light. */
static void light_run(void)
{
	static const struct zwave_app_info info = {
		.generic = GENERIC_SWITCH_BINARY,
		.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	};
	static const struct zwave_app_cb cb = {.switch_set = light_switch};

	__ASSERT_NO_MSG(zwave_app_init(radio, &info, &cb) == 0);
	__ASSERT_NO_MSG(settings_load() == 0);
	__ASSERT_NO_MSG(zwave_app_resume() == 0);

	while (true) {
		k_sleep(LEARN_PERIOD);
		/* It may still be busy with the last one. */
		(void)zwave_app_learn_mode(true);
	}
}

int main(void)
{
	static const struct zwave_serial_api_config config = {
		.radio = radio,
		.uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_serial_api)),
		.manufacturer_id = MANUFACTURER_ID,
		.product_type_id = PRODUCT_TYPE_ID,
		.product_id = PRODUCT_ID,
		.version = 1,
	};

	if (get_device_nbr() != DEV_CONTROLLER) {
		light_run();
	}
	k_sleep(HOST_DELAY);
	__ASSERT_NO_MSG(zwave_serial_api_start(&config) == 0);

	return 0;
}
