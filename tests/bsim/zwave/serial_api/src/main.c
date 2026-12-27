/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A Serial API controller and a light, each on a radio of its own.
 *
 * Device 0 is the controller; the test is its host, a program outside the simulation. Device 1
 * is a light that enters learn mode over and over, for the host to add and remove it. With
 * -smart_start it asks to be added by itself, and enters learn mode to leave only.
 */

#include <bs_cmd_line.h>
#include <bs_dynargs.h>
#include <bsim_args_runner.h>
#include <posix_native_task.h>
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
/** The same with SmartStart: less than S2 bootstrapping waits for a host that does not do it. */
#define LEARN_PERIOD_SMART    K_SECONDS(20)
/** Generic Device Class: Binary Switch (5046 clause 7.3.5). */
#define GENERIC_SWITCH_BINARY 0x10
/** What the controller says it is; the host checks it. */
#define MANUFACTURER_ID       0x1234
#define PRODUCT_TYPE_ID       0x5678
#define PRODUCT_ID            0x9ABC

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** Whether the light asks to be added. */
static bool smart_start;

/** Whether it sleeps, and wakes every second to listen. */
static bool sleeping;

/** Take the options of the command line. */
static void add_args(void)
{
	static bs_args_struct_t args[] = {
		{
			.is_switch = true,
			.option = "smart_start",
			.type = 'b',
			.dest = &smart_start,
			.descript = "The light joins by SmartStart",
		},
		{
			.is_switch = true,
			.option = "sleeping",
			.type = 'b',
			.dest = &sleeping,
			.descript = "The light sleeps",
		},
		ARG_TABLE_ENDMARKER,
	};

	bs_add_extra_dynargs(args);
}
NATIVE_TASK(add_args, PRE_BOOT_1, 100);

static void light_switch(bool on)
{
	printk("light %s\n", on ? "on" : "off");
}

/** Be the light. */
static void light_run(void)
{
	static struct zwave_app_info info = {
		.generic = GENERIC_SWITCH_BINARY,
		.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	};
	static const struct zwave_app_cb cb = {.switch_set = light_switch};

	if (sleeping) {
		info.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
		info.role_type = ZWAVE_PLUS_ROLE_END_NODE_LISTENING_SLEEPING;
	}

	__ASSERT_NO_MSG(zwave_app_init(radio, &info, &cb) == 0);
	__ASSERT_NO_MSG(settings_load() == 0);
	__ASSERT_NO_MSG(zwave_app_resume() == 0);

	if (smart_start) {
		static char qr[ZWAVE_QR_CODE_LEN + 1];

		__ASSERT_NO_MSG(zwave_app_qr_code(qr, sizeof(qr)) > 0);
		printk("QR code %s\n", qr);
		__ASSERT_NO_MSG(zwave_app_smart_start() == 0);
	}
	while (true) {
		/* It does not sleep in learn mode. */
		k_sleep(smart_start && !sleeping ? LEARN_PERIOD_SMART : LEARN_PERIOD);
		if (smart_start && zwave_nwk_node_id(zwave_app_nwk()) == ZWAVE_NODE_ID_UNINIT) {
			(void)zwave_app_smart_start();
			continue;
		}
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
