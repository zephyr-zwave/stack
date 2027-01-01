/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Plus v2 battery door sensor: a sleeping Notification Sensor whose door contact
 *	  is button sw0, and led0 is on while the door is open.
 */

#include <zephyr/app_version.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "node.h"

/** Generic Device Class: Notification Sensor (5046 clause 7.3.6.3). */
#define GENERIC_SENSOR_NOTIFICATION 0x07
/** Specific Device Class: Notification Sensor. */
#define SPECIFIC_NOTIFICATION       0x01
/** Icon: Notification Sensor (5037 registry). */
#define ICON_SENSOR_NOTIFICATION    0x0C00
/** No Manufacturer ID is assigned to this project. */
#define MANUFACTURER_ID_NONE        0xFFFF
/** Firmware ID; prj.conf puts it in the image, after the Manufacturer ID. */
#define FIRMWARE_ID                 0x0004

/** On while the door is open. */
static const struct gpio_dt_spec door_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static const struct zwave_app_info info = {
	.generic = GENERIC_SENSOR_NOTIFICATION,
	.specific = SPECIFIC_NOTIFICATION,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_SLEEPING_REPORTING,
	.installer_icon = ICON_SENSOR_NOTIFICATION,
	.user_icon = ICON_SENSOR_NOTIFICATION,
	.manufacturer_id = MANUFACTURER_ID_NONE,
	.product_type_id = 0x0001,
	.product_id = 0x0004,
	.firmware_id = FIRMWARE_ID,
	.fw_version = APP_VERSION_MAJOR,
	.fw_sub_version = APP_VERSION_MINOR,
	.hw_version = 1,
};

static const struct zwave_app_cb cb = {
	.event = node_event,
	.identify = node_identify,
};

/**
 * Open or close the door.
 * shortcut: a button stands in for the contact and each press changes the door; a product
 * reads its reed switch here, and at boot.
 */
static void turn(void)
{
	bool open = !zwave_app_door_get();

	gpio_pin_set_dt(&door_led, open);
	printk("door %s\n", open ? "open" : "closed");
	zwave_app_door_update(open);
}

/** Button work: the stack sends, so not from the input thread. */
static void turn_work_fn(struct k_work *work)
{
	turn();
}

static K_WORK_DEFINE(turn_work, turn_work_fn);

static void on_input(struct input_event *evt, void *user_data)
{
	if (evt->type == INPUT_EV_KEY && evt->code == INPUT_KEY_0 && evt->value) {
		k_work_submit(&turn_work);
	}
}

INPUT_CALLBACK_DEFINE(NULL, on_input, NULL);

#if defined(CONFIG_SHELL)
static int cmd_turn(const struct shell *sh, size_t argc, char **argv)
{
	turn();
	return 0;
}

static int cmd_wake(const struct shell *sh, size_t argc, char **argv)
{
	zwave_app_wake_up();
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(door_cmds,
			       SHELL_CMD_ARG(turn, NULL, "Open or close the door", cmd_turn, 1, 0),
			       SHELL_CMD_ARG(wake, NULL, "Send a Wake Up Notification", cmd_wake, 1,
					     0),
			       SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(door, &door_cmds, "Z-Wave door sensor", NULL);
#endif /* CONFIG_SHELL */

int main(void)
{
	int ret;

	gpio_pin_configure_dt(&door_led, GPIO_OUTPUT_INACTIVE);

	ret = node_start(&info, &cb);
	if (ret == 0) {
		battery_start();
	}

	return ret;
}
