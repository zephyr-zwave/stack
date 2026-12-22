/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Plus v2 battery door lock: a frequently listening Door Lock whose bolt is led0.
 */

#include <zephyr/app_version.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "node.h"

/** Generic Device Class: Entry Control (5046 clause 7.3.5.1). */
#define GENERIC_ENTRY_CONTROL      0x40
/** Specific Device Class: Door Lock. */
#define SPECIFIC_DOOR_LOCK         0x01
/** Icon: Door Lock Keypad (5037 registry). */
#define ICON_DOOR_LOCK_KEYPAD      0x0300
/** No Manufacturer ID is assigned to this project. */
#define MANUFACTURER_ID_NONE       0xFFFF
/** Firmware ID; prj.conf puts it in the image, after the Manufacturer ID. */
#define FIRMWARE_ID                0x0003

/** On while the door is locked. */
static const struct gpio_dt_spec bolt_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static const struct zwave_app_info info = {
	.generic = GENERIC_ENTRY_CONTROL,
	.specific = SPECIFIC_DOOR_LOCK,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_LISTENING_SLEEPING,
	.fl_interval_ms = ZWAVE_MAC_FL_1000MS,
	.installer_icon = ICON_DOOR_LOCK_KEYPAD,
	.user_icon = ICON_DOOR_LOCK_KEYPAD,
	.manufacturer_id = MANUFACTURER_ID_NONE,
	.product_type_id = 0x0001,
	.product_id = 0x0003,
	.firmware_id = FIRMWARE_ID,
	.fw_version = APP_VERSION_MAJOR,
	.fw_sub_version = APP_VERSION_MINOR,
	.hw_version = 1,
};

static void on_lock(bool locked)
{
	gpio_pin_set_dt(&bolt_led, locked);
	printk("door %s\n", locked ? "locked" : "unlocked");
}

static const struct zwave_app_cb cb = {
	.event = node_event,
	.lock_set = on_lock,
	.identify = node_identify,
};

/** Turn the lock by hand. */
static void turn(void)
{
	bool locked = !zwave_app_lock_get();

	on_lock(locked);
	zwave_app_lock_update(locked);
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

SHELL_STATIC_SUBCMD_SET_CREATE(lock_cmds,
	SHELL_CMD_ARG(turn, NULL, "Lock or unlock by hand", cmd_turn, 1, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(lock, &lock_cmds, "Z-Wave door lock", NULL);
#endif /* CONFIG_SHELL */

int main(void)
{
	int ret;

	gpio_pin_configure_dt(&bolt_led, zwave_app_lock_get() ? GPIO_OUTPUT_ACTIVE
							      : GPIO_OUTPUT_INACTIVE);

	ret = node_start(&info, &cb);
	if (ret == 0) {
		battery_start();
	}

	return ret;
}
