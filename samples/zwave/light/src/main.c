/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Plus v2 light: a Binary Switch driving led0, Identify on led1.
 */

#include <zephyr/app_version.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "node.h"

/** Generic Device Class: Binary Switch (5046 clause 7.3.5.9.1). */
#define GENERIC_SWITCH_BINARY     0x10
/** Specific Device Class: not used. */
#define SPECIFIC_NOT_USED         0x00
/** Icon: Generic On/Off Power Switch (5037 registry), for users. */
#define ICON_ON_OFF_SWITCH        0x0700
/** Icon: On/Off Power Switch as a plug-in device, for installers. */
#define ICON_ON_OFF_SWITCH_PLUGIN 0x0701
/** No Manufacturer ID is assigned to this project. */
#define MANUFACTURER_ID_NONE      0xFFFF
/** Firmware ID; prj.conf puts it in the image, after the Manufacturer ID. */
#define FIRMWARE_ID               0x0001

static const struct gpio_dt_spec light_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static const struct zwave_app_info info = {
	.generic = GENERIC_SWITCH_BINARY,
	.specific = SPECIFIC_NOT_USED,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	.installer_icon = ICON_ON_OFF_SWITCH_PLUGIN,
	.user_icon = ICON_ON_OFF_SWITCH,
	.manufacturer_id = MANUFACTURER_ID_NONE,
	.product_type_id = 0x0001,
	.product_id = 0x0001,
	.firmware_id = FIRMWARE_ID,
	.fw_version = APP_VERSION_MAJOR,
	.fw_sub_version = APP_VERSION_MINOR,
	.hw_version = 1,
};

static void on_switch(bool on)
{
	gpio_pin_set_dt(&light_led, on);
	printk("light %s\n", on ? "on" : "off");
}

static const struct zwave_app_cb cb = {
	.event = node_event,
	.switch_set = on_switch,
	.identify = node_identify,
};

/** Toggle the light locally. */
static void toggle(void)
{
	bool on = !zwave_app_switch_get();

	on_switch(on);
	zwave_app_switch_update(on);
}

/** Button work: the stack sends, so not from the input thread. */
static void toggle_work_fn(struct k_work *work)
{
	toggle();
}

static K_WORK_DEFINE(toggle_work, toggle_work_fn);

static void on_input(struct input_event *evt, void *user_data)
{
	if (evt->type == INPUT_EV_KEY && evt->code == INPUT_KEY_0 && evt->value) {
		k_work_submit(&toggle_work);
	}
}

INPUT_CALLBACK_DEFINE(NULL, on_input, NULL);

#if defined(CONFIG_SHELL)
static int cmd_toggle(const struct shell *sh, size_t argc, char **argv)
{
	toggle();
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(light_cmds,
			       SHELL_CMD_ARG(toggle, NULL, "Toggle the light", cmd_toggle, 1, 0),
			       SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(light, &light_cmds, "Z-Wave light", NULL);
#endif /* CONFIG_SHELL */

int main(void)
{
	gpio_pin_configure_dt(&light_led, GPIO_OUTPUT_INACTIVE);

	return node_start(&info, &cb);
}
