/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Plus v2 light: a Binary Switch driving led0, Identify on led1.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/app_version.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/zwave/app.h>

/** Generic Device Class: Binary Switch (5046 clause 7.3.5.9.1). */
#define GENERIC_SWITCH_BINARY      0x10
/** Specific Device Class: not used. */
#define SPECIFIC_NOT_USED          0x00
/** Icon: Generic On/Off Power Switch (5037 registry), for users. */
#define ICON_ON_OFF_SWITCH         0x0700
/** Icon: On/Off Power Switch as a plug-in device, for installers. */
#define ICON_ON_OFF_SWITCH_PLUGIN  0x0701
/** No Manufacturer ID is assigned to this project. */
#define MANUFACTURER_ID_NONE       0xFFFF
/** Firmware ID; prj.conf puts it in the image, after the Manufacturer ID. */
#define FIRMWARE_ID                0x0001

static const struct gpio_dt_spec light_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec identify_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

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

/** Names of @ref zwave_nwk_event values. */
static const char *const event_names[] = {
	[ZWAVE_NWK_EVT_INCLUDED] = "included",
	[ZWAVE_NWK_EVT_EXCLUDED] = "excluded",
	[ZWAVE_NWK_EVT_LEARN_TIMEOUT] = "learn mode timed out",
	[ZWAVE_NWK_EVT_ROUTES_CHANGED] = "return routes changed",
};

static void smart_start(struct k_work *work)
{
	int ret = zwave_app_smart_start();

	if (ret != 0) {
		printk("SmartStart failed: %d\n", ret);
	}
}

/** Enters SmartStart Learn Mode. */
static K_WORK_DEFINE(smart_start_work, smart_start);

static void on_event(enum zwave_nwk_event event)
{
	printk("%s: home %08x node %u\n", event_names[event], zwave_nwk_home_id(zwave_app_nwk()),
	       zwave_nwk_node_id(zwave_app_nwk()));
	/* Out of a network, the light asks for SmartStart inclusion again. */
	if (event == ZWAVE_NWK_EVT_EXCLUDED || event == ZWAVE_NWK_EVT_LEARN_TIMEOUT) {
		k_work_submit(&smart_start_work);
	}
}

static void on_switch(bool on)
{
	gpio_pin_set_dt(&light_led, on);
	printk("light %s\n", on ? "on" : "off");
}

static void on_identify(bool on)
{
	gpio_pin_set_dt(&identify_led, on);
}

static const struct zwave_app_cb cb = {
	.event = on_event,
	.switch_set = on_switch,
	.identify = on_identify,
};

/** Toggle the light locally. */
static void toggle(void)
{
	bool on = !zwave_app_switch_get();

	gpio_pin_set_dt(&light_led, on);
	zwave_app_switch_update(on);
	printk("light %s\n", on ? "on" : "off");
}

/** Button work: the stack sends, so not from the input thread. */
static void toggle_work_fn(struct k_work *work)
{
	toggle();
}

static void learn_work_fn(struct k_work *work)
{
	printk("learn mode: %d\n", zwave_app_learn_mode(true));
}

static K_WORK_DEFINE(toggle_work, toggle_work_fn);
static K_WORK_DEFINE(learn_work, learn_work_fn);

static void on_input(struct input_event *evt, void *user_data)
{
	if (evt->type != INPUT_EV_KEY || !evt->value) {
		return;
	}
	if (evt->code == INPUT_KEY_0) {
		k_work_submit(&toggle_work);
	} else if (evt->code == INPUT_KEY_1) {
		k_work_submit(&learn_work);
	}
}

INPUT_CALLBACK_DEFINE(NULL, on_input, NULL);

static int cmd_learn(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zwave_app_learn_mode(argc < 2 || strcmp(argv[1], "off") != 0);

	shell_print(sh, "learn mode: %d", ret);
	return ret;
}

static int cmd_toggle(const struct shell *sh, size_t argc, char **argv)
{
	toggle();
	return 0;
}

static int cmd_reset(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zwave_app_reset_locally();

	shell_print(sh, "reset: %d", ret);
	k_work_submit(&smart_start_work);
	return ret;
}

/** Print the DSK as 8 groups of 5 digits; the first group is the PIN. */
static void print_dsk(const struct shell *sh)
{
	uint8_t dsk[ZWAVE_DSK_LEN];
	char s[8 * 6];
	size_t n = 0;

	if (zwave_app_dsk(dsk) != 0) {
		return;
	}
	for (size_t i = 0; i < ZWAVE_DSK_LEN; i += 2) {
		n += snprintf(&s[n], sizeof(s) - n, "%s%05u", i ? "-" : "", sys_get_be16(&dsk[i]));
	}
	if (sh != NULL) {
		shell_print(sh, "DSK %s", s);
	} else {
		printk("DSK %s\n", s);
	}
}

static int cmd_dsk(const struct shell *sh, size_t argc, char **argv)
{
	print_dsk(sh);
	return 0;
}

static int cmd_qr(const struct shell *sh, size_t argc, char **argv)
{
	char qr[ZWAVE_QR_CODE_LEN + 1];
	int ret = zwave_app_qr_code(qr, sizeof(qr));

	if (ret < 0) {
		return ret;
	}
	if (sh != NULL) {
		shell_print(sh, "QR %s", qr);
	} else {
		printk("QR %s\n", qr);
	}
	return 0;
}

static int cmd_info(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "home %08x node %u light %s", zwave_nwk_home_id(zwave_app_nwk()),
		    zwave_nwk_node_id(zwave_app_nwk()), zwave_app_switch_get() ? "on" : "off");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(light_cmds,
	SHELL_CMD_ARG(learn, NULL, "Learn mode [on|off]", cmd_learn, 1, 1),
	SHELL_CMD_ARG(toggle, NULL, "Toggle the light", cmd_toggle, 1, 0),
	SHELL_CMD_ARG(reset, NULL, "Reset to factory default", cmd_reset, 1, 0),
	SHELL_CMD_ARG(info, NULL, "HomeID, NodeID and light state", cmd_info, 1, 0),
	SHELL_CMD_ARG(dsk, NULL, "DSK; its first 5 digits are the PIN", cmd_dsk, 1, 0),
	SHELL_CMD_ARG(qr, NULL, "SmartStart QR code string", cmd_qr, 1, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(light, &light_cmds, "Z-Wave light", NULL);

int main(void)
{
	int ret;

	gpio_pin_configure_dt(&light_led, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&identify_led, GPIO_OUTPUT_INACTIVE);

	ret = zwave_app_init(radio, &info, &cb);
	if (ret == 0) {
		ret = settings_load();
	}
	if (ret == 0) {
		ret = zwave_app_resume();
	}
	if (ret == 0 && !boot_is_img_confirmed()) {
		/* The updated firmware is back on the network: MCUboot shall keep it. */
		printk("new firmware confirmed: %d\n", boot_write_img_confirmed());
	}
	printk("Z-Wave light " APP_VERSION_STRING ": %d, home %08x node %u\n", ret,
	       zwave_nwk_home_id(zwave_app_nwk()), zwave_nwk_node_id(zwave_app_nwk()));
	print_dsk(NULL);
	cmd_qr(NULL, 0, NULL);
	if (ret == 0) {
		k_work_submit(&smart_start_work);
	}

	return 0;
}
