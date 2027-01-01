/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The parts all Z-Wave node samples share.
 */

#include <string.h>
#include <zephyr/app_version.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>

#include "node.h"

static const struct gpio_dt_spec identify_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** How long to hold the button for a factory reset. */
#define RESET_HOLD K_SECONDS(5)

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

void node_event(enum zwave_nwk_event event)
{
	printk("%s: home %08x node %u\n", event_names[event], zwave_nwk_home_id(zwave_app_nwk()),
	       zwave_nwk_node_id(zwave_app_nwk()));
	/* Out of a network, the node asks for SmartStart inclusion again. */
	if (event == ZWAVE_NWK_EVT_EXCLUDED || event == ZWAVE_NWK_EVT_LEARN_TIMEOUT) {
		k_work_submit(&smart_start_work);
	}
}

void node_identify(bool on)
{
	gpio_pin_set_dt(&identify_led, on);
}

/** Button work: the stack sends, so not from the input thread. */
static void learn_work_fn(struct k_work *work)
{
	int ret = zwave_app_learn_mode(true);

	printk("learn mode: %d\n", ret);
	/* A sleeping node is also woken by hand (5046 clause 7.2.6.6). */
	if (IS_ENABLED(CONFIG_ZWAVE_APP_WAKE_UP)) {
		zwave_app_wake_up();
	}
}

static K_WORK_DEFINE(learn_work, learn_work_fn);

/** The button was held: tell the Lifeline, forget everything and start over. */
static void reset_work_fn(struct k_work *work)
{
	int ret = zwave_app_reset_locally();

	printk("factory reset: %d\n", ret);
	k_work_submit(&smart_start_work);
}

static K_WORK_DELAYABLE_DEFINE(reset_work, reset_work_fn);

/** A short press starts learn mode, a long one resets the node. */
static void on_input(struct input_event *evt, void *user_data)
{
	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_1) {
		return;
	}
	if (evt->value) {
		k_work_schedule(&reset_work, RESET_HOLD);
	} else if (k_work_delayable_is_pending(&reset_work) &&
		   k_work_cancel_delayable(&reset_work) == 0) {
		k_work_submit(&learn_work);
	}
}

INPUT_CALLBACK_DEFINE(NULL, on_input, NULL);

/** Print the DSK as 8 groups of 5 digits; the first group is the PIN. */
static void print_dsk(void)
{
	uint8_t dsk[ZWAVE_DSK_LEN];

	if (!IS_ENABLED(CONFIG_PRINTK) || zwave_app_dsk(dsk) != 0) {
		return;
	}
	printk("DSK ");
	for (size_t i = 0; i < ZWAVE_DSK_LEN; i += 2) {
		printk("%s%05u", i ? "-" : "", sys_get_be16(&dsk[i]));
	}
	printk("\n");
}

/** Print the SmartStart QR code string. */
static void print_qr(void)
{
	char qr[ZWAVE_QR_CODE_LEN + 1];

	if (IS_ENABLED(CONFIG_PRINTK) && zwave_app_qr_code(qr, sizeof(qr)) >= 0) {
		printk("QR %s\n", qr);
	}
}

#if defined(CONFIG_SHELL)
static int cmd_learn(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zwave_app_learn_mode(argc < 2 || strcmp(argv[1], "off") != 0);

	shell_print(sh, "learn mode: %d", ret);
	return ret;
}

static int cmd_reset(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zwave_app_reset_locally();

	shell_print(sh, "reset: %d", ret);
	k_work_submit(&smart_start_work);
	return ret;
}

static int cmd_dsk(const struct shell *sh, size_t argc, char **argv)
{
	print_dsk();
	return 0;
}

static int cmd_qr(const struct shell *sh, size_t argc, char **argv)
{
	print_qr();
	return 0;
}

static int cmd_info(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "home %08x node %u", zwave_nwk_home_id(zwave_app_nwk()),
		    zwave_nwk_node_id(zwave_app_nwk()));
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	zwave_cmds, SHELL_CMD_ARG(learn, NULL, "Learn mode [on|off]", cmd_learn, 1, 1),
	SHELL_CMD_ARG(reset, NULL, "Reset to factory default", cmd_reset, 1, 0),
	SHELL_CMD_ARG(info, NULL, "HomeID and NodeID", cmd_info, 1, 0),
	SHELL_CMD_ARG(dsk, NULL, "DSK; its first 5 digits are the PIN", cmd_dsk, 1, 0),
	SHELL_CMD_ARG(qr, NULL, "SmartStart QR code string", cmd_qr, 1, 0), SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(zwave, &zwave_cmds, "Z-Wave node", NULL);
#endif /* CONFIG_SHELL */

int node_start(const struct zwave_app_info *info, const struct zwave_app_cb *cb)
{
	int ret;

	gpio_pin_configure_dt(&identify_led, GPIO_OUTPUT_INACTIVE);

	ret = zwave_app_init(radio, info, cb);
	if (ret == 0) {
		ret = settings_load();
	}
	if (ret == 0) {
		ret = zwave_app_resume();
	}
	if (ret == 0 && !boot_is_img_confirmed()) {
		/* The updated firmware is back on the network: MCUboot shall keep it. */
		int err = boot_write_img_confirmed();

		printk("new firmware confirmed: %d\n", err);
	}
	printk("Z-Wave node " APP_VERSION_STRING ": %d, home %08x node %u\n", ret,
	       zwave_nwk_home_id(zwave_app_nwk()), zwave_nwk_node_id(zwave_app_nwk()));
	print_dsk();
	print_qr();
	if (ret == 0) {
		k_work_submit(&smart_start_work);
	}

	return ret;
}
