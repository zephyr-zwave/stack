/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief zwave_nwk shell command: one end node on the radio chosen as zephyr,zwave-radio.
 */

#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/nwk.h>

/** Characters per byte in a printed frame: a space and two hex digits. */
#define HEX_BYTE_CHARS 3

/** Generic Device Class advertised: Binary Switch. */
#define GENERIC_BINARY_SWITCH 0x10
/** Specific Device Class advertised: Power Switch. */
#define SPECIFIC_POWER_SWITCH 0x01

/** The radio the node runs on. */
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** Command Classes advertised: Z-Wave Plus Info, Binary Switch, Version. */
static const uint8_t ccs[] = {0x5e, 0x25, 0x86};

/** What the node advertises. */
static const struct zwave_nwk_node_info info = {
	.generic = GENERIC_BINARY_SWITCH,
	.specific = SPECIFIC_POWER_SWITCH,
	.cmd_classes = ccs,
	.cmd_classes_len = sizeof(ccs),
};

/** The node. */
static struct zwave_nwk nwk;

/** Whether @ref nwk is started. */
static bool started;

/** Shell that started the node; events and frames are printed there. */
static const struct shell *out;

/** Names of @ref zwave_nwk_event values. */
static const char *const event_names[] = {
	[ZWAVE_NWK_EVT_INCLUDED] = "included",
	[ZWAVE_NWK_EVT_EXCLUDED] = "excluded",
	[ZWAVE_NWK_EVT_LEARN_TIMEOUT] = "learn mode timed out",
	[ZWAVE_NWK_EVT_ROUTES_CHANGED] = "return routes changed",
};

/** Print a received application frame. */
static void on_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	static char hex[ZWAVE_RADIO_MAX_FRAME_SIZE * HEX_BYTE_CHARS + 1];
	size_t pos = 0;

	ARG_UNUSED(n);

	for (uint8_t i = 0; i < rx->len; i++) {
		pos += snprintk(&hex[pos], sizeof(hex) - pos, " %02x", rx->data[i]);
	}
	hex[pos] = '\0';
	shell_print(out, "app from %u%s %d dBm:%s", rx->src, rx->group ? " (group)" : "",
		    rx->rssi_dbm, hex);
}

/** Print a network event. */
static void on_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	shell_print(out, "%s: home %08x node %u", event_names[event], zwave_nwk_home_id(n),
		    zwave_nwk_node_id(n));
}

/** The application callbacks. */
static const struct zwave_nwk_cb cb = {.rx = on_rx, .event = on_event};

/** zwave_nwk start */
static int cmd_start(const struct shell *sh, size_t argc, char **argv)
{
	int ret = 0;

	out = sh;
	if (!started) {
		ret = zwave_nwk_init(&nwk, radio, &info, &cb);
		if (ret == 0) {
			ret = zwave_nwk_start(&nwk, 0, 0);
		}
		started = ret == 0;
	}
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
		return ret;
	}
	shell_print(sh, "home %08x node %u", zwave_nwk_home_id(&nwk), zwave_nwk_node_id(&nwk));

	return 0;
}

/** zwave_nwk learn on|off */
static int cmd_learn(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zwave_nwk_learn_mode(&nwk, strcmp(argv[1], "on") == 0);

	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_nwk info */
static int cmd_info(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "home %08x node %u", zwave_nwk_home_id(&nwk), zwave_nwk_node_id(&nwk));
	for (int dst = 1; dst <= ZWAVE_NODE_ID_MAX; dst++) {
		for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTES; i++) {
			const struct zwave_nwk_route *r = zwave_nwk_return_route(&nwk, dst, i);

			if (r != NULL) {
				shell_print(sh, "route %d to %d: %u hops %u %u %u %u", i, dst,
					    r->hops, r->repeaters[0], r->repeaters[1],
					    r->repeaters[2], r->repeaters[3]);
			}
		}
	}

	return 0;
}

/** zwave_nwk send <dst> <hex DLPDU> */
static int cmd_send(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t data[ZWAVE_RADIO_MAX_FRAME_SIZE];
	size_t len = hex2bin(argv[2], strlen(argv[2]), data, sizeof(data));
	int ret = zwave_nwk_send(&nwk, (uint8_t)strtoul(argv[1], NULL, 0), data, len);

	shell_print(sh, "send: %d", ret);

	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	zwave_nwk_cmds,
	SHELL_CMD_ARG(start, NULL, "Start as a node in no network", cmd_start, 1, 0),
	SHELL_CMD_ARG(learn, NULL, "Learn mode on|off", cmd_learn, 2, 0),
	SHELL_CMD_ARG(info, NULL, "HomeID, NodeID and return routes", cmd_info, 1, 0),
	SHELL_CMD_ARG(send, NULL, "Send <dst> <hex DLPDU>", cmd_send, 3, 0), SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(zwave_nwk, &zwave_nwk_cmds, "Z-Wave end node", NULL);
