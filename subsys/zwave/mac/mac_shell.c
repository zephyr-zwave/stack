/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief zwave_mac shell command: one MAC on the radio chosen as zephyr,zwave-radio.
 */

#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/mac.h>

/** Characters per byte in a printed payload: a space and two hex digits. */
#define HEX_BYTE_CHARS 3

/** Hex digits of a HomeID. */
#define HOME_ID_BASE 16

/** The radio the MAC runs on. */
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** The MAC. */
static struct zwave_mac mac;

/** Whether @ref mac is initialized. */
static bool mac_ready;

/** Shell that started the MAC; received frames are printed there. */
static const struct shell *rx_shell;

/** Sequence number of the next frame, 0x1..0xF. */
static uint8_t next_seq = 1;

/** Highest sequence number before wrapping to 1. */
#define SEQ_MAX 0xF

/** Names of @ref zwave_radio_rate values, as typed and printed. */
static const char *const rate_names[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = "r1",
	[ZWAVE_RADIO_RATE_R2] = "r2",
	[ZWAVE_RADIO_RATE_R3] = "r3",
	[ZWAVE_RADIO_RATE_LR1] = "lr1",
};

/** Longest text about the fields of Long Range, with its end. */
#define LR_TEXT_MAX 24

/** Print an accepted frame on @ref rx_shell. */
static void print_frame(struct zwave_mac *m, const struct zwave_mac_frame *f, void *user_data)
{
	/* One print per frame: outside a command, each print redraws the prompt around it. */
	static char hex[ZWAVE_RADIO_MAX_FRAME_SIZE * HEX_BYTE_CHARS + 1];
	char lr[LR_TEXT_MAX] = "";
	size_t pos = 0;

	ARG_UNUSED(m);
	ARG_UNUSED(user_data);

	for (uint8_t i = 0; i < f->payload_len; i++) {
		pos += snprintk(&hex[pos], sizeof(hex) - pos, " %02x", f->payload[i]);
	}
	hex[pos] = '\0';
	if (f->rate == ZWAVE_RADIO_RATE_LR1) {
		snprintk(lr, sizeof(lr), " sent %d noise %d", f->tx_power_dbm, f->noise_dbm);
	}
	shell_print(rx_shell, "rx %08x %u->%u type %u seq %u%s%s ch%u %s %d dBm%s:%s", f->home_id,
		    f->src, f->dst, f->header_type, f->seq, f->ack_req ? " ack" : "",
		    f->low_power ? " lp" : "", f->channel, rate_names[f->rate], f->rssi_dbm, lr,
		    hex);
}

/** Initialize the MAC on first use. */
static int ensure_mac(const struct shell *sh)
{
	int ret = 0;

	if (!mac_ready) {
		ret = zwave_mac_init(&mac, radio, print_frame, NULL);
		mac_ready = ret == 0;
	}
	if (ret != 0) {
		shell_error(sh, "init failed: %d", ret);
	}

	return ret;
}

/** zwave_mac addr <homeid hex> <nodeid> */
static int cmd_addr(const struct shell *sh, size_t argc, char **argv)
{
	int ret = ensure_mac(sh);

	if (ret == 0) {
		ret = zwave_mac_set_address(&mac, strtoul(argv[1], NULL, HOME_ID_BASE),
					    (uint16_t)strtoul(argv[2], NULL, 0));
	}
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_mac region <name>, with the receiver off */
static int cmd_region(const struct shell *sh, size_t argc, char **argv)
{
	int ret = ensure_mac(sh);

	for (int i = 0; ret == 0 && i < ZWAVE_RADIO_REGION_COUNT; i++) {
		if (strcasecmp(argv[1], zwave_radio_region_names[i]) == 0) {
			return zwave_mac_set_region(&mac, i);
		}
	}
	shell_error(sh, "no such region");

	return -EINVAL;
}

/** zwave_mac promisc on|off */
static int cmd_promisc(const struct shell *sh, size_t argc, char **argv)
{
	int ret = ensure_mac(sh);

	if (ret == 0) {
		zwave_mac_set_promiscuous(&mac, strcmp(argv[1], "on") == 0);
	}

	return ret;
}

/** zwave_mac fl <ms>, with the receiver off */
static int cmd_fl(const struct shell *sh, size_t argc, char **argv)
{
	const uint16_t interval_ms = strtoul(argv[1], NULL, 0);
	int ret = ensure_mac(sh);

	if (ret == 0) {
		ret = zwave_mac_set_fl(&mac, interval_ms);
	}
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
		return ret;
	}
	zwave_mac_allow_sleep(&mac, interval_ms != 0);

	return 0;
}

/** zwave_mac start|stop */
static int cmd_start(const struct shell *sh, size_t argc, char **argv)
{
	int ret = ensure_mac(sh);

	if (ret == 0) {
		rx_shell = sh;
		ret = strcmp(argv[0], "start") == 0 ? zwave_mac_start(&mac) : zwave_mac_stop(&mac);
	}
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_mac send <dst> <channel> <rate> <hex payload> [ack] [lp] [beam] */
static int cmd_send(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_tx_info info;
	struct zwave_mac_tx tx = {
		.dst = (uint16_t)strtoul(argv[1], NULL, 0),
		.channel = (uint8_t)strtoul(argv[2], NULL, 0),
		.seq = next_seq,
		.payload = payload,
		.info = &info,
	};
	int rate = -1;
	int64_t start;
	int ret;

	for (int i = 0; i < ZWAVE_RADIO_RATE_COUNT; i++) {
		if (strcasecmp(argv[3], rate_names[i]) == 0) {
			rate = i;
		}
	}
	if (rate < 0) {
		shell_error(sh, "rate: r1, r2, r3 or lr1");
		return -EINVAL;
	}
	tx.rate = rate;
	tx.payload_len = hex2bin(argv[4], strlen(argv[4]), payload, sizeof(payload));
	for (size_t i = 5; i < argc; i++) {
		tx.ack_req |= strcmp(argv[i], "ack") == 0;
		tx.low_power |= strcmp(argv[i], "lp") == 0;
		if (strcmp(argv[i], "beam") == 0) {
			tx.wake_up_ms = ZWAVE_MAC_FL_1000MS;
		}
	}
	next_seq = next_seq == SEQ_MAX ? 1 : next_seq + 1;

	start = k_uptime_ticks();
	ret = zwave_mac_send(&mac, &tx);
	shell_print(sh, "send seq %u: %d after %u us", tx.seq, ret,
		    (uint32_t)k_ticks_to_us_near64(k_uptime_ticks() - start));

	if (ret == 0) {
		shell_print(sh, "ch%u, %d dBm; ACK ch%u, %d dBm", info.channel, info.power_dbm,
			    info.ack_channel, info.ack_rssi_dbm);
	}

	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	zwave_mac_cmds, SHELL_CMD_ARG(addr, NULL, "Set <homeid hex> <nodeid>", cmd_addr, 3, 0),
	SHELL_CMD_ARG(region, NULL, "Set the frequency plan, with the receiver off", cmd_region, 2,
		      0),
	SHELL_CMD_ARG(promisc, NULL, "Promiscuous on|off", cmd_promisc, 2, 0),
	SHELL_CMD_ARG(fl, NULL, "Sleep and check for beams every <ms>, or 0; receiver off", cmd_fl,
		      2, 0),
	SHELL_CMD_ARG(start, NULL, "Receiver on; prints accepted frames", cmd_start, 1, 0),
	SHELL_CMD_ARG(stop, NULL, "Radio off", cmd_start, 1, 0),
	SHELL_CMD_ARG(send, NULL,
		      "Send <dst> <channel> <r1|r2|r3|lr1> <hex payload> [ack] [lp] [beam]",
		      cmd_send, 5, 3),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(zwave_mac, &zwave_mac_cmds, "Z-Wave MAC", NULL);
