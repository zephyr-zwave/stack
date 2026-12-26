/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief zwave_radio shell command, on the radio chosen as zephyr,zwave-radio.
 */

#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

/** The radio the commands act on. */
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** Characters per byte in a printed frame: a space and two hex digits. */
#define HEX_BYTE_CHARS 3

/** Shell that turned the receiver on; received frames are printed there. */
static const struct shell *rx_shell;

/** Names of @ref zwave_radio_region values, as typed. */
static const char *const region_names[ZWAVE_RADIO_REGION_COUNT] = {
	[ZWAVE_RADIO_REGION_ANZ] = "anz", [ZWAVE_RADIO_REGION_CN] = "cn",
	[ZWAVE_RADIO_REGION_EU] = "eu",   [ZWAVE_RADIO_REGION_HK] = "hk",
	[ZWAVE_RADIO_REGION_IL] = "il",   [ZWAVE_RADIO_REGION_IN] = "in",
	[ZWAVE_RADIO_REGION_JP] = "jp",   [ZWAVE_RADIO_REGION_KR] = "kr",
	[ZWAVE_RADIO_REGION_RU] = "ru",   [ZWAVE_RADIO_REGION_US] = "us",
};

/** Names of @ref zwave_radio_rate values, as typed and printed. */
static const char *const rate_names[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = "r1",
	[ZWAVE_RADIO_RATE_R2] = "r2",
	[ZWAVE_RADIO_RATE_R3] = "r3",
};

/** Names of @ref zwave_radio_stream values, as typed. */
static const char *const stream_names[ZWAVE_RADIO_STREAM_COUNT] = {
	[ZWAVE_RADIO_STREAM_CARRIER] = "carrier",
	[ZWAVE_RADIO_STREAM_10] = "10",
	[ZWAVE_RADIO_STREAM_1000] = "1000",
};

/** Frames received since the last count command. */
static atomic_t rx_count;

/**
 * @brief Find @p name in @p names.
 *
 * @param names Table of names.
 * @param count Entries in @p names.
 * @param name Name to find, any case.
 * @return Its index, or -1.
 */
static int find_name(const char *const *names, size_t count, const char *name)
{
	for (size_t i = 0; i < count; i++) {
		if (strcasecmp(names[i], name) == 0) {
			return (int)i;
		}
	}

	return -1;
}

/** Only count a received frame. */
static void count_frame(const struct device *dev, const struct zwave_radio_rx_frame *frame,
			void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(frame);
	ARG_UNUSED(user_data);

	atomic_inc(&rx_count);
}

/** Count a received frame and print it on @ref rx_shell. */
static void print_frame(const struct device *dev, const struct zwave_radio_rx_frame *frame,
			void *user_data)
{
	/* One print per frame: outside a command, each print redraws the prompt around it. */
	static char hex[ZWAVE_RADIO_MAX_FRAME_SIZE * HEX_BYTE_CHARS + 1];
	size_t pos = 0;

	count_frame(dev, frame, user_data);

	for (uint8_t i = 0; i < frame->len; i++) {
		pos += snprintk(&hex[pos], sizeof(hex) - pos, " %02x", frame->psdu[i]);
	}
	hex[pos] = '\0';
	shell_print(rx_shell, "rx ch%u %s %d dBm %u:%s", frame->channel, rate_names[frame->rate],
		    frame->rssi_dbm, frame->len, hex);
}

/** zwave_radio region <name> */
static int cmd_region(const struct shell *sh, size_t argc, char **argv)
{
	int region = find_name(region_names, ARRAY_SIZE(region_names), argv[1]);
	int ret;

	if (region < 0) {
		shell_error(sh, "unknown region %s", argv[1]);
		return -EINVAL;
	}
	ret = zwave_radio_set_region(radio, region);
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_radio power <dBm> */
static int cmd_power(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zwave_radio_set_tx_power(radio, (int8_t)strtol(argv[1], NULL, 0));

	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_radio rx on|quiet|off */
static int cmd_rx(const struct shell *sh, size_t argc, char **argv)
{
	int ret;

	if (strcmp(argv[1], "on") == 0) {
		rx_shell = sh;
		ret = zwave_radio_start(radio, print_frame, NULL);
	} else if (strcmp(argv[1], "quiet") == 0) {
		ret = zwave_radio_start(radio, count_frame, NULL);
	} else if (strcmp(argv[1], "off") == 0) {
		ret = zwave_radio_stop(radio);
	} else {
		shell_error(sh, "on, quiet or off");
		return -EINVAL;
	}
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_radio count */
static int cmd_count(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "%ld frames", (long)atomic_clear(&rx_count));

	return 0;
}

/** zwave_radio stream <channel> <rate> <carrier|10|1000> */
static int cmd_stream(const struct shell *sh, size_t argc, char **argv)
{
	int rate = find_name(rate_names, ARRAY_SIZE(rate_names), argv[2]);
	int stream = find_name(stream_names, ARRAY_SIZE(stream_names), argv[3]);
	int ret;

	if (rate < 0 || stream < 0) {
		shell_error(sh, "usage: stream <channel> <r1|r2|r3> <carrier|10|1000>");
		return -EINVAL;
	}
	ret = zwave_radio_tx_stream(radio, (uint8_t)strtoul(argv[1], NULL, 0), rate, stream);
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

/** zwave_radio tx <channel> <rate> <hex> [cca] */
static int cmd_tx(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int rate = find_name(rate_names, ARRAY_SIZE(rate_names), argv[2]);
	size_t len = hex2bin(argv[3], strlen(argv[3]), psdu, sizeof(psdu));
	uint32_t flags = (argc > 4 && strcmp(argv[4], "cca") == 0) ? ZWAVE_RADIO_TX_CCA : 0;
	int ret;

	if (rate < 0 || len == 0) {
		shell_error(sh, "usage: tx <channel> <r1|r2|r3> <hex> [cca]");
		return -EINVAL;
	}
	ret = zwave_radio_tx(radio, (uint8_t)strtoul(argv[1], NULL, 0), rate, psdu, len, flags);
	if (ret != 0) {
		shell_error(sh, "failed: %d", ret);
	}

	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	zwave_radio_cmds,
	SHELL_CMD_ARG(region, NULL, "Frequency plan: anz cn eu hk il in jp kr ru us", cmd_region, 2,
		      0),
	SHELL_CMD_ARG(power, NULL, "Transmit power <dBm>", cmd_power, 2, 0),
	SHELL_CMD_ARG(rx, NULL,
		      "Receiver on|quiet|off; on prints each frame. off also ends a stream", cmd_rx,
		      2, 0),
	SHELL_CMD_ARG(count, NULL, "Frames received since the last time", cmd_count, 1, 0),
	SHELL_CMD_ARG(stream, NULL,
		      "Transmit without a pause <channel> <r1|r2|r3> <carrier|10|1000>, in a "
		      "shielded or cabled setup only",
		      cmd_stream, 4, 0),
	SHELL_CMD_ARG(tx, NULL, "Transmit <channel> <r1|r2|r3> <hex psdu> [cca]", cmd_tx, 4, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(zwave_radio, &zwave_radio_cmds, "Z-Wave radio", NULL);
