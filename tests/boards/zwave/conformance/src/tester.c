/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The radio of a conformance tester: sends what the host says, and tells it what is heard.
 *
 * It acknowledges for any set of nodes by itself, as an ACK is due sooner than a host can answer,
 * so that one board plays the controller and all other nodes of a network. Commands and events are
 * lines on the console; see @ref commands and @ref print_event.
 */

#include <stdlib.h>
#include <string.h>
#include <zephyr/console/console.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

/** NodeIDs that fit in the set of nodes. */
#define NODES          256
/** Events that wait for the console. */
#define EVENTS         24
/** Most words in a command. */
#define MAX_ARGS       6
/** Stack of the thread that prints. */
#define PRINT_STACK    1536
/** Its priority: below the radio's thread, which must not wait for the console. */
#define PRINT_PRIORITY 10

/** MPDU offsets (G.9959 Figures 8-5 and 8-6). */
#define MHR_HOME_ID     0
#define MHR_SRC         4
#define MHR_FC1         5
#define MHR_FC2         6
#define MHR_LENGTH      7
/** Destination in channel configurations 1 and 2; the sequence number in 3. */
#define MHR_DST         8
#define MHR_SEQ_CH3     8
#define MHR_DST_CH3     9
/** An ACK's size without FCS. */
#define ACK_LEN         9
#define ACK_LEN_CH3     10
/** Header types (G.9959 Table 8-4). */
#define HDR_MASK        GENMASK(3, 0)
#define HDR_SINGLECAST  1
#define HDR_ACK         3
#define HDR_ROUTED      8
/** ACK request. */
#define FC1_ACK_REQ     BIT(6)
#define FC1_ACK_REQ_CH3 BIT(7)

/** What happened on the air. */
struct event {
	/** 'r' for received, 'a' for an ACK sent. */
	char type;
	uint8_t channel;
	uint8_t rate;
	int8_t rssi;
	uint8_t len;
	/** When it was over, in µs. */
	uint32_t time_us;
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
};

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

K_MSGQ_DEFINE(events, sizeof(struct event), EVENTS, 4);

/** Nodes that acknowledge, and their network; 0 for every one. */
static bool acks[NODES];
static uint32_t ack_home;
/** Channel configuration 3. */
static bool ch3;
/** Events lost as the console was too slow. */
static atomic_t lost;

/** Now, in µs. */
static uint32_t now_us(void)
{
	return (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
}

/** Queue an event for the console. */
static void tell(char type, uint8_t channel, uint8_t rate, int8_t rssi, const uint8_t *psdu,
		 uint8_t len)
{
	static struct event e;

	e.type = type;
	e.channel = channel;
	e.rate = rate;
	e.rssi = rssi;
	e.len = len;
	e.time_us = now_us();
	memcpy(e.psdu, psdu, len);
	if (k_msgq_put(&events, &e, K_NO_WAIT) != 0) {
		atomic_inc(&lost);
	}
}

/** Acknowledge a frame if it is for one of the nodes played, and tell the host of it. */
static void received(const struct device *dev, const struct zwave_radio_rx_frame *f,
		     void *user_data)
{
	const uint8_t dst = f->psdu[ch3 ? MHR_DST_CH3 : MHR_DST];
	const uint8_t type = f->psdu[MHR_FC1] & HDR_MASK;
	uint8_t ack[ACK_LEN_CH3];
	bool wanted = false;

	ARG_UNUSED(user_data);

	if (f->len > MHR_DST_CH3) {
		wanted = (type == HDR_SINGLECAST || (ch3 && type == HDR_ROUTED)) && acks[dst] &&
			 (f->psdu[MHR_FC1] & (ch3 ? FC1_ACK_REQ_CH3 : FC1_ACK_REQ)) != 0 &&
			 (ack_home == 0 || ack_home == sys_get_be32(&f->psdu[MHR_HOME_ID]));
	}
	tell('r', f->channel, f->rate, f->rssi_dbm, f->psdu, f->len);
	if (!wanted) {
		return;
	}

	memcpy(ack, f->psdu, MHR_SRC);
	ack[MHR_SRC] = dst;
	ack[MHR_FC1] = HDR_ACK;
	ack[MHR_FC2] = ch3 ? 0 : f->psdu[MHR_FC2] & HDR_MASK;
	if (ch3) {
		ack[MHR_LENGTH] = ACK_LEN_CH3 + ZWAVE_RADIO_FCS_SIZE_R3;
		ack[MHR_SEQ_CH3] = f->psdu[MHR_SEQ_CH3];
		ack[MHR_DST_CH3] = f->psdu[MHR_SRC];
	} else {
		ack[MHR_LENGTH] =
			ACK_LEN + (f->rate == ZWAVE_RADIO_RATE_R3 ? ZWAVE_RADIO_FCS_SIZE_R3
								  : ZWAVE_RADIO_FCS_SIZE_R1_R2);
		ack[MHR_DST] = f->psdu[MHR_SRC];
	}
	if (zwave_radio_tx(dev, f->channel, f->rate, ack, ch3 ? ACK_LEN_CH3 : ACK_LEN, 0) == 0) {
		tell('a', f->channel, f->rate, 0, ack, ch3 ? ACK_LEN_CH3 : ACK_LEN);
	}
}

/** Print events: type, end in µs, channel, rate, RSSI, bytes. */
static void print_event(void *p1, void *p2, void *p3)
{
	static struct event e;
	static char hex[2 * ZWAVE_RADIO_MAX_FRAME_SIZE + 1];

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		(void)k_msgq_get(&events, &e, K_FOREVER);
		(void)bin2hex(e.psdu, e.len, hex, sizeof(hex));
		printk("%c %u %u %u %d %s\n", e.type, e.time_us, e.channel, e.rate, e.rssi, hex);
		if (atomic_get(&lost) != 0) {
			printk("lost %ld\n", (long)atomic_clear(&lost));
		}
	}
}
K_THREAD_DEFINE(printer, PRINT_STACK, print_event, NULL, NULL, NULL, PRINT_PRIORITY, 0, 0);

/** region <number>: change the frequency plan. */
static int cmd_region(char **arg, int count)
{
	const enum zwave_radio_region region = strtoul(arg[1], NULL, 0);
	int ret;

	ARG_UNUSED(count);

	(void)zwave_radio_stop(radio);
	ret = zwave_radio_set_region(radio, region);
	ch3 = zwave_radio_region_channel(region, ZWAVE_RADIO_MAX_CHANNELS - 1) != NULL &&
	      zwave_radio_region_channel(region, ZWAVE_RADIO_MAX_CHANNELS - 1)->rates ==
		      BIT(ZWAVE_RADIO_RATE_R3);

	return ret != 0 ? ret : zwave_radio_start(radio, received, NULL);
}

/** power <dBm> */
static int cmd_power(char **arg, int count)
{
	ARG_UNUSED(count);

	return zwave_radio_set_tx_power(radio, (int8_t)strtol(arg[1], NULL, 0));
}

/** nodes <HomeID, 0 for any> <hex: a byte for each node that acknowledges, or - for none> */
static int cmd_nodes(char **arg, int count)
{
	uint8_t ids[32];
	const size_t len = hex2bin(arg[2], strlen(arg[2]), ids, sizeof(ids));

	ARG_UNUSED(count);

	memset(acks, 0, sizeof(acks));
	ack_home = strtoul(arg[1], NULL, 16);
	for (size_t i = 0; i < len; i++) {
		acks[ids[i]] = true;
	}

	return 0;
}

/** The start of a long frame: a line of Zephyr's console takes no more than 255 characters. */
static uint8_t psdu[2 * ZWAVE_RADIO_MAX_FRAME_SIZE];
static size_t part_len;

/** part <hex>: the start of the frame of the next command. */
static int cmd_part(char **arg, int count)
{
	ARG_UNUSED(count);

	part_len = hex2bin(arg[1], strlen(arg[1]), psdu, ZWAVE_RADIO_MAX_FRAME_SIZE);

	return 0;
}

/** tx|raw|cca <channel> <rate> <hex>: send, without FCS, as it is, or without FCS after a CCA. */
static int cmd_tx(char **arg, int count)
{
	const uint8_t channel = strtoul(arg[1], NULL, 0);
	const enum zwave_radio_rate rate = strtoul(arg[2], NULL, 0);
	const size_t len = part_len + hex2bin(arg[3], strlen(arg[3]), &psdu[part_len],
					      ZWAVE_RADIO_MAX_FRAME_SIZE);

	ARG_UNUSED(count);

	part_len = 0;
	if (len > UINT8_MAX) {
		return -EINVAL;
	}
	if (arg[0][0] == 'r') {
		return zwave_radio_tx_raw(radio, channel, rate, psdu, len);
	}

	return zwave_radio_tx(radio, channel, rate, psdu, len,
			      arg[0][0] == 'c' ? ZWAVE_RADIO_TX_CCA : 0);
}

/** beam <channel> <NodeID> <HomeID hash> <ms> */
static int cmd_beam(char **arg, int count)
{
	const struct zwave_radio_beam beam = {
		.node_id = strtoul(arg[2], NULL, 0),
		.home_id_hash = strtoul(arg[3], NULL, 0),
	};

	ARG_UNUSED(count);

	return zwave_radio_tx_beam(radio, strtoul(arg[1], NULL, 0), &beam,
				   strtoul(arg[4], NULL, 0));
}

/** Report a stretch of beam: "beam <NodeID> <HomeID hash> <start> <end>", times in µs. */
static void report_beam(const struct zwave_radio_beam *beam, uint32_t start_us, uint32_t end_us)
{
	printk("beam %u %u %u %u\n", beam->node_id, beam->home_id_hash, start_us, end_us);
}

/** hear <NodeID> <ms>: with the receiver off, check for beams to a node and report them. */
static int cmd_hear(char **arg, int count)
{
	const uint16_t node_id = strtoul(arg[1], NULL, 0);
	const k_timepoint_t end = sys_timepoint_calc(K_MSEC(strtoul(arg[2], NULL, 0)));
	struct zwave_radio_beam beam, heard;
	uint32_t start_us = 0, end_us = 0;
	bool on = false;

	ARG_UNUSED(count);

	(void)zwave_radio_stop(radio);
	while (!sys_timepoint_expired(end)) {
		if (zwave_radio_receive_beam(radio, node_id, &heard) == 0) {
			start_us = on ? start_us : now_us();
			end_us = now_us();
			beam = heard;
			on = true;
		} else if (on) {
			report_beam(&beam, start_us, end_us);
			on = false;
		}
	}
	if (on) {
		report_beam(&beam, start_us, end_us);
	}

	return zwave_radio_start(radio, received, NULL);
}

/** noise <channel> <rate> <ms>: a carrier, during which nothing is received. */
static int cmd_noise(char **arg, int count)
{
	int ret;

	ARG_UNUSED(count);

	(void)zwave_radio_stop(radio);
	ret = zwave_radio_tx_stream(radio, strtoul(arg[1], NULL, 0), strtoul(arg[2], NULL, 0),
				    ZWAVE_RADIO_STREAM_CARRIER);
	k_msleep(strtoul(arg[3], NULL, 0));
	(void)zwave_radio_stop(radio);

	return ret != 0 ? ret : zwave_radio_start(radio, received, NULL);
}

/** The commands, and how many words each has. */
static const struct {
	const char *name;
	int (*run)(char **arg, int count);
	int count;
} commands[] = {
	{"region", cmd_region, 2}, {"power", cmd_power, 2}, {"nodes", cmd_nodes, 3},
	{"tx", cmd_tx, 4},         {"cca", cmd_tx, 4},      {"raw", cmd_tx, 4},
	{"beam", cmd_beam, 5},     {"noise", cmd_noise, 4}, {"part", cmd_part, 2},
	{"hear", cmd_hear, 3},
};

/** Run commands, and answer each with "= <result> <time in µs when it was done>". */
int main(void)
{
	console_getline_init();
	printk("tester\n");

	while (true) {
		char *line = console_getline();
		char *arg[MAX_ARGS];
		char *save = NULL;
		int count = 0;
		int ret = -ENOENT;

		for (char *word = strtok_r(line, " ", &save); word != NULL && count < MAX_ARGS;
		     word = strtok_r(NULL, " ", &save)) {
			arg[count++] = word;
		}
		for (size_t i = 0; i < ARRAY_SIZE(commands) && count > 0; i++) {
			if (strcmp(arg[0], commands[i].name) == 0 && count == commands[i].count) {
				ret = commands[i].run(arg, count);
			}
		}
		printk("= %d %u\n", ret, now_us());
	}

	return 0;
}
