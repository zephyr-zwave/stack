/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Serial API commands (5023 chapter 4), on top of the controller.
 *
 * Commands run one after another in a thread of their own, where sending a Z-Wave frame may
 * block. What a host may use is what Get Capabilities says: the command table below.
 *
 * NodeIDs have 8 or 16 bits, as the host chooses. The commands' functions get them with 16 bits
 * either way: cmd_thread() sees to that.
 *
 * shortcut: no reduced power for adding nodes; needed for hosts that ask for it.
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/controller.h>
#include <zephyr/zwave/serial_api.h>

#ifdef CONFIG_ZWAVE_SERIAL_API_AES
#include <psa/crypto.h>
#endif

#ifdef CONFIG_ZWAVE_SERIAL_API_FIRMWARE_UPDATE
#include <bootutil/image.h>
#include <zephyr/dfu/flash_img.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/storage/flash_map.h>
#endif

#include "link.h"

LOG_MODULE_DECLARE(zwave_serial_api, CONFIG_ZWAVE_SERIAL_API_LOG_LEVEL);

/** Command identifiers (5023 chapter 4). */
enum sapi_cmd {
	CMD_GET_INIT_DATA = 0x02,
	CMD_SET_NODE_INFO = 0x03,
	CMD_APPLICATION_COMMAND = 0x04,
	CMD_GET_CONTROLLER_CAPABILITIES = 0x05,
	CMD_SET_TIMEOUTS = 0x06,
	CMD_GET_CAPABILITIES = 0x07,
	CMD_SOFT_RESET = 0x08,
	CMD_GET_PROTOCOL_VERSION = 0x09,
	CMD_API_STARTED = 0x0A,
	CMD_SETUP = 0x0B,
	CMD_SET_RECEIVE_MODE = 0x10,
	CMD_SEND_NODE_INFO = 0x12,
	CMD_SEND_DATA = 0x13,
	CMD_SEND_DATA_MULTICAST = 0x14,
	CMD_GET_LIBRARY_VERSION = 0x15,
	CMD_SEND_DATA_ABORT = SAPI_ABORT,
	CMD_GET_NETWORK_IDS = 0x20,
	CMD_NETWORK_RESTORE = 0x2F,
	CMD_CLEAR_TX_TIMERS = 0x37,
	CMD_GET_TX_TIMERS = 0x38,
	CMD_GET_BACKGROUND_RSSI = 0x3B,
	CMD_SET_LBT_THRESHOLD = 0x3C,
	CMD_FIRMWARE_UPDATE = 0x3E,
	CMD_REMOVE_SPECIFIC_NODE = 0x3F,
	CMD_GET_NODE_PROTOCOL_INFO = 0x41,
	CMD_SET_DEFAULT = 0x42,
	CMD_ASSIGN_RETURN_ROUTE = 0x46,
	CMD_DELETE_RETURN_ROUTE = 0x47,
	CMD_REQUEST_NEIGHBOR_UPDATE = 0x48,
	CMD_APPLICATION_UPDATE = 0x49,
	CMD_ADD_NODE = 0x4A,
	CMD_REMOVE_NODE = 0x4B,
	CMD_CREATE_PRIMARY = 0x4C,
	CMD_ADD_PRIMARY = 0x4D,
	CMD_ASSIGN_PRIORITY_RETURN_ROUTE = 0x4F,
	CMD_SET_LEARN_MODE = 0x50,
	CMD_ASSIGN_SUC_RETURN_ROUTE = 0x51,
	CMD_REQUEST_NETWORK_UPDATE = 0x53,
	CMD_SET_SUC_NODE_ID = 0x54,
	CMD_DELETE_SUC_RETURN_ROUTE = 0x55,
	CMD_GET_SUC_NODE_ID = 0x56,
	CMD_SEND_SUC_NODE_ID = 0x57,
	CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE = 0x58,
	CMD_EXPLORE_INCLUSION = 0x5E,
	CMD_EXPLORE_EXCLUSION = 0x5F,
	CMD_REQUEST_NODE_INFO = 0x60,
	CMD_REMOVE_FAILED_NODE = 0x61,
	CMD_IS_FAILED_NODE = 0x62,
	CMD_REPLACE_FAILED_NODE = 0x63,
	CMD_ENCRYPT_AES = 0x67,
	CMD_REQUEST_TYPE_NEIGHBOR_UPDATE = 0x68,
	CMD_TRANSFER_PROTOCOL_CC = 0x69,
	CMD_ENABLE_NLS = 0x6A,
	CMD_GET_NLS_STATE = 0x6B,
	CMD_REQUEST_ENCRYPTION = 0x6C,
	CMD_GET_NEIGHBORS = 0x80,
	CMD_GET_ROUTING_TABLE = 0x85,
	CMD_LOCK_LAST_ROUTES = 0x90,
	CMD_GET_PRIORITY_ROUTE = 0x92,
	CMD_SET_PRIORITY_ROUTE = 0x93,
	CMD_SEND_PROTOCOL_DATA = 0xAC,
	CMD_SEND_TEST_FRAME = 0xBE,
	CMD_GET_PROTOCOL_STATUS = 0xBF,
	CMD_START_WATCHDOG = 0xD2,
	CMD_STOP_WATCHDOG = 0xD3,
	CMD_SET_MAX_ROUTING_ATTEMPTS = 0xD4,
	CMD_SHUTDOWN = 0xD9,
	CMD_GET_LR_NODES = 0xDA,
	CMD_GET_LR_CHANNEL = 0xDB,
	CMD_SET_LR_CHANNEL = 0xDC,
	CMD_SEND_NOP = 0xE9,
	CMD_GET_MANUFACTURER_INFO = 0xEA,
};

/** Bytes of the bitmask of supported commands. */
#define CMD_MASK_SIZE 32

/** Z-Wave API Version: version 4.0 of 5023, whose version 1.0 is 10. */
#define API_VERSION               13
/** Z-Wave API Capabilities: not the primary controller. */
#define API_CAP_SECONDARY         BIT(2)
/** Z-Wave API Capabilities: it is the SIS. */
#define API_CAP_SIS               BIT(3)
/** Chip Type and Version: none of those hosts know, which are Silicon Labs' (5023: their own). */
#define CHIP_TYPE                 0x00
#define CHIP_VERSION              0x00
/** Controller Capabilities: not the primary controller. */
#define CTL_CAP_SECONDARY         BIT(0)
/** Controller Capabilities: another controller formed the network. */
#define CTL_CAP_OTHER_NETWORK     BIT(1)
/** Controller Capabilities: the network has a SIS. */
#define CTL_CAP_SIS_PRESENT       BIT(2)
/** Controller Capabilities: it formed the network. */
#define CTL_CAP_ORIGINAL_PRIMARY  BIT(3)
/** Controller Capabilities: it is the SUC. */
#define CTL_CAP_SUC               BIT(4)
/** Controller Capabilities: no other node in the network. */
#define CTL_CAP_NO_NODES          BIT(5)
/** Library Type: static controller. */
#define LIBRARY_STATIC_CONTROLLER 0x01
/** Library Version: its text, zero padded. */
#define LIBRARY_VERSION_LEN       12
/** Protocol Type: Z-Wave. */
#define PROTOCOL_TYPE_ZWAVE       0

/** Command Status: not accepted. */
#define STATUS_FAIL 0x00
/** Command Status: accepted. */
#define STATUS_OK   0x01

/** Z-Wave API Setup sub commands. */
enum setup_cmd {
	SETUP_UNSUPPORTED = 0x00,
	SETUP_GET_SUPPORTED = 0x01,
	SETUP_SET_TX_REPORT = 0x02,
	SETUP_SET_LR_POWER = 0x03,
	SETUP_SET_POWER = 0x04,
	SETUP_GET_LR_POWER = 0x05,
	SETUP_SET_LR_MAX_ID = 0x06,
	SETUP_GET_LR_MAX_ID = 0x07,
	SETUP_GET_POWER = 0x08,
	SETUP_GET_MAX_PAYLOAD = 0x10,
	SETUP_GET_LR_MAX_PAYLOAD = 0x11,
	SETUP_SET_POWER_16 = 0x12,
	SETUP_GET_POWER_16 = 0x13,
	SETUP_GET_REGIONS = 0x15,
	SETUP_GET_REGION_INFO = 0x16,
	SETUP_GET_REGION = 0x20,
	SETUP_SET_REGION = 0x40,
	SETUP_SET_ID_TYPE = 0x80,
};
/** The highest of them. */
#define SETUP_LAST SETUP_SET_ID_TYPE

/** NodeID Base Types: how many bytes a NodeID has. */
#define ID_TYPE_8_BIT  0x01
#define ID_TYPE_16_BIT 0x02

/** RF Region: EU. */
#define REGION_EU             0x00
/** RF Region Europe with Long Range. */
#define REGION_EU_LR          0x0B
/** RF Region: the default one, EU. */
#define REGION_DEFAULT        0xFF
/** RF Region: not known. */
#define REGION_UNKNOWN        0xFE
/** Protocol Mode of a region: Z-Wave. */
#define REGION_MODE_ZWAVE     BIT(0)
/** Protocol Mode of a region: Z-Wave Long Range. */
#define REGION_MODE_LR        BIT(1)
/** Transmit powers a host may set, in 0.1 dBm. */
#define POWER_MIN_DECI_DBM    (-100)
#define POWER_MAX_DECI_DBM    200
/** The same for the highest one in Long Range. */
#define LR_POWER_MIN_DECI_DBM (-60)
#define LR_POWER_MAX_DECI_DBM 200
/** 0.1 dB in a dB. */
#define DECI                  10

/**
 * Longest payload for Send Data, the one of R1 and R2 frames that carry a source route and an
 * S2 encapsulation; a node's rate is not known to the host.
 */
#define MAX_PAYLOAD    46
/** The same in Long Range: a whole MSDU, as there are no routes. */
#define LR_MAX_PAYLOAD 176

/** Bytes of the list of Long Range nodes in one answer, and in one step of its offset. */
#define LR_NODES_STEP 128

/** Channel of Long Range: none. */
#define LR_CHANNEL_NONE  0
/** Channel of Long Range: A. */
#define LR_CHANNEL_A     1
/** Channel of Long Range: B. */
#define LR_CHANNEL_B     2
/** Where it is in the frequency plans of a controller, and what the host calls it. */
#define LR_RADIO_CHANNEL 2
#define LR_HOST_CHANNEL  3

/** Tx Status: the destination has it. */
#define TX_OK     0x00
/** Tx Status: the destination did not answer. */
#define TX_NO_ACK 0x01
/** Tx Status: not sent. */
#define TX_FAIL   0x02

/** Tx Options: ask for an ACK. */
#define TX_OPTION_ACK        BIT(0)
/** Tx Options: use routes. */
#define TX_OPTION_AUTO_ROUTE BIT(2)
/** Tx Options: use neither routes nor Explore Frames. */
#define TX_OPTION_NO_ROUTE   BIT(4)
/** Tx Options: resolve a new route if the others fail. */
#define TX_OPTION_EXPLORE    BIT(5)
/** All that find a node. */
#define TX_OPTIONS_ALL       (TX_OPTION_ACK | TX_OPTION_AUTO_ROUTE | TX_OPTION_EXPLORE)

/** Tx Status Report: its length and the unit of its time. */
#define REPORT_LEN         24
#define REPORT_TICK_MS     10
/** Tx Status Report: the destination needs a beam of this kind. */
#define REPORT_BEAM_1000MS BIT(6)
#define REPORT_BEAM_250MS  BIT(5)
/** Tx Status Report: the data rate of Long Range. */
#define REPORT_SPEED_LR    4
/** RSSI and power that are not known. */
#define DBM_UNKNOWN        ZWAVE_MAC_DBM_UNKNOWN
/** The lowest of the RSSI values that are not one. */
#define RSSI_RESERVED      125

/** Channels in the RSSI answer, the last one of Z-Wave Long Range, and in the one of timers. */
#define RSSI_CHANNELS  4
#define TIMER_CHANNELS 5

/** Send Test Frame: the most the power can be lowered, in dB. */
#define TEST_DAMPING_MAX 9

/** Protocol status: idle, or the SIS sends updates. */
#define PROTOCOL_IDLE 0x00
#define PROTOCOL_SUC  0x02

/** Request Node Type Neighbor Update: the nodes to look for are FL nodes. */
#define TYPE_FL 0x02

/** Routing table entries: their length and kinds. */
#define ENTRY_LEN          6
#define ENTRY_PRIORITY     0x00
#define ENTRY_LAST         0x01
#define ENTRY_CALCULATED   0x04
#define ENTRY_BEAM         GENMASK(7, 6)
#define ENTRY_BEAM_250MS   1
#define ENTRY_BEAM_1000MS  2
#define ENTRY_SPEED        GENMASK(1, 0)
/** Most calculated routes to tell. */
#define ENTRIES_CALCULATED 4

/** Firmware Update: sub commands (5023 clause 4.6.1). */
enum firmware_cmd {
	FIRMWARE_PREPARE = 0x00,
	FIRMWARE_WRITE = 0x01,
	FIRMWARE_PERFORM = 0x02,
};

/** Its targets. */
#define FIRMWARE_TARGET_APPLICATION 0x01
#define FIRMWARE_TARGET_BOOTLOADER  0x02
/** Offset and length before the data of a chunk. */
#define FIRMWARE_CHUNK_HDR          (sizeof(uint32_t) + sizeof(uint16_t))

/** Its statuses. */
enum firmware_status {
	FIRMWARE_OK = 0x00,
	/** The chunk is not the next one, or cannot be stored. */
	FIRMWARE_TOO_BIG = 0x01,
	FIRMWARE_NO_BOOTLOADER = 0x03,
	FIRMWARE_BAD_HEADER = 0x05,
	FIRMWARE_BAD_TARGET = 0x0A,
	FIRMWARE_NOT_PREPARED = 0x0B,
	FIRMWARE_UNSUPPORTED = 0xFF,
};

/** Network Restore sub commands. */
enum restore_cmd {
	RESTORE_PREPARE = 0x00,
	RESTORE_HOME = 0x01,
	RESTORE_NODE = 0x02,
	RESTORE_NEIGHBORS = 0x03,
	RESTORE_ROUTES = 0x04,
	RESTORE_FINALIZE = 0xFF,
};
/** Network Restore statuses. */
#define RESTORE_OK          0x00
#define RESTORE_ERROR       0x01
#define RESTORE_UNSUPPORTED 0x04
/** Bytes of a node's description there: capability, Generic and Specific Device Class. */
#define RESTORE_NODE_LEN    5

/** Request Encryption: ask for Supervision. */
#define ENCRYPT_SUPERVISED BIT(7)
/** Network commands sent with it (5046 Tables 4.21 and 4.22), a bit each. */
#define SUPERVISED_COMMANDS                                                                        \
	(BIT64(0x04) | BIT64(0x09) | BIT64(0x0A) | BIT64(0x0C) | BIT64(0x0D) | BIT64(0x0E) |       \
	 BIT64(0x0F) | BIT64(0x14) | BIT64(0x24) | BIT64(0x25))

/** AES-128 block and key. */
#define AES_LEN 16

/** Request Node Neighbor Discovery: under way. */
#define DISCOVERY_STARTED     0x21
/** Request Node Neighbor Discovery: the node told its neighbours. */
#define DISCOVERY_DONE        0x22
/** Request Node Neighbor Discovery: it did not. */
#define DISCOVERY_FAILED      0x23
/** Request Node Neighbor Discovery: the node cannot do that. */
#define DISCOVERY_UNSUPPORTED 0xFF

/** Rx Status: sent at low power. */
#define RX_LOW_POWER BIT(1)
/** Rx Status: received as broadcast. */
#define RX_BROADCAST BIT(2)
/** Rx Status: received as multicast. */
#define RX_MULTICAST BIT(3)
/** Rx Status: received in an Explore Frame. */
#define RX_EXPLORE   BIT(4)

/** Device option mask: always listening. */
#define OPTION_LISTENING BIT(7)

/** Wake up reason: a software reset. */
#define WAKE_UP_SOFT_RESET 0x07
/** Wake up reason: not known. */
#define WAKE_UP_UNKNOWN    0xFF

/** Basic Device Class of an end node, and of one that repeats. */
#define BASIC_END_NODE         0x03
#define BASIC_ROUTING_END_NODE 0x04
/** Capability of a node that repeats (5006 Table 4.25). */
#define CAPABILITY_ROUTING     BIT(6)
/** Capability of a controller, in the second octet. */
#define CAPABILITY_CONTROLLER  BIT(1)

/** Application Update events. */
#define UPDATE_SUC_ID       0x10
#define UPDATE_NODE_REMOVED 0x20
#define UPDATE_NODE_ADDED   0x40
#define UPDATE_NIF_FAILED   0x81
#define UPDATE_NIF_RECEIVED 0x84
#define UPDATE_PRIME        0x85
#define UPDATE_INCLUDED     0x86
#define UPDATE_PRIME_LR     0x87

/** Add and Remove Node: the mode, in the byte with the options. */
#define MODE_MASK             0x0F
/** Its option: Z-Wave Long Range. */
#define MODE_OPTION_LR        BIT(5)
/** Its option: through repeaters too. */
#define MODE_OPTION_WIDE      BIT(6)
/** Modes that start: any node, a controller, an end node. */
#define MODE_ANY              0x01
#define MODE_CONTROLLER       0x02
#define MODE_END_NODE         0x03
#define MODE_EXISTING         0x04
#define MODE_STOP             0x05
#define MODE_STOP_REPLICATION 0x06
/** Add the node with the HomeIDs that follow the session, when it asks next. */
#define MODE_SMART_START_ADD  0x08
/** Listen for nodes that wait for that. */
#define MODE_SMART_START      0x09
/** Length of that command with its HomeIDs, and where they are. */
#define SMART_START_LEN       10
#define SMART_START_NWI       2
#define SMART_START_AUTH      6

/** Add and Remove Node statuses. */
enum mode_status {
	MODE_STARTED = 0x01,
	MODE_NODE_FOUND = 0x02,
	MODE_ONGOING_END_NODE = 0x03,
	MODE_ONGOING_CONTROLLER = 0x04,
	MODE_PROTOCOL_DONE = 0x05,
	MODE_DONE = 0x06,
	MODE_FAILED = 0x07,
	MODE_NOT_PRIMARY = 0x23,
};

/** Set Learn Mode: the intents. */
#define LEARN_OFF            0x00
#define LEARN_ANY            0x01
#define LEARN_JOIN_WIDE_OLD  0x02
#define LEARN_LEAVE_WIDE_OLD 0x03
#define LEARN_JOIN           0x81
#define LEARN_LEAVE          0x82
#define LEARN_LEAVE_WIDE     0x83
/** Set Learn Mode callback statuses. */
#define LEARN_STARTED        0x01
#define LEARN_DONE           0x06
#define LEARN_FAILED         0x07

/** Request Network Update callback statuses. */
#define UPDATE_DONE     0x00
#define UPDATE_ABORTED  0x01
#define UPDATE_WAIT     0x02
#define UPDATE_DISABLED 0x03

/** Set SUC NodeID callback statuses. */
#define SUC_SET    0x05
#define SUC_FAILED 0x06

/** Get Priority Route: the kinds of route. */
#define ROUTE_NONE     0x00
#define ROUTE_LAST     0x01
#define ROUTE_PRIORITY 0x10
/** Length of a route in a command: its repeaters and data rate. */
#define ROUTE_LEN      (ZWAVE_NWK_MAX_REPEATERS + 1)

/** Remove or Replace Failed Node: accepted, a callback follows. */
#define FAILED_STARTED     0x00
/** Refused: this controller adds and removes no nodes. */
#define FAILED_NOT_PRIMARY BIT(1)
/** Refused: no session. */
#define FAILED_NO_SESSION  BIT(2)
/** Refused: not among the failed nodes. */
#define FAILED_NOT_IN_LIST BIT(3)
/** Refused: something else is under way. */
#define FAILED_BUSY        BIT(4)
/** Remove Failed Node callback statuses. */
#define FAILED_NODE_OK     0x00
#define FAILED_REMOVED     0x01
#define FAILED_NOT_REMOVED 0x02
/** Replace Failed Node callback statuses. */
#define REPLACE_READY      0x03
#define REPLACE_DONE       0x04
#define REPLACE_FAILED     0x05

/** Request for a Node Information Frame: PROTOCOL Command Class (5006 clause 4.3.2.2). */
static const uint8_t request_nif[] = {0x01, 0x02};
/** The same in Long Range (5006 clause 6.3.1.2). */
static const uint8_t request_nif_lr[] = {0x04, 0x02};
/** Time for a node to send it. */
#define NIF_TIMEOUT K_SECONDS(2)

/** Time for the ACK to leave the UART before a reset. */
#define RESET_DELAY    K_MSEC(10)
/** Time for a callback to leave as well. */
#define CALLBACK_DELAY K_MSEC(100)

/** Generic and Specific Device Class until the host sets them: PC Controller. */
#define DEFAULT_GENERIC  0x02
#define DEFAULT_SPECIFIC 0x01

static const struct zwave_serial_api_config *config;
static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

/** Settings entry of @ref radio_config. */
#define RADIO_CONFIG_KEY "zwave_sapi/radio"
/** What the host chose, most of it in force after the next start; new fields go last. */
static struct {
	/** RF Region. */
	uint8_t region;
	/** Transmit power, in 0.1 dBm. */
	int16_t normal;
	/** What the radio emits when it is told 0 dBm, in 0.1 dBm. */
	int16_t measured;
	/** Highest transmit power in Long Range, in 0.1 dBm. */
	int16_t lr_max;
	/** Channel of Long Range; @ref LR_CHANNEL_NONE until the host or the application chooses.
	 */
	uint8_t lr_channel;
	/** NodeID Base Type; at once. */
	uint8_t id_type;
} __packed radio_config = {
	.normal = CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM * DECI,
	.lr_max = CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM * DECI,
	.id_type = ID_TYPE_8_BIT,
};

/** Frequency plans by RF Region. */
static const struct {
	uint8_t code;
	enum zwave_radio_region region;
	/** With Long Range: the plan with its channel B, and the RF Region without it. */
	enum zwave_radio_region lr_b;
	uint8_t includes;
} regions[] = {
	{0x00, ZWAVE_RADIO_REGION_EU},
	{0x01, ZWAVE_RADIO_REGION_US},
	{0x02, ZWAVE_RADIO_REGION_ANZ},
	{0x03, ZWAVE_RADIO_REGION_HK},
	{0x05, ZWAVE_RADIO_REGION_IN},
	{0x06, ZWAVE_RADIO_REGION_IL},
	{0x07, ZWAVE_RADIO_REGION_RU},
	{0x08, ZWAVE_RADIO_REGION_CN},
#ifdef CONFIG_ZWAVE_NWK_LR
	{0x09, ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR_B, 0x01},
	{REGION_EU_LR, ZWAVE_RADIO_REGION_EU_LR_A, ZWAVE_RADIO_REGION_EU_LR_B, 0x00},
#endif
	{0x20, ZWAVE_RADIO_REGION_JP},
	{0x21, ZWAVE_RADIO_REGION_KR},
};

/** Whether callbacks of sent frames have a Tx Status Report. */
static bool tx_reports;
/** Not 0 to give up the frame being sent. */
static atomic_t tx_abort;
/** Removes this node alone, for @ref remove_specific. */
static uint16_t specific_id;

/** Command Classes to advertise, set by the host. */
static uint8_t node_ccs[ZWAVE_NWK_MAX_NIF_CCS];
/** What to advertise. shortcut: not stored, for hosts set it whenever they start. */
static struct zwave_nwk_node_info node_info = {
	.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
	.generic = DEFAULT_GENERIC,
	.specific = DEFAULT_SPECIFIC,
	.cmd_classes = node_ccs,
};

/** The last Add or Remove Node command, for its callbacks. */
static struct {
	/** Its identifier. */
	uint8_t cmd;
	/** Its session, 0 for no callbacks. */
	uint8_t session;
	/** The node it was about, or 0. */
	uint16_t node_id;
	/** A node was found and is being added or removed. */
	bool busy;
} mode;

/** Nodes that did not answer the last frame: bit 0 of the first byte is NodeID 1. */
static uint8_t failed[DIV_ROUND_UP(ZWAVE_NODE_ID_LR_MAX, BITS_PER_BYTE)];

/** The NodeID of which a Node Information Frame was requested, or 0. */
static atomic_t nif_wanted;
/** It came. */
static K_SEM_DEFINE(nif_sem, 0, 1);

/** Answer a command. */
static void respond(uint8_t cmd, const uint8_t *payload, size_t len)
{
	sapi_link_send(SAPI_RESPONSE, cmd, payload, len, K_FOREVER);
}

/** Answer a command with one byte. */
static void respond_byte(uint8_t cmd, uint8_t value)
{
	respond(cmd, &value, sizeof(value));
}

/** Send a callback or an unsolicited frame. The radio does not wait for a slow host. */
static void notify(uint8_t cmd, const uint8_t *payload, size_t len)
{
	sapi_link_send(SAPI_REQUEST, cmd, payload, len, K_NO_WAIT);
}

/** Send the callback of a command, unless the host wants none. */
static void call_back(uint8_t cmd, uint8_t session, uint8_t status)
{
	const uint8_t payload[] = {session, status};

	if (session != 0) {
		notify(cmd, payload, sizeof(payload));
	}
}

/** Identifier and session of the last command for a neighbour discovery. */
static uint8_t discovery_cmd;
static uint8_t discovery_session;
/** Sessions of commands under way, or 0. */
static uint8_t learn_session;
static uint8_t update_session;
static uint8_t suc_session;

/** Set or clear a node's bit in a bitmask. */
static void mask_write(uint8_t *mask, uint16_t node_id, bool value)
{
	WRITE_BIT(mask[(node_id - 1) / BITS_PER_BYTE], (node_id - 1) % BITS_PER_BYTE, value);
}

/** Whether a node may have this NodeID. */
static bool is_node(uint16_t id)
{
	return IN_RANGE(id, 1, ZWAVE_NODE_ID_MAX) ||
	       IN_RANGE(id, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX);
}

/** Whether a NodeID is of Long Range, or all of its nodes. */
static bool is_lr(uint16_t id)
{
	return id >= ZWAVE_NODE_ID_LR_MIN;
}

/** Whether NodeIDs have 16 bits. */
static bool wide_ids(void)
{
	return radio_config.id_type == ID_TYPE_16_BIT;
}

/** Take a NodeID as the host has it, with 8 or 16 bits. */
static uint16_t take_id(const uint8_t *p)
{
	return wide_ids() ? sys_get_be16(p) : p[0];
}

/** Put one that way, 0 for one that does not fit; returns its length. */
static size_t put_id(uint8_t *p, uint16_t id)
{
	if (wide_ids()) {
		sys_put_be16(id, p);
		return sizeof(id);
	}
	p[0] = id <= UINT8_MAX ? id : ZWAVE_NODE_ID_UNINIT;

	return 1;
}

/** Basic Device Class of a node; the network layer has none for end nodes. */
static uint8_t basic_class(const struct zwave_ctl_node *node)
{
	if (node->basic != ZWAVE_NWK_BASIC_END_NODE) {
		return node->basic;
	}

	return node->capability[0] & CAPABILITY_ROUTING ? BASIC_ROUTING_END_NODE : BASIC_END_NODE;
}

/** Send a frame of a node and what its Node Information Frame says, if any. */
static void notify_node(uint8_t cmd, uint8_t first, uint8_t second, uint16_t node_id,
			const struct zwave_ctl_nif *nif)
{
	uint8_t payload[SAPI_MAX_PAYLOAD];
	size_t len = 0;

	if (cmd != CMD_APPLICATION_UPDATE) {
		/* That one has no session. */
		payload[len++] = first;
	}
	payload[len++] = second;
	len += put_id(&payload[len], node_id);
	/* The list's length counts the three device classes as well. */
	payload[len++] = 0;
	if (nif != NULL) {
		uint8_t ccs_len = MIN(nif->cmd_classes_len, sizeof(payload) - len - 3);

		payload[len - 1] = 3 + ccs_len;
		payload[len++] = basic_class(&nif->node);
		payload[len++] = nif->node.generic;
		payload[len++] = nif->node.specific;
		memcpy(&payload[len], nif->cmd_classes, ccs_len);
		len += ccs_len;
	}
	notify(cmd, payload, len);
}

/** Send a callback of the last Add, Remove or Replace Failed Node command. */
static void notify_mode(enum mode_status status, uint16_t node_id, const struct zwave_ctl_nif *nif)
{
	if (mode.cmd == CMD_REPLACE_FAILED_NODE) {
		/* It tells less. */
		if (status == MODE_PROTOCOL_DONE || status == MODE_FAILED) {
			call_back(mode.cmd, mode.session,
				  status == MODE_FAILED ? REPLACE_FAILED : REPLACE_DONE);
		}
		return;
	}
	if (mode.session != 0) {
		notify_node(mode.cmd, mode.session, status, node_id, nif);
	}
}

/** Send the callback of Set Learn Mode. */
static void notify_learn(uint8_t status, uint8_t node_id)
{
	uint8_t payload[2 + sizeof(uint16_t) + 1] = {learn_session, status};
	size_t len = 2 + put_id(&payload[2], node_id);

	/* No status message. */
	payload[len++] = 0;
	if (learn_session != 0) {
		notify(CMD_SET_LEARN_MODE, payload, len);
	}
}

/** Controller callback: adding, removing or asking a node made progress. */
static void on_ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	ARG_UNUSED(c);

	switch (event) {
	case ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED:
		call_back(discovery_cmd, discovery_session, DISCOVERY_DONE);
		break;
	case ZWAVE_CTL_EVT_NEIGHBOURS_FAILED:
		call_back(discovery_cmd, discovery_session, DISCOVERY_FAILED);
		break;
	case ZWAVE_CTL_EVT_NODE_FOUND:
		mode.busy = true;
		notify_mode(MODE_NODE_FOUND, ZWAVE_NODE_ID_UNINIT, NULL);
		break;
	case ZWAVE_CTL_EVT_NODE_ADDED:
	case ZWAVE_CTL_EVT_PRIMARY_SHIFTED:
		mode.busy = false;
		mode.node_id = node_id;
		mask_write(failed, node_id, false);
		notify_mode(MODE_PROTOCOL_DONE, node_id, NULL);
		break;
	case ZWAVE_CTL_EVT_NODE_REMOVED:
		mode.busy = false;
		mode.node_id = node_id;
		notify_mode(MODE_DONE, node_id, NULL);
		break;
	case ZWAVE_CTL_EVT_NODE_FAILED:
		mode.busy = false;
		notify_mode(MODE_FAILED, node_id, NULL);
		break;
	case ZWAVE_CTL_EVT_LEARN_DONE:
		memset(failed, 0, sizeof(failed));
		notify_learn(LEARN_DONE, node_id);
		break;
	case ZWAVE_CTL_EVT_LEFT:
		/* The network it formed since is no news to the host: Get Network IDs tells. */
		memset(failed, 0, sizeof(failed));
		notify_learn(LEARN_DONE, ZWAVE_NODE_ID_UNINIT);
		break;
	case ZWAVE_CTL_EVT_LEARN_FAILED:
		notify_learn(LEARN_FAILED, ZWAVE_NODE_ID_UNINIT);
		break;
	case ZWAVE_CTL_EVT_UPDATED:
		call_back(CMD_REQUEST_NETWORK_UPDATE, update_session, UPDATE_DONE);
		break;
	case ZWAVE_CTL_EVT_UPDATE_FAILED:
		/* shortcut: a SUC that is busy is not told apart. */
		call_back(CMD_REQUEST_NETWORK_UPDATE, update_session, UPDATE_ABORTED);
		break;
	case ZWAVE_CTL_EVT_SUC_CHANGED:
	case ZWAVE_CTL_EVT_SUC_REFUSED:
		call_back(CMD_SET_SUC_NODE_ID, suc_session,
			  event == ZWAVE_CTL_EVT_SUC_CHANGED ? SUC_SET : SUC_FAILED);
		suc_session = 0;
		if (event == ZWAVE_CTL_EVT_SUC_CHANGED) {
			notify_node(CMD_APPLICATION_UPDATE, 0, UPDATE_SUC_ID, node_id, NULL);
		}
		break;
	default:
		break;
	}
}

/** Controller callback: a Node Information Frame came. */
static void on_ctl_node_info(struct zwave_ctl *c, uint16_t node_id, const struct zwave_ctl_nif *nif)
{
	ARG_UNUSED(c);

	if (mode.busy) {
		notify_mode(nif->node.basic == ZWAVE_NWK_BASIC_END_NODE ? MODE_ONGOING_END_NODE
									: MODE_ONGOING_CONTROLLER,
			    node_id, nif);
		return;
	}
	notify_node(CMD_APPLICATION_UPDATE, 0, UPDATE_NIF_RECEIVED, node_id, nif);
	if (atomic_cas(&nif_wanted, node_id, 0)) {
		k_sem_give(&nif_sem);
	}
}

/** Controller callback: another controller added or removed a node. */
static void on_ctl_registered(struct zwave_ctl *c, uint16_t node_id,
			      const struct zwave_ctl_nif *nif)
{
	ARG_UNUSED(c);

	mask_write(failed, node_id, false);
	notify_node(CMD_APPLICATION_UPDATE, 0,
		    nif != NULL ? UPDATE_NODE_ADDED : UPDATE_NODE_REMOVED, node_id, nif);
}

/** Controller callback: a node waits for SmartStart, or is in a network already. */
static void on_ctl_smart_start(struct zwave_ctl *c, uint32_t nwi_home_id,
			       const struct zwave_ctl_nif *nif, bool lr)
{
	uint8_t payload[SAPI_MAX_PAYLOAD] = {nif == NULL ? UPDATE_INCLUDED
					     : lr        ? UPDATE_PRIME_LR
							 : UPDATE_PRIME};
	/* Event, no NodeID, then the length of the rest or a reserved byte. */
	const size_t length_at = 1 + put_id(&payload[1], ZWAVE_NODE_ID_UNINIT);
	/* The Rx Status, of the second only, stays 0. */
	size_t len = length_at + (nif != NULL ? 1 : 2);
	uint8_t ccs_len;

	ARG_UNUSED(c);

	sys_put_be32(nwi_home_id, &payload[len]);
	len += sizeof(nwi_home_id);
	if (nif != NULL) {
		ccs_len = MIN(nif->cmd_classes_len, sizeof(payload) - len - 4);
		/* Of the Command Classes alone, unlike in the other events. */
		payload[len++] = ccs_len;
		payload[len++] = basic_class(&nif->node);
		payload[len++] = nif->node.generic;
		payload[len++] = nif->node.specific;
		memcpy(&payload[len], nif->cmd_classes, ccs_len);
		len += ccs_len;
		payload[length_at] = len - length_at - 1;
	}
	notify(CMD_APPLICATION_UPDATE, payload, len);
}

/** Network layer callback: an application frame came. */
static void on_nwk_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	uint8_t payload[SAPI_MAX_PAYLOAD] = {0};
	size_t head = 1 + put_id(&payload[1], rx->src);

	ARG_UNUSED(n);

	if (rx->group) {
		payload[0] |= rx->multicast ? RX_MULTICAST : RX_BROADCAST;
	}
	payload[0] |= (rx->low_power ? RX_LOW_POWER : 0) | (rx->explore ? RX_EXPLORE : 0);
	if (head + 1 + rx->len + 1 > sizeof(payload)) {
		return;
	}
	payload[head++] = rx->len;
	memcpy(&payload[head], rx->data, rx->len);
	payload[head + rx->len] = (uint8_t)rx->rssi_dbm;
	if (is_node(rx->src)) {
		mask_write(failed, rx->src, false);
	}
	notify(CMD_APPLICATION_COMMAND, payload, head + rx->len + 1);
}

/** Network layer callback: learn mode events, which the controller handles. */
static void on_nwk_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	ARG_UNUSED(n);
	ARG_UNUSED(event);
}

/** Remember whether a node took a frame; returns the Tx Status of that. */
static uint8_t tx_status(uint16_t dst, int ret)
{
	if (is_node(dst) && (ret == 0 || ret == -ETIMEDOUT)) {
		mask_write(failed, dst, ret != 0);
	}

	return ret == 0 ? TX_OK : ret == -ETIMEDOUT ? TX_NO_ACK : TX_FAIL;
}

/** Send a Z-Wave frame, blocking; returns its Tx Status. */
static uint8_t send(uint16_t dst, const uint8_t *data, uint8_t len)
{
	return tx_status(dst, zwave_nwk_send(&nwk, dst, data, len));
}

/** Fill in a Tx Status Report (5023 clause 4.2.10); @p lr for a frame of Long Range. */
static void put_report(uint8_t p[REPORT_LEN], const struct zwave_nwk_tx_report *report,
		       uint32_t time_ms, bool lr)
{
	const uint8_t hops = report->route.hops;
	uint8_t speed = lr ? REPORT_SPEED_LR : FIELD_GET(ZWAVE_NWK_ROUTE_RATE, report->route.flags);

	switch (report->route.wake_up_ms) {
	case ZWAVE_MAC_FL_1000MS:
		speed |= REPORT_BEAM_1000MS;
		break;
	case ZWAVE_MAC_FL_250MS:
		speed |= REPORT_BEAM_250MS;
		break;
	default:
		break;
	}
	memset(p, 0, REPORT_LEN);
	sys_put_be16(MIN(time_ms / REPORT_TICK_MS, UINT16_MAX), &p[0]);
	p[2] = hops;
	p[3] = (uint8_t)report->mac.ack_rssi_dbm;
	for (int i = 0; i < ZWAVE_NWK_MAX_REPEATERS; i++) {
		p[4 + i] = (uint8_t)(i < hops ? report->repeater_rssi_dbm[i] : DBM_UNKNOWN);
	}
	p[8] = lr ? LR_HOST_CHANNEL : report->mac.ack_channel;
	p[9] = lr ? LR_HOST_CHANNEL : report->mac.channel;
	p[10] = report->scheme;
	memcpy(&p[11], report->route.repeaters, hops);
	p[15] = speed;
	p[16] = report->attempts;
	p[17] = report->failed_after;
	p[18] = report->failed_before;
	p[19] = (uint8_t)report->mac.power_dbm;
	/* These are known in Long Range alone. */
	p[20] = (uint8_t)report->mac.noise_dbm;
	p[21] = (uint8_t)report->mac.ack_power_dbm;
	p[22] = (uint8_t)report->mac.acked_rssi_dbm;
	p[23] = (uint8_t)report->mac.ack_noise_dbm;
}

/** Send a frame as the host asks for, blocking, and its callback. */
static void transmit(uint8_t cmd, uint16_t dst, const uint8_t *data, uint8_t len, uint8_t options,
		     uint8_t session)
{
	const bool routed = (options & TX_OPTION_NO_ROUTE) == 0;
	const uint32_t start = k_uptime_get_32();
	struct zwave_nwk_tx_report report = {0};
	const struct zwave_nwk_tx tx = {
		.dst = dst,
		.data = data,
		.len = len,
		.ack = (options & TX_OPTION_ACK) != 0,
		.route = routed && (options & TX_OPTION_AUTO_ROUTE) != 0,
		.explore = routed && (options & TX_OPTION_EXPLORE) != 0,
		.cancel = &tx_abort,
		.report = &report,
	};
	uint8_t payload[2 + REPORT_LEN] = {session};
	int ret;

	atomic_clear(&tx_abort);
	ret = zwave_nwk_send_tx(&nwk, &tx);
	/* A frame without an ACK tells nothing of the node. */
	payload[1] = tx.ack ? tx_status(dst, ret) : ret == 0 ? TX_OK : TX_FAIL;
	put_report(&payload[2], &report, k_uptime_get_32() - start, is_lr(dst));
	if (session != 0) {
		notify(cmd, payload, tx_reports ? sizeof(payload) : 2);
	}
}

/** Network layer callback: have the host encrypt a network command and send it. */
static int on_nwk_secure_send(struct zwave_nwk *n, uint16_t dst, const uint8_t *data, uint8_t len)
{
	static uint8_t session;
	uint8_t payload[SAPI_MAX_PAYLOAD] = {0};
	size_t head = put_id(payload, dst);
	const size_t tail = 3;

	ARG_UNUSED(n);

	if (len < 2 || head + 1 + len + tail > sizeof(payload)) {
		return -EINVAL;
	}
	payload[head++] = len;
	memcpy(&payload[head], data, len);
	/* No metadata: nothing here waits for what the host sends. */
	if (data[1] < BITS_PER_BYTE * sizeof(uint64_t) &&
	    (SUPERVISED_COMMANDS & BIT64(data[1])) != 0) {
		payload[head + len + 1] = ENCRYPT_SUPERVISED;
	}
	session = session == UINT8_MAX ? 1 : session + 1;
	payload[head + len + 2] = session;
	notify(CMD_REQUEST_ENCRYPTION, payload, head + len + tail);

	return 0;
}

/**
 * The channel of Long Range in an RF Region: the chosen one, else B in Europe and A elsewhere.
 * EN 300 220 lets 864 MHz (A) be used 0.1 % of the time, and 866 MHz (B) 1 %.
 */
static uint8_t lr_channel_of(uint8_t code)
{
	if (radio_config.lr_channel != LR_CHANNEL_NONE) {
		return radio_config.lr_channel;
	}

	return code == REGION_EU_LR ? LR_CHANNEL_B : LR_CHANNEL_A;
}

/** The frequency plan of an RF Region; -ENOENT if there is none. */
static int find_region(uint8_t code)
{
	if (code == REGION_DEFAULT) {
		code = REGION_EU;
	}
	ARRAY_FOR_EACH(regions, i) {
		if (regions[i].code == code) {
			return regions[i].lr_b != 0 && lr_channel_of(code) == LR_CHANNEL_B
				       ? regions[i].lr_b
				       : regions[i].region;
		}
	}

	return -ENOENT;
}

/** A channel of the radio as the host counts them: that of Long Range is one of its own. */
static uint8_t host_channel(uint8_t radio_channel)
{
	return zwave_ctl_has_lr(&ctl) && radio_channel == LR_RADIO_CHANNEL ? LR_HOST_CHANNEL
									   : radio_channel;
}

/** Start the radio and the network as they are stored; both are stopped. */
static int start_network(void)
{
	int ret = zwave_mac_set_region(&nwk.mac, find_region(radio_config.region));

	if (ret != 0) {
		return ret;
	}
	zwave_mac_set_tx_power(
		&nwk.mac, DIV_ROUND_CLOSEST(radio_config.normal - radio_config.measured, DECI));
	zwave_mac_set_lr_tx_power(
		&nwk.mac, DIV_ROUND_CLOSEST(radio_config.lr_max - radio_config.measured, DECI));

	return zwave_ctl_start(&ctl);
}

/** Tell the host that the module is up. */
static void notify_started(uint8_t reason)
{
	uint8_t payload[6 + ZWAVE_NWK_MAX_NIF_CCS + 1] = {
		reason,
		false, /* no watchdog */
		OPTION_LISTENING,
		node_info.generic,
		node_info.specific,
		node_info.cmd_classes_len,
	};

	memcpy(&payload[6], node_ccs, node_info.cmd_classes_len);
	/* Supported protocols: bit 0 is Long Range. */
	payload[6 + node_info.cmd_classes_len] = zwave_ctl_has_lr(&ctl);
	notify(CMD_API_STARTED, payload, 6 + node_info.cmd_classes_len + 1);
}

static void get_init_data(const uint8_t *p, uint8_t len)
{
	uint8_t res[3 + ZWAVE_NWK_NODE_MASK_SIZE + 2] = {API_VERSION, 0, ZWAVE_NWK_NODE_MASK_SIZE};
	struct zwave_ctl_role role;

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	zwave_ctl_get_role(&ctl, &role);
	if (!role.primary) {
		res[1] |= API_CAP_SECONDARY;
	}
	if (role.sis && role.suc_id == zwave_nwk_node_id(&nwk)) {
		res[1] |= API_CAP_SIS;
	}
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		mask_write(&res[3], id, zwave_ctl_node(&ctl, id, NULL) == 0);
	}
	res[sizeof(res) - 2] = CHIP_TYPE;
	res[sizeof(res) - 1] = CHIP_VERSION;
	respond(CMD_GET_INIT_DATA, res, sizeof(res));
}

/** Request: device options, Generic and Specific Device Class, length, Command Classes. */
static void set_node_info(const uint8_t *p, uint8_t len)
{
	if (p[3] > sizeof(node_ccs) || len < 4 + p[3]) {
		LOG_WRN("bad Command Class list");
		return;
	}
	/* No frame may go out with a list half written. */
	node_info.cmd_classes_len = 0;
	node_info.generic = p[1];
	node_info.specific = p[2];
	memcpy(node_ccs, &p[4], p[3]);
	node_info.cmd_classes_len = p[3];
}

static void get_controller_capabilities(const uint8_t *p, uint8_t len)
{
	const uint8_t own = zwave_nwk_node_id(&nwk);
	struct zwave_ctl_role role;
	uint8_t caps = zwave_ctl_next_lr_node(&ctl, 0) == 0 ? CTL_CAP_NO_NODES : 0;

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	zwave_ctl_get_role(&ctl, &role);
	caps |= role.formed ? CTL_CAP_ORIGINAL_PRIMARY : CTL_CAP_OTHER_NETWORK;
	caps |= role.primary ? 0 : CTL_CAP_SECONDARY;
	caps |= role.sis ? CTL_CAP_SIS_PRESENT : 0;
	caps |= role.suc_id != ZWAVE_NODE_ID_UNINIT && role.suc_id == own ? CTL_CAP_SUC : 0;
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		if (id != own && zwave_ctl_node(&ctl, id, NULL) == 0) {
			caps &= ~CTL_CAP_NO_NODES;
		}
	}
	respond_byte(CMD_GET_CONTROLLER_CAPABILITIES, caps);
}

/** Start anew, after a time for the UART. */
static void restart(k_timeout_t delay)
{
	k_sleep(delay);
#ifdef CONFIG_REBOOT
	sys_reboot(SYS_REBOOT_COLD);
#else
	/* What a reset would end; the network is stored as it is. */
	(void)zwave_ctl_add_node(&ctl, ZWAVE_CTL_OFF);
	(void)zwave_ctl_remove_node(&ctl, ZWAVE_CTL_OFF);
	(void)zwave_ctl_smart_start(&ctl, false);
	(void)zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_OFF);
	mode.session = 0;
	tx_reports = false;
	(void)zwave_mac_stop(&nwk.mac);
	/* The region may be another, with other data rates. */
	memset(nwk.last_rate, 0, sizeof(nwk.last_rate));
	if (start_network() != 0) {
		LOG_ERR("cannot start again");
	}
	notify_started(WAKE_UP_SOFT_RESET);
#endif
}

static void soft_reset(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

	restart(RESET_DELAY);
}

static void get_protocol_version(const uint8_t *p, uint8_t len)
{
	/* Build number: none. */
	static const uint8_t res[] = {
		PROTOCOL_TYPE_ZWAVE,
		CONFIG_ZWAVE_SERIAL_API_VERSION_MAJOR,
		CONFIG_ZWAVE_SERIAL_API_VERSION_MINOR,
		CONFIG_ZWAVE_SERIAL_API_VERSION_PATCH,
		0,
		0,
	};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	respond(CMD_GET_PROTOCOL_VERSION, res, sizeof(res));
}

/** Answer which Setup sub commands there are. */
static void setup_supported(void)
{
	static const uint8_t cmds[] = {
		SETUP_GET_SUPPORTED,      SETUP_SET_TX_REPORT,   SETUP_SET_POWER,
		SETUP_GET_POWER,          SETUP_GET_MAX_PAYLOAD, SETUP_SET_POWER_16,
		SETUP_GET_POWER_16,       SETUP_GET_REGIONS,     SETUP_GET_REGION_INFO,
		SETUP_GET_REGION,         SETUP_SET_REGION,      SETUP_SET_LR_POWER,
		SETUP_GET_LR_POWER,       SETUP_SET_LR_MAX_ID,   SETUP_GET_LR_MAX_ID,
		SETUP_GET_LR_MAX_PAYLOAD, SETUP_SET_ID_TYPE,
	};
	/* Those that are one bit, then all as a bitmask that starts at sub command 1. */
	uint8_t res[2 + DIV_ROUND_UP(SETUP_LAST, BITS_PER_BYTE)] = {SETUP_GET_SUPPORTED};

	ARRAY_FOR_EACH(cmds, i) {
		if (IS_POWER_OF_TWO(cmds[i])) {
			res[1] |= cmds[i];
		}
		mask_write(&res[2], cmds[i], true);
	}
	respond(CMD_SETUP, res, sizeof(res));
}

/** Store what the host chose; returns whether it could. */
static bool save_config(void)
{
	return settings_save_one(RADIO_CONFIG_KEY, &radio_config, sizeof(radio_config)) == 0;
}

/** Store the transmit power; returns whether it could. */
static bool set_power(int16_t normal, int16_t measured)
{
	if (!IN_RANGE(normal - measured, POWER_MIN_DECI_DBM, POWER_MAX_DECI_DBM)) {
		return false;
	}
	radio_config.normal = normal;
	radio_config.measured = measured;

	return save_config();
}

/** Store the highest one in Long Range; returns whether it could. */
static bool set_lr_power(int16_t max)
{
	if (!IN_RANGE(max, LR_POWER_MIN_DECI_DBM, LR_POWER_MAX_DECI_DBM)) {
		return false;
	}
	radio_config.lr_max = max;

	return save_config();
}

/** Store the NodeID Base Type, 8 bits if it is not one; returns whether it is, and could. */
static bool set_id_type(uint8_t type)
{
	const bool valid = type == ID_TYPE_8_BIT || type == ID_TYPE_16_BIT;

	radio_config.id_type = valid ? type : ID_TYPE_8_BIT;

	return save_config() && valid;
}

/** Store the RF Region; returns whether it could. */
static bool set_region(uint8_t code)
{
	if (find_region(code) < 0) {
		return false;
	}
	radio_config.region = code;

	return save_config();
}

/** Request: sub command and its fields. */
static void setup(const uint8_t *p, uint8_t len)
{
	uint8_t res[2 + ARRAY_SIZE(regions)] = {p[0]};
	/* Of the request, by sub command. */
	const uint8_t need = p[0] == SETUP_SET_POWER_16 ? 5
			     : p[0] == SETUP_SET_POWER || p[0] == SETUP_SET_LR_POWER ||
					     p[0] == SETUP_SET_LR_MAX_ID
				     ? 3
			     : p[0] == SETUP_SET_TX_REPORT || p[0] == SETUP_GET_REGION_INFO ||
					     p[0] == SETUP_SET_REGION || p[0] == SETUP_SET_ID_TYPE
				     ? 2
				     : 1;
	size_t res_len = 2;

	if (len < need) {
		LOG_WRN("Setup 0x%02x is too short", p[0]);
		return;
	}
	switch (p[0]) {
	case SETUP_GET_SUPPORTED:
		setup_supported();
		return;
	case SETUP_SET_TX_REPORT:
		tx_reports = p[1] != 0;
		res[1] = STATUS_OK;
		break;
	case SETUP_SET_POWER:
		res[1] = set_power((int8_t)p[1], (int8_t)p[2]);
		break;
	case SETUP_GET_POWER:
		res[1] = (uint8_t)CLAMP(radio_config.normal, INT8_MIN, INT8_MAX);
		res[2] = (uint8_t)CLAMP(radio_config.measured, INT8_MIN, INT8_MAX);
		res_len = 3;
		break;
	case SETUP_GET_MAX_PAYLOAD:
		res[1] = MAX_PAYLOAD;
		break;
	case SETUP_SET_POWER_16:
		res[1] = set_power((int16_t)sys_get_be16(&p[1]), (int16_t)sys_get_be16(&p[3]));
		break;
	case SETUP_GET_POWER_16:
		sys_put_be16((uint16_t)radio_config.normal, &res[1]);
		sys_put_be16((uint16_t)radio_config.measured, &res[3]);
		res_len = 5;
		break;
	case SETUP_SET_LR_POWER:
		res[1] = set_lr_power((int16_t)sys_get_be16(&p[1]));
		break;
	case SETUP_GET_LR_POWER:
		sys_put_be16((uint16_t)radio_config.lr_max, &res[1]);
		res_len = 3;
		break;
	case SETUP_SET_LR_MAX_ID:
		res[1] = zwave_ctl_set_lr_max_id(&ctl, sys_get_be16(&p[1])) == 0;
		break;
	case SETUP_GET_LR_MAX_ID:
		sys_put_be16(zwave_ctl_lr_max_id(&ctl), &res[1]);
		sys_put_be16(ZWAVE_NODE_ID_LR_MAX, &res[3]);
		res_len = 5;
		break;
	case SETUP_GET_LR_MAX_PAYLOAD:
		res[1] = LR_MAX_PAYLOAD;
		break;
	case SETUP_SET_ID_TYPE:
		res[1] = set_id_type(p[1]);
		break;
	case SETUP_GET_REGIONS:
		res[1] = ARRAY_SIZE(regions);
		ARRAY_FOR_EACH(regions, i) {
			res[2 + i] = regions[i].code;
		}
		res_len = 2 + ARRAY_SIZE(regions);
		break;
	case SETUP_GET_REGION_INFO:
		res[1] = REGION_UNKNOWN;
		ARRAY_FOR_EACH(regions, i) {
			if (regions[i].code == (p[1] == REGION_DEFAULT ? REGION_EU : p[1])) {
				res[1] = p[1];
				res[2] = REGION_MODE_ZWAVE |
					 (regions[i].lr_b != 0 ? REGION_MODE_LR : 0);
				res[3] = regions[i].includes;
			}
		}
		res_len = 4;
		break;
	case SETUP_GET_REGION:
		res[1] = radio_config.region;
		break;
	case SETUP_SET_REGION:
		res[1] = set_region(p[1]);
		break;
	default:
		res[0] = SETUP_UNSUPPORTED;
		res[1] = p[0];
		break;
	}
	respond(CMD_SETUP, res, res_len);
}

/** Request: destination, length, data, Tx options, session. */
static void send_data(const uint8_t *p, uint8_t len)
{
	const uint16_t dst = sys_get_be16(p);
	const uint8_t data_len = p[2];
	const uint8_t *data = &p[3];

	if (data_len == 0 || data_len > (is_lr(dst) ? LR_MAX_PAYLOAD : MAX_PAYLOAD) ||
	    len < 3 + data_len + 2) {
		respond_byte(CMD_SEND_DATA, STATUS_FAIL);
		return;
	}
	respond_byte(CMD_SEND_DATA, STATUS_OK);
	transmit(CMD_SEND_DATA, dst, data, data_len, data[data_len], data[data_len + 1]);
}

/** Request: number of destinations and their NodeIDs, length, data, Tx options, session. */
static void send_data_multicast(const uint8_t *p, uint8_t len)
{
	uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE] = {0};
	const uint8_t count = p[0];
	const uint8_t id_len = wide_ids() ? sizeof(uint16_t) : 1;
	const size_t length_at = 1 + count * id_len;
	const uint8_t *data = &p[length_at + 1];
	uint8_t data_len;
	bool classic = false;
	int ret = 0;

	for (size_t i = 1; i < length_at && i + id_len <= len; i += id_len) {
		if (IN_RANGE(take_id(&p[i]), 1, ZWAVE_NODE_ID_MAX)) {
			mask_write(mask, take_id(&p[i]), true);
			classic = true;
		}
	}
	data_len = len > length_at ? p[length_at] : 0;
	if (count == 0 || data_len == 0 || data_len > MAX_PAYLOAD ||
	    len < length_at + 1 + data_len + 2) {
		respond_byte(CMD_SEND_DATA_MULTICAST, STATUS_FAIL);
		return;
	}
	respond_byte(CMD_SEND_DATA_MULTICAST, STATUS_OK);
	atomic_clear(&tx_abort);
	if (classic) {
		ret = zwave_nwk_send_tx(&nwk, &(const struct zwave_nwk_tx){
						      .mcast_mask = mask,
						      .data = data,
						      .len = data_len,
						      .cancel = &tx_abort,
					      });
	}
	/* Long Range has no multicast (5009): its nodes get the frame one by one. */
	for (size_t i = 1; i < length_at; i += id_len) {
		const uint16_t dst = take_id(&p[i]);

		if (is_lr(dst)) {
			const int err = zwave_nwk_send_tx(&nwk, &(const struct zwave_nwk_tx){
									.dst = dst,
									.data = data,
									.len = data_len,
									.ack = true,
									.cancel = &tx_abort,
								});

			ret = ret != 0 ? ret : err;
		}
	}
	call_back(CMD_SEND_DATA_MULTICAST, data[data_len + 1], ret == 0 ? TX_OK : TX_FAIL);
}

void sapi_abort(void)
{
	atomic_set(&tx_abort, true);
}

/** Request: destination, Tx options, session. */
static void send_nop(const uint8_t *p, uint8_t len)
{
	/* No Operation, of the classic network or of Long Range (5006 clause 6.3.1.1). */
	static const uint8_t nop[] = {0x00};
	static const uint8_t lr_nop[] = {0x04, 0x00};
	const uint16_t dst = sys_get_be16(p);
	const bool lr = is_lr(dst);

	ARG_UNUSED(len);

	respond_byte(CMD_SEND_NOP, STATUS_OK);
	transmit(CMD_SEND_NOP, dst, lr ? lr_nop : nop, lr ? sizeof(lr_nop) : sizeof(nop), p[2],
		 p[3]);
}

/** Request: destination, Tx options, session. */
static void send_node_info(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_SEND_NODE_INFO, STATUS_OK);
	call_back(CMD_SEND_NODE_INFO, p[3],
		  zwave_nwk_send_node_info(&nwk, sys_get_be16(p)) == 0 ? TX_OK : TX_FAIL);
}

/** Request: NodeID, by how many dB to lower the power, session. */
static void send_test_frame(const uint8_t *p, uint8_t len)
{
	const uint16_t dst = sys_get_be16(p);

	ARG_UNUSED(len);

	if (p[2] > TEST_DAMPING_MAX) {
		respond_byte(CMD_SEND_TEST_FRAME, STATUS_FAIL);
		return;
	}
	respond_byte(CMD_SEND_TEST_FRAME, STATUS_OK);
	call_back(CMD_SEND_TEST_FRAME, p[3],
		  tx_status(dst, zwave_nwk_send_test(&nwk, dst, p[2], true)));
}

/** Request: destination, length, data, length of metadata, metadata, session. */
static void send_protocol_data(const uint8_t *p, uint8_t len)
{
	const uint8_t data_len = p[2];
	const size_t meta_at = 3 + data_len;

	if (data_len == 0 || len <= meta_at || len < meta_at + 1 + p[meta_at] + 1) {
		respond_byte(CMD_SEND_PROTOCOL_DATA, STATUS_FAIL);
		return;
	}
	respond_byte(CMD_SEND_PROTOCOL_DATA, STATUS_OK);
	transmit(CMD_SEND_PROTOCOL_DATA, sys_get_be16(p), &p[3], data_len, TX_OPTIONS_ALL,
		 p[meta_at + 1 + p[meta_at]]);
}

/** Request: source, the key it was encrypted with, length, a network command. */
static void transfer_protocol_cc(const uint8_t *p, uint8_t len)
{
	bool ok;

	/* What the command leads to comes after the response. */
	k_sched_lock();
	/* A node with NLS says nothing in the clear; that the key is its highest, the host knows.
	 */
	ok = len >= 4 + p[3] && p[2] != 0 &&
	     zwave_nwk_secure_rx_queue(&nwk, sys_get_be16(p), &p[4], p[3]) == 0;
	respond_byte(CMD_TRANSFER_PROTOCOL_CC, ok ? STATUS_OK : STATUS_FAIL);
	k_sched_unlock();
}

/** Request: NodeID. */
static void enable_nls(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_ENABLE_NLS,
		     zwave_ctl_enable_nls(&ctl, sys_get_be16(p)) == 0 ? STATUS_OK : STATUS_FAIL);
}

/** Request: NodeID. */
static void get_nls_state(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	const bool own = node_id == zwave_nwk_node_id(&nwk);
	bool on = false;

	ARG_UNUSED(len);

	/* Of the module: whether any node has it. */
	for (int id = own ? 1 : node_id; id <= (own ? ZWAVE_NODE_ID_MAX : node_id); id++) {
		on = on || zwave_ctl_nls(&ctl, id);
	}
	/* shortcut: the module does not know that a node could, only that the host turned it on. */
	respond(CMD_GET_NLS_STATE, (const uint8_t[]){own || on, on}, 2);
}

/** Request: whether to receive. */
static void set_receive_mode(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_SET_RECEIVE_MODE,
		     zwave_mac_receive(&nwk.mac, p[0] != 0) == 0 ? STATUS_OK : STATUS_FAIL);
}

/** Request: time to wait for an ACK and for the rest of a frame, in units of 10 ms. */
static void set_timeouts(const uint8_t *p, uint8_t len)
{
	uint8_t old[2] = {p[0], p[1]};

	ARG_UNUSED(len);

	sapi_link_set_timeouts(&old[0], &old[1]);
	respond(CMD_SET_TIMEOUTS, old, sizeof(old));
}

static void clear_tx_timers(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

	(void)zwave_radio_tx_time(config->radio, NULL);
}

static void get_tx_timers(const uint8_t *p, uint8_t len)
{
	uint32_t ms[ZWAVE_RADIO_MAX_CHANNELS] = {0};
	/* The last channels are of Long Range. */
	uint8_t res[TIMER_CHANNELS * sizeof(uint32_t)] = {0};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	(void)zwave_radio_tx_time(config->radio, ms);
	ARRAY_FOR_EACH(ms, i) {
		sys_put_be32(ms[i], &res[host_channel(i) * sizeof(uint32_t)]);
	}
	respond(CMD_GET_TX_TIMERS, res, sizeof(res));
}

static void get_background_rssi(const uint8_t *p, uint8_t len)
{
	uint8_t res[RSSI_CHANNELS];

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	memset(res, DBM_UNKNOWN, sizeof(res));
	for (uint8_t i = 0; i < ZWAVE_RADIO_MAX_CHANNELS; i++) {
		int8_t dbm;

		if (zwave_radio_get_rssi(config->radio, i, &dbm) == 0) {
			res[host_channel(i)] = (uint8_t)dbm;
		}
	}
	respond(CMD_GET_BACKGROUND_RSSI, res, sizeof(res));
}

/** Request: channel, RSSI from which on it is busy. */
static void set_lbt_threshold(const uint8_t *p, uint8_t len)
{
	const int8_t dbm = (int8_t)p[1];
	uint8_t ch = 0;

	ARG_UNUSED(len);

	while (ch < ZWAVE_RADIO_MAX_CHANNELS && host_channel(ch) != p[0]) {
		ch++;
	}
	respond_byte(CMD_SET_LBT_THRESHOLD,
		     dbm < RSSI_RESERVED && ch < ZWAVE_RADIO_MAX_CHANNELS &&
				     zwave_radio_set_cca_threshold(config->radio, ch, dbm) == 0
			     ? STATUS_OK
			     : STATUS_FAIL);
}

/** Request: most calculated routes to try. */
static void set_max_routing_attempts(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	zwave_nwk_set_max_calculated(&nwk, p[0]);
	respond_byte(CMD_SET_MAX_ROUTING_ATTEMPTS, STATUS_OK);
}

/** Request: whether to keep the last working routes. It has no response. */
static void lock_last_routes(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	zwave_nwk_lock_last_routes(&nwk, p[0] == 0);
}

static void get_protocol_status(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

	respond_byte(CMD_GET_PROTOCOL_STATUS,
		     zwave_ctl_is_serving(&ctl) ? PROTOCOL_SUC : PROTOCOL_IDLE);
}

/** Request: offset, in units of @ref LR_NODES_STEP bytes. */
static void get_lr_nodes(const uint8_t *p, uint8_t len)
{
	uint8_t res[3 + LR_NODES_STEP] = {false, p[0], 0};
	const uint32_t first = ZWAVE_NODE_ID_LR_MIN + p[0] * LR_NODES_STEP * BITS_PER_BYTE;
	uint16_t id = first > ZWAVE_NODE_ID_LR_MAX ? 0 : zwave_ctl_next_lr_node(&ctl, first - 1);

	ARG_UNUSED(len);

	while (id != 0 && id - first < LR_NODES_STEP * BITS_PER_BYTE) {
		/* Bit 0 of the first byte is the first of them. */
		mask_write(&res[3], id - first + 1, true);
		res[2] = (id - first) / BITS_PER_BYTE + 1;
		id = zwave_ctl_next_lr_node(&ctl, id);
	}
	res[0] = id != 0;
	respond(CMD_GET_LR_NODES, res, 3 + res[2]);
}

static void get_lr_channel(const uint8_t *p, uint8_t len)
{
	/* The second byte stays 0: the module does not choose the channel by itself. */
	uint8_t res[] = {LR_CHANNEL_NONE, 0};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	ARRAY_FOR_EACH(regions, i) {
		if (zwave_ctl_has_lr(&ctl) && regions[i].lr_b != 0) {
			if (regions[i].region == nwk.mac.region) {
				res[0] = LR_CHANNEL_A;
			} else if (regions[i].lr_b == nwk.mac.region) {
				res[0] = LR_CHANNEL_B;
			}
		}
	}
	respond(CMD_GET_LR_CHANNEL, res, sizeof(res));
}

/** Request: channel; in force at once, if the region has Long Range. */
static void set_lr_channel(const uint8_t *p, uint8_t len)
{
	bool ok = p[0] == LR_CHANNEL_A || p[0] == LR_CHANNEL_B;

	ARG_UNUSED(len);

	if (ok) {
		radio_config.lr_channel = p[0];
		ok = save_config();
	}
	if (ok && zwave_ctl_has_lr(&ctl)) {
		/* By the plan that runs: another region is for the next start. */
		ARRAY_FOR_EACH(regions, i) {
			if (regions[i].lr_b != 0 && (regions[i].region == nwk.mac.region ||
						     regions[i].lr_b == nwk.mac.region)) {
				ok = zwave_nwk_change_region(
					     &nwk, p[0] == LR_CHANNEL_B ? regions[i].lr_b
									: regions[i].region) == 0;
				break;
			}
		}
	}
	respond_byte(CMD_SET_LR_CHANNEL, ok ? STATUS_OK : STATUS_FAIL);
}

static void shutdown(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

	respond_byte(CMD_SHUTDOWN, zwave_mac_stop(&nwk.mac) == 0 ? STATUS_OK : STATUS_FAIL);
}

static void get_manufacturer_info(const uint8_t *p, uint8_t len)
{
	/* Of the hardware, the protocol and the Host API; then the length of chip info: none. */
	uint8_t res[3 * sizeof(uint16_t) + 1] = {0};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	for (int i = 0; i < 3; i++) {
		sys_put_be16(config->manufacturer_id, &res[i * sizeof(uint16_t)]);
	}
	respond(CMD_GET_MANUFACTURER_INFO, res, sizeof(res));
}

#ifdef CONFIG_ZWAVE_SERIAL_API_AES
/** Request: key, block. */
static void encrypt_aes(const uint8_t *p, uint8_t len)
{
	psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
	psa_key_id_t key;
	uint8_t res[AES_LEN] = {0};
	size_t res_len;
	psa_status_t status;

	ARG_UNUSED(len);

	psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT);
	psa_set_key_algorithm(&attributes, PSA_ALG_ECB_NO_PADDING);
	psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
	status = psa_crypto_init();
	if (status == PSA_SUCCESS) {
		status = psa_import_key(&attributes, p, AES_LEN, &key);
	}
	if (status == PSA_SUCCESS) {
		status = psa_cipher_encrypt(key, PSA_ALG_ECB_NO_PADDING, &p[AES_LEN], AES_LEN, res,
					    sizeof(res), &res_len);
		(void)psa_destroy_key(key);
	}
	if (status != PSA_SUCCESS) {
		/* The answer has no status: without one, the host sees a timeout. */
		LOG_ERR("AES failed: %d", (int)status);
		return;
	}
	respond(CMD_ENCRYPT_AES, res, sizeof(res));
}
#endif /* CONFIG_ZWAVE_SERIAL_API_AES */

#ifdef CONFIG_ZWAVE_SERIAL_API_WATCHDOG
static const struct device *const watchdog = DEVICE_DT_GET(DT_ALIAS(watchdog0));
static int watchdog_channel;

/** Feed it: this queue and what it needs still run. */
static void watchdog_fn(struct k_work *work)
{
	(void)wdt_feed(watchdog, watchdog_channel);
	k_work_schedule(k_work_delayable_from_work(work),
			K_MSEC(CONFIG_ZWAVE_SERIAL_API_WATCHDOG_MS / 4));
}

static K_WORK_DELAYABLE_DEFINE(watchdog_work, watchdog_fn);

/** It has no response. */
static void start_watchdog(const uint8_t *p, uint8_t len)
{
	const struct wdt_timeout_cfg cfg = {
		.window.max = CONFIG_ZWAVE_SERIAL_API_WATCHDOG_MS,
		.flags = WDT_FLAG_RESET_SOC,
	};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	if (k_work_delayable_is_pending(&watchdog_work)) {
		return;
	}
	watchdog_channel = wdt_install_timeout(watchdog, &cfg);
	if (watchdog_channel < 0 || wdt_setup(watchdog, WDT_OPT_PAUSE_HALTED_BY_DBG) != 0) {
		LOG_ERR("no watchdog");
		return;
	}
	k_work_schedule(&watchdog_work, K_NO_WAIT);
}

/** It has no response. */
static void stop_watchdog(const uint8_t *p, uint8_t len)
{
	struct k_work_sync sync;

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	if (k_work_cancel_delayable_sync(&watchdog_work, &sync)) {
		(void)wdt_disable(watchdog);
	}
}
#endif /* CONFIG_ZWAVE_SERIAL_API_WATCHDOG */

static void get_library_version(const uint8_t *p, uint8_t len)
{
	uint8_t res[LIBRARY_VERSION_LEN + 1] = {0};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	/* The NUL after a text that fills the field is overwritten by the type. */
	snprintf((char *)res, sizeof(res), "Z-Wave %u.%02u", CONFIG_ZWAVE_SERIAL_API_VERSION_MAJOR,
		 CONFIG_ZWAVE_SERIAL_API_VERSION_MINOR);
	res[LIBRARY_VERSION_LEN] = LIBRARY_STATIC_CONTROLLER;
	respond(CMD_GET_LIBRARY_VERSION, res, sizeof(res));
}

static void get_network_ids(const uint8_t *p, uint8_t len)
{
	uint8_t res[sizeof(uint32_t) + sizeof(uint16_t)];

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	sys_put_be32(zwave_nwk_home_id(&nwk), res);
	respond(CMD_GET_NETWORK_IDS, res,
		sizeof(uint32_t) + put_id(&res[sizeof(uint32_t)], zwave_nwk_node_id(&nwk)));
}

/** Request: NodeID. */
static void get_node_protocol_info(const uint8_t *p, uint8_t len)
{
	struct zwave_ctl_node node;
	uint8_t res[sizeof(node.capability) + 3] = {0};

	ARG_UNUSED(len);

	if (zwave_ctl_node(&ctl, sys_get_be16(p), &node) == 0) {
		memcpy(res, node.capability, sizeof(node.capability));
		res[sizeof(node.capability)] = basic_class(&node);
		res[sizeof(node.capability) + 1] = node.generic;
		res[sizeof(node.capability) + 2] = node.specific;
	}
	respond(CMD_GET_NODE_PROTOCOL_INFO, res, sizeof(res));
}

/** Request: session. */
static void set_default(const uint8_t *p, uint8_t len)
{
	int ret = zwave_ctl_reset(&ctl);

	ARG_UNUSED(len);

	if (ret != 0) {
		/* The callback has no status: without one, the host sees a timeout. */
		LOG_ERR("reset to defaults failed: %d", ret);
		return;
	}
	mode.session = 0;
	memset(failed, 0, sizeof(failed));
	if (p[0] != 0) {
		notify(CMD_SET_DEFAULT, p, 1);
	}
}

/** Status for a mode that did not start. */
static enum mode_status mode_error(int err)
{
	return err == -EPERM ? MODE_NOT_PRIMARY : MODE_FAILED;
}

/** Take the session of a mode and tell that it started: a node may be found right away. */
static void start_mode(uint8_t cmd, uint8_t session)
{
	mode.cmd = cmd;
	mode.session = session;
	mode.node_id = ZWAVE_NODE_ID_UNINIT;
	notify_mode(MODE_STARTED, ZWAVE_NODE_ID_UNINIT, NULL);
}

/** Add or Remove Node, or Add Primary Controller. Request: options and mode, session. */
static void run_mode(uint8_t cmd, int (*set)(struct zwave_ctl *ctl, enum zwave_ctl_scope scope),
		     const uint8_t *p)
{
	int ret = -EINVAL;

	switch (p[0] & MODE_MASK) {
	case MODE_ANY:
	case MODE_CONTROLLER:
	case MODE_END_NODE:
	case MODE_EXISTING:
		if (mode.busy || (p[0] & MODE_OPTION_LR) != 0) {
			break;
		}
		start_mode(cmd, p[1]);
		ret = set(&ctl, (p[0] & MODE_OPTION_WIDE) != 0 ? ZWAVE_CTL_WIDE : ZWAVE_CTL_DIRECT);
		if (ret == 0) {
			return;
		}
		break;
	case MODE_STOP:
	case MODE_STOP_REPLICATION:
		ret = set(&ctl, ZWAVE_CTL_OFF);
		if (ret == 0) {
			mode.cmd = cmd;
			mode.session = p[1];
			notify_mode(MODE_DONE, mode.node_id, NULL);
			return;
		}
		break;
	default:
		break;
	}
	if (p[1] != 0) {
		notify_node(cmd, p[1], mode_error(ret), ZWAVE_NODE_ID_UNINIT, NULL);
	}
}

/** Request: options and mode, session, and for one mode the NWI and Auth HomeID. */
static void add_node(const uint8_t *p, uint8_t len)
{
	int ret = -EINVAL;

	switch (p[0] & MODE_MASK) {
	case MODE_SMART_START:
		/* Of both networks: the event tells which one. */
		ret = zwave_ctl_smart_start(&ctl, true);
		break;
	case MODE_SMART_START_ADD:
		if (mode.busy || len < SMART_START_LEN) {
			break;
		}
		start_mode(CMD_ADD_NODE, p[1]);
		ret = zwave_ctl_smart_start_add(&ctl, sys_get_be32(&p[SMART_START_NWI]),
						sys_get_be32(&p[SMART_START_AUTH]),
						(p[0] & MODE_OPTION_LR) != 0);
		if (ret == 0) {
			return;
		}
		break;
	case MODE_STOP:
	case MODE_STOP_REPLICATION:
		(void)zwave_ctl_smart_start(&ctl, false);
		__fallthrough;
	default:
		run_mode(CMD_ADD_NODE, zwave_ctl_add_node, p);
		return;
	}
	if (p[1] != 0) {
		notify_node(CMD_ADD_NODE, p[1], ret == 0 ? MODE_STARTED : mode_error(ret),
			    ZWAVE_NODE_ID_UNINIT, NULL);
	}
}

/** Remove @ref specific_id alone. */
static int remove_specific(struct zwave_ctl *c, enum zwave_ctl_scope scope)
{
	return zwave_ctl_remove_specific(c, scope, specific_id);
}

/** Request: options and mode, NodeID, session. */
static void remove_specific_node(const uint8_t *p, uint8_t len)
{
	const uint8_t mode_and_session[] = {p[0], p[3]};

	ARG_UNUSED(len);

	specific_id = sys_get_be16(&p[1]);
	run_mode(CMD_REMOVE_SPECIFIC_NODE, remove_specific, mode_and_session);
}

/** Request: options and mode, session. */
static void create_primary(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	run_mode(CMD_CREATE_PRIMARY, zwave_ctl_create_primary, p);
}

/** Request: options and mode, session. */
static void add_primary(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	run_mode(CMD_ADD_PRIMARY, zwave_ctl_shift_primary, p);
}

static void remove_node(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	run_mode(CMD_REMOVE_NODE, zwave_ctl_remove_node, p);
}

static void get_suc_node_id(const uint8_t *p, uint8_t len)
{
	struct zwave_ctl_role role;
	uint8_t res[sizeof(uint16_t)];

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	zwave_ctl_get_role(&ctl, &role);
	respond(CMD_GET_SUC_NODE_ID, res, put_id(res, role.suc_id));
}

/** Request: NodeID, whether to be the SUC, Tx options, capabilities, session. */
static void set_suc_node_id(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	int ret;

	ARG_UNUSED(len);

	if (is_lr(node_id)) {
		respond_byte(CMD_SET_SUC_NODE_ID, STATUS_FAIL);
		return;
	}
	/* The answer of another controller may come before this thread goes on. */
	suc_session = p[5];
	/* shortcut: a SUC is always a SIS, as 5006 clause 4.5.7.3 has it. */
	ret = zwave_ctl_set_suc(&ctl, node_id, p[2] != 0);
	respond_byte(CMD_SET_SUC_NODE_ID, ret == 0 ? STATUS_OK : STATUS_FAIL);
	if (ret != 0) {
		suc_session = 0;
	} else if (node_id == zwave_nwk_node_id(&nwk)) {
		suc_session = 0;
		call_back(CMD_SET_SUC_NODE_ID, p[5], SUC_SET);
	}
}

/** Request: NodeID, Tx options, session. */
static void send_suc_node_id(const uint8_t *p, uint8_t len)
{
	const uint16_t dst = sys_get_be16(p);

	ARG_UNUSED(len);

	respond_byte(CMD_SEND_SUC_NODE_ID, STATUS_OK);
	call_back(CMD_SEND_SUC_NODE_ID, p[3], tx_status(dst, zwave_ctl_send_suc_id(&ctl, dst)));
}

/** Request: session. */
static void request_network_update(const uint8_t *p, uint8_t len)
{
	int ret;

	ARG_UNUSED(len);

	/* The end comes after this: nothing goes on the air before the radio's thread runs. */
	respond_byte(CMD_REQUEST_NETWORK_UPDATE, STATUS_OK);
	update_session = p[0];
	ret = zwave_ctl_request_update(&ctl);
	if (ret != 0) {
		call_back(CMD_REQUEST_NETWORK_UPDATE, p[0],
			  ret == -EBUSY || ret == -EAGAIN ? UPDATE_WAIT : UPDATE_DISABLED);
	}
}

/** Request: intent, session. */
static void set_learn_mode(const uint8_t *p, uint8_t len)
{
	struct zwave_ctl_role role;
	enum zwave_ctl_learn learn;
	uint8_t session = learn_session;
	int ret;

	ARG_UNUSED(len);

	zwave_ctl_get_role(&ctl, &role);
	switch (p[0]) {
	case LEARN_OFF:
		learn = ZWAVE_CTL_LEARN_OFF;
		break;
	case LEARN_ANY:
		/* The network this controller formed is not one to leave. */
		learn = role.formed ? ZWAVE_CTL_LEARN_JOIN : ZWAVE_CTL_LEARN_LEAVE;
		break;
	case LEARN_JOIN_WIDE_OLD:
	case LEARN_JOIN:
		learn = ZWAVE_CTL_LEARN_JOIN;
		break;
	case LEARN_LEAVE_WIDE_OLD:
	case LEARN_LEAVE:
	case LEARN_LEAVE_WIDE:
		learn = ZWAVE_CTL_LEARN_LEAVE;
		break;
	default:
		respond_byte(CMD_SET_LEARN_MODE, STATUS_FAIL);
		return;
	}
	learn_session = p[1];
	ret = zwave_ctl_learn_mode(&ctl, learn);
	respond_byte(CMD_SET_LEARN_MODE, ret == 0 ? STATUS_OK : STATUS_FAIL);
	if (ret != 0) {
		learn_session = session;
	} else if (learn != ZWAVE_CTL_LEARN_OFF) {
		notify_learn(LEARN_STARTED, ZWAVE_NODE_ID_UNINIT);
	}
}

/** Ask through the repeaters in learn mode. Two commands: for which, learn mode knows. */
static void explore_request(uint8_t cmd)
{
	respond_byte(cmd, zwave_nwk_learn_wide(&nwk) == 0 ? STATUS_OK : STATUS_FAIL);
}

static void explore_inclusion(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

	explore_request(CMD_EXPLORE_INCLUSION);
}

static void explore_exclusion(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

	explore_request(CMD_EXPLORE_EXCLUSION);
}

/** Request: NodeID. The Node Information Frame follows as an Application Update. */
static void request_node_info(const uint8_t *p, uint8_t len)
{
	const uint16_t dst = sys_get_be16(p);

	ARG_UNUSED(len);

	respond_byte(CMD_REQUEST_NODE_INFO, STATUS_OK);
	k_sem_reset(&nif_sem);
	atomic_set(&nif_wanted, dst);
	if (send(dst, is_lr(dst) ? request_nif_lr : request_nif, sizeof(request_nif)) == TX_OK &&
	    k_sem_take(&nif_sem, NIF_TIMEOUT) == 0) {
		return;
	}
	if (atomic_cas(&nif_wanted, dst, 0)) {
		notify_node(CMD_APPLICATION_UPDATE, 0, UPDATE_NIF_FAILED, ZWAVE_NODE_ID_UNINIT,
			    NULL);
	}
}

/** Whether a node did not take the last frame. */
static bool has_failed(uint16_t node_id)
{
	const uint16_t bit = node_id - 1;

	return is_node(node_id) && (failed[bit / BITS_PER_BYTE] & BIT(bit % BITS_PER_BYTE)) != 0;
}

/** Answer Remove or Replace Failed Node. Request: NodeID, session; returns whether to go on. */
static bool failed_node_starts(uint8_t cmd, const uint8_t *p)
{
	struct zwave_ctl_role role;
	const uint16_t node_id = sys_get_be16(p);
	uint8_t status = FAILED_STARTED;

	zwave_ctl_get_role(&ctl, &role);
	if (!role.primary && !role.sis) {
		status |= FAILED_NOT_PRIMARY;
	}
	if (p[2] == 0) {
		status |= FAILED_NO_SESSION;
	}
	if (!has_failed(node_id) || zwave_ctl_node(&ctl, node_id, NULL) != 0) {
		status |= FAILED_NOT_IN_LIST;
	}
	if (mode.busy) {
		status |= FAILED_BUSY;
	}
	respond_byte(cmd, status);

	return status == FAILED_STARTED;
}

/** Request: NodeID, session. */
static void replace_failed_node(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	int ret;

	ARG_UNUSED(len);

	if (!failed_node_starts(CMD_REPLACE_FAILED_NODE, p)) {
		return;
	}
	mode.cmd = CMD_REPLACE_FAILED_NODE;
	mode.session = p[2];
	mode.node_id = ZWAVE_NODE_ID_UNINIT;
	ret = zwave_ctl_replace_failed(&ctl, node_id);
	if (ret == -EADDRINUSE) {
		mask_write(failed, node_id, false);
	}
	call_back(CMD_REPLACE_FAILED_NODE, p[2],
		  ret == 0             ? REPLACE_READY
		  : ret == -EADDRINUSE ? FAILED_NODE_OK
				       : REPLACE_FAILED);
}

/** Request: NodeID, session. */
static void remove_failed_node(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	int ret;

	ARG_UNUSED(len);

	if (!failed_node_starts(CMD_REMOVE_FAILED_NODE, p)) {
		return;
	}
	ret = zwave_ctl_remove_failed(&ctl, node_id);
	if (ret == 0 || ret == -EADDRINUSE) {
		mask_write(failed, node_id, false);
	}
	call_back(CMD_REMOVE_FAILED_NODE, p[2],
		  ret == 0             ? FAILED_REMOVED
		  : ret == -EADDRINUSE ? FAILED_NODE_OK
				       : FAILED_NOT_REMOVED);
}

/** Request: NodeID. */
static void is_failed_node(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_IS_FAILED_NODE, has_failed(sys_get_be16(p)));
}

/** Request: NodeID, destination of the routes, session. */
static void assign_return_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);

	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_RETURN_ROUTE, p[4],
		  tx_status(node_id,
			    zwave_ctl_assign_return_routes(&ctl, node_id, sys_get_be16(&p[2]))));
}

/** Request: NodeID, session. */
static void delete_return_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);

	ARG_UNUSED(len);

	respond_byte(CMD_DELETE_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_DELETE_RETURN_ROUTE, p[2],
		  tx_status(node_id, zwave_ctl_delete_return_routes(&ctl, node_id, false)));
}

/** Take a route from a command: its repeaters, then its data rate. */
static struct zwave_nwk_route get_route(const uint8_t *p)
{
	struct zwave_nwk_route route = {
		.flags = FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, p[ZWAVE_NWK_MAX_REPEATERS]),
	};

	while (route.hops < ZWAVE_NWK_MAX_REPEATERS && p[route.hops] != 0) {
		route.repeaters[route.hops] = p[route.hops];
		route.hops++;
	}

	return route;
}

/** Request: NodeID, destination of the routes, the first route, session. */
static void assign_priority_return_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	const struct zwave_nwk_route route = get_route(&p[4]);

	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_PRIORITY_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_PRIORITY_RETURN_ROUTE, p[4 + ROUTE_LEN],
		  tx_status(node_id, zwave_ctl_assign_priority_return_route(
					     &ctl, node_id, sys_get_be16(&p[2]), &route)));
}

/** Request: NodeID, session. */
static void assign_suc_return_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);

	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_SUC_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_SUC_RETURN_ROUTE, p[2],
		  tx_status(node_id, zwave_ctl_assign_suc_return_routes(&ctl, node_id, NULL)));
}

/** Request: NodeID, the first route, session. */
static void assign_priority_suc_return_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	const struct zwave_nwk_route route = get_route(&p[2]);

	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE, p[2 + ROUTE_LEN],
		  tx_status(node_id, zwave_ctl_assign_suc_return_routes(&ctl, node_id, &route)));
}

/** Request: NodeID, session. */
static void delete_suc_return_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);

	ARG_UNUSED(len);

	respond_byte(CMD_DELETE_SUC_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_DELETE_SUC_RETURN_ROUTE, p[2],
		  tx_status(node_id, zwave_ctl_delete_return_routes(&ctl, node_id, true)));
}

/** Request: NodeID, and the route unless it is to be forgotten. */
static void set_priority_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	uint8_t res[sizeof(node_id) + 1];
	size_t res_len = put_id(res, node_id);
	struct zwave_nwk_route route;
	int ret = -EINVAL;

	if (len == sizeof(node_id)) {
		ret = zwave_ctl_set_priority_route(&ctl, node_id, NULL);
	} else if (len >= sizeof(node_id) + ROUTE_LEN &&
		   p[sizeof(node_id) + ZWAVE_NWK_MAX_REPEATERS] <= ZWAVE_RADIO_RATE_R3 + 1) {
		route = get_route(&p[sizeof(node_id)]);
		ret = zwave_ctl_set_priority_route(&ctl, node_id, &route);
	}
	res[res_len++] = ret == 0 ? STATUS_OK : STATUS_FAIL;
	respond(CMD_SET_PRIORITY_ROUTE, res, res_len);
}

/** Request: NodeID. */
static void get_priority_route(const uint8_t *p, uint8_t len)
{
	const uint16_t node_id = sys_get_be16(p);
	uint8_t res[sizeof(node_id) + 1 + ROUTE_LEN] = {0};
	const size_t kind_at = put_id(res, node_id);
	struct zwave_nwk_route route = {0};

	ARG_UNUSED(len);

	res[kind_at] = ROUTE_NONE;
	if (zwave_ctl_priority_route(&ctl, node_id, &route)) {
		res[kind_at] = ROUTE_PRIORITY;
	} else if (zwave_nwk_last_route(&nwk, node_id, &route)) {
		res[kind_at] = ROUTE_LAST;
	}
	memcpy(&res[kind_at + 1], route.repeaters, route.hops);
	res[kind_at + ROUTE_LEN] = FIELD_GET(ZWAVE_NWK_ROUTE_RATE, route.flags);
	respond(CMD_GET_PRIORITY_ROUTE, res, kind_at + 1 + ROUTE_LEN);
}

/** Have a node look for its neighbours. That has callbacks but no response. */
static void discover(uint8_t cmd, uint16_t node_id, bool fl_only, uint8_t session)
{
	int ret;

	/* The end may come before this thread goes on. */
	k_sched_lock();
	ret = zwave_ctl_update_neighbours(&ctl, node_id, fl_only);
	if (ret == 0) {
		discovery_cmd = cmd;
		discovery_session = session;
	}
	call_back(cmd, session,
		  ret == 0          ? DISCOVERY_STARTED
		  : ret == -ENOTSUP ? DISCOVERY_UNSUPPORTED
				    : DISCOVERY_FAILED);
	k_sched_unlock();
}

/** Request: NodeID, session. */
static void request_neighbor_update(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	discover(CMD_REQUEST_NEIGHBOR_UPDATE, sys_get_be16(p), false, p[2]);
}

/** Request: NodeID, kind of nodes to look for, session. */
static void request_type_neighbor_update(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	discover(CMD_REQUEST_TYPE_NEIGHBOR_UPDATE, sys_get_be16(p), p[2] == TYPE_FL, p[3]);
}

/** Add a route to the answer of @ref get_routing_table. */
static void put_entry(uint8_t *res, uint8_t kind, const struct zwave_nwk_route *route,
		      uint16_t wake_up_ms)
{
	const uint8_t rate = FIELD_GET(ZWAVE_NWK_ROUTE_RATE, route->flags);
	/* A calculated one has none: 40 kbit/s, or 100 kbit/s in the plans with three channels. */
	const uint8_t calculated = (zwave_radio_region_channel(nwk.mac.region, 2)->rates &
				    BIT(ZWAVE_RADIO_RATE_R3)) != 0
					   ? ZWAVE_RADIO_RATE_R3
					   : ZWAVE_RADIO_RATE_R2;
	uint8_t *p = &res[1 + res[0] * ENTRY_LEN];

	p[0] = kind;
	p[1] = FIELD_PREP(ENTRY_SPEED, rate != 0 ? rate - 1 : calculated) |
	       FIELD_PREP(ENTRY_BEAM, wake_up_ms == ZWAVE_MAC_FL_1000MS  ? ENTRY_BEAM_1000MS
				      : wake_up_ms == ZWAVE_MAC_FL_250MS ? ENTRY_BEAM_250MS
									 : 0);
	memcpy(&p[2], route->repeaters, route->hops);
	res[0]++;
}

/** Request: NodeID, of 8 bits (5023 clause 4.4.3.18); zwave-js sends 16 after it chose those. */
static void get_routing_table(const uint8_t *p, uint8_t len)
{
	uint8_t res[1 + (2 + ENTRIES_CALCULATED) * ENTRY_LEN] = {0};
	struct zwave_nwk_route routes[ENTRIES_CALCULATED] = {0};
	struct zwave_ctl_node node;
	const uint16_t node_id = len > 1 ? take_id(p) : p[0];
	uint16_t wake_up_ms;
	uint8_t count;

	if (node_id != zwave_nwk_node_id(&nwk) && zwave_ctl_node(&ctl, node_id, &node) == 0) {
		wake_up_ms = zwave_ctl_node_fl_interval_ms(&node);
		if (zwave_ctl_priority_route(&ctl, node_id, &routes[0])) {
			put_entry(res, ENTRY_PRIORITY, &routes[0], wake_up_ms);
		}
		if (zwave_nwk_last_route(&nwk, node_id, &routes[0])) {
			put_entry(res, ENTRY_LAST, &routes[0], wake_up_ms);
		}
		count = zwave_ctl_routes(&ctl, zwave_nwk_node_id(&nwk), node_id, routes,
					 ARRAY_SIZE(routes));
		for (int i = 0; i < count; i++) {
			put_entry(res, ENTRY_CALCULATED, &routes[i], wake_up_ms);
		}
	}
	respond(CMD_GET_ROUTING_TABLE, res, 1 + res[0] * ENTRY_LEN);
}

/** Restore the routes to a node: number of them, and each as @ref get_routing_table has it. */
static int restore_routes(uint16_t node_id, const uint8_t *p, uint8_t len)
{
	int ret = zwave_ctl_node(&ctl, node_id, NULL);

	if (len < 1 + p[0] * ENTRY_LEN) {
		return -EINVAL;
	}
	for (int i = 0; i < p[0] && ret == 0; i++) {
		const uint8_t *entry = &p[1 + i * ENTRY_LEN];
		/* As the other commands have it. */
		uint8_t raw[ROUTE_LEN];
		struct zwave_nwk_route route;

		memcpy(raw, &entry[2], ZWAVE_NWK_MAX_REPEATERS);
		raw[ZWAVE_NWK_MAX_REPEATERS] = FIELD_GET(ENTRY_SPEED, entry[1]) + 1;
		if (raw[ZWAVE_NWK_MAX_REPEATERS] > ZWAVE_RADIO_RATE_R3 + 1) {
			return -EINVAL;
		}
		route = get_route(raw);
		if (entry[0] == ENTRY_PRIORITY) {
			ret = zwave_ctl_set_priority_route(&ctl, node_id, &route);
		}
		/* The last working routes are not kept over the restart, others are calculated. */
	}

	return ret;
}

/** Request: sub command, its fields, session. */
static void network_restore(const uint8_t *p, uint8_t len)
{
	const uint8_t session = p[len - 1];
	/* Without sub command and session. */
	const uint8_t *data = &p[1];
	const uint8_t data_len = len - 2;
	/* The fields after the NodeID, which three of them have. */
	const size_t at = wide_ids() ? sizeof(uint16_t) : 1;
	struct zwave_ctl_node node = {0};
	uint8_t status = RESTORE_ERROR;

	switch (p[0]) {
	case RESTORE_PREPARE:
		status = RESTORE_OK;
		break;
	case RESTORE_HOME:
		if (data_len >= sizeof(uint32_t) + 1 &&
		    zwave_ctl_restore_home(&ctl, sys_get_be32(data), data[sizeof(uint32_t)]) == 0) {
			status = RESTORE_OK;
		}
		break;
	case RESTORE_NODE:
		if (data_len >= at + RESTORE_NODE_LEN) {
			memcpy(node.capability, &data[at], sizeof(node.capability));
			node.generic = data[at + sizeof(node.capability)];
			node.specific = data[at + sizeof(node.capability) + 1];
			/* shortcut: a portable one is not told apart; it counts for no rule here.
			 */
			node.basic = (node.capability[1] & CAPABILITY_CONTROLLER) != 0
					     ? ZWAVE_NWK_BASIC_STATIC_CONTROLLER
					     : ZWAVE_NWK_BASIC_END_NODE;
			if (zwave_ctl_restore_node(&ctl, take_id(data), &node) == 0) {
				status = RESTORE_OK;
			}
		}
		break;
	case RESTORE_NEIGHBORS:
		if (data_len >= at + ZWAVE_NWK_NODE_MASK_SIZE &&
		    zwave_ctl_restore_neighbours(&ctl, take_id(data), &data[at]) == 0) {
			status = RESTORE_OK;
		}
		break;
	case RESTORE_ROUTES:
		if (data_len > at && restore_routes(take_id(data), &data[at], data_len - at) == 0) {
			status = RESTORE_OK;
		}
		break;
	case RESTORE_FINALIZE:
		/* The highest NodeID and the own neighbours are kept as the nodes come. */
		status = RESTORE_OK;
		break;
	default:
		status = RESTORE_UNSUPPORTED;
		break;
	}
	respond(CMD_NETWORK_RESTORE, (const uint8_t[]){p[0], status}, 2);
	call_back(CMD_NETWORK_RESTORE, session, status);
	if (p[0] == RESTORE_FINALIZE) {
		memset(failed, 0, sizeof(failed));
		restart(CALLBACK_DELAY);
	}
}

#ifdef CONFIG_ZWAVE_SERIAL_API_FIRMWARE_UPDATE
/** The new image. */
static struct {
	/** Into MCUboot's upload slot. */
	struct flash_img_context flash;
	/** Bytes of it received. */
	uint32_t len;
	/** The host announced it. */
	bool prepared;
} firmware;

/** Get ready for an image, from its start. */
static uint8_t firmware_prepare(void)
{
	/* Until the running image is confirmed, the slot has the one that MCUboot would go back to.
	 */
	firmware.len = 0;
	firmware.prepared = boot_is_img_confirmed() && flash_img_init(&firmware.flash) == 0;

	return firmware.prepared ? FIRMWARE_OK : FIRMWARE_NOT_PREPARED;
}

/** Store a chunk: offset, length, data. */
static uint8_t firmware_write(const uint8_t *p, uint8_t len)
{
	const uint32_t offset = len >= FIRMWARE_CHUNK_HDR ? sys_get_be32(p) : UINT32_MAX;
	const uint16_t n = len >= FIRMWARE_CHUNK_HDR ? sys_get_be16(&p[sizeof(offset)]) : 0;

	if (!firmware.prepared) {
		return FIRMWARE_NOT_PREPARED;
	}
	/* shortcut: one chunk after the other; write them anywhere if a host sends them mixed. */
	if (offset != firmware.len || n > len - FIRMWARE_CHUNK_HDR ||
	    flash_img_buffered_write(&firmware.flash, &p[FIRMWARE_CHUNK_HDR], n, false) != 0) {
		return FIRMWARE_TOO_BIG;
	}
	firmware.len += n;

	return FIRMWARE_OK;
}

/**
 * @brief Have MCUboot install the image at the next start.
 *
 * MCUboot checks its hash and signature then, and keeps the running image if they are bad.
 * shortcut: an image for another product with the same key passes; give each a key of its own.
 */
static uint8_t firmware_perform(uint8_t target)
{
	const struct flash_area *fa;
	uint8_t slot = flash_img_get_upload_slot();
	uint32_t magic = 0;

	if (target != FIRMWARE_TARGET_APPLICATION) {
		return target == FIRMWARE_TARGET_BOOTLOADER ? FIRMWARE_NO_BOOTLOADER
							    : FIRMWARE_BAD_TARGET;
	}
	if (!firmware.prepared) {
		return FIRMWARE_NOT_PREPARED;
	}
	firmware.prepared = false;
	if (flash_img_buffered_write(&firmware.flash, NULL, 0, true) != 0) {
		return FIRMWARE_TOO_BIG;
	}
	if (flash_area_open(slot, &fa) != 0) {
		return FIRMWARE_BAD_HEADER;
	}
	(void)flash_area_read(fa, boot_get_image_start_offset(slot), &magic, sizeof(magic));
	flash_area_close(fa);
	if (firmware.len < sizeof(struct image_header) || magic != IMAGE_MAGIC) {
		return FIRMWARE_BAD_HEADER;
	}

	return boot_request_upgrade(BOOT_UPGRADE_TEST) == 0 ? FIRMWARE_OK : FIRMWARE_TOO_BIG;
}

/** Request: sub command, its fields, session. */
static void firmware_update(const uint8_t *p, uint8_t len)
{
	const uint8_t session = p[len - 1];
	uint8_t status = FIRMWARE_UNSUPPORTED;

	switch (p[0]) {
	case FIRMWARE_PREPARE:
		status = firmware_prepare();
		break;
	case FIRMWARE_WRITE:
		status = firmware_write(&p[1], len - 2);
		break;
	case FIRMWARE_PERFORM:
		if (len > 2) {
			status = firmware_perform(p[1]);
		}
		break;
	default:
		break;
	}
	respond(CMD_FIRMWARE_UPDATE, (const uint8_t[]){p[0], status}, 2);
	call_back(CMD_FIRMWARE_UPDATE, session, status);
	if (p[0] == FIRMWARE_PERFORM && status == FIRMWARE_OK) {
		restart(CALLBACK_DELAY);
	}
}

/** Keep a new image that a host gets through to: else MCUboot goes back to the old one. */
static void firmware_confirm(void)
{
	if (!boot_is_img_confirmed() && boot_write_img_confirmed() != 0) {
		LOG_ERR("cannot confirm the new firmware");
	}
}
#endif

/** Request: NodeID, whether to leave out bad links and nodes that do not repeat. */
static void get_neighbors(const uint8_t *p, uint8_t len)
{
	uint8_t res[ZWAVE_NWK_NODE_MASK_SIZE];
	/* 8 bits always (5023 clause 4.4.3.16), but zwave-js sends 16 after it chose those. */
	const bool wide = wide_ids() && len > 3;

	/* shortcut: bad links are not told apart, as nothing measures them yet. */
	zwave_ctl_neighbours(&ctl, wide ? take_id(p) : p[0], p[wide ? 3 : 2] != 0, res);
	respond(CMD_GET_NEIGHBORS, res, sizeof(res));
}

/** The host's callback for what @ref on_nwk_secure_send asked: nothing waits for it. */
static void encryption_done(const uint8_t *p, uint8_t len)
{
	if (len >= 2 && p[1] != TX_OK) {
		LOG_WRN("an encrypted network command was not sent: %u", p[1]);
	}
}

static void get_capabilities(const uint8_t *p, uint8_t len);

/** The commands. */
static const struct {
	/** Its identifier. */
	uint8_t id;
	/** Shortest payload, with NodeIDs of 8 bits; a shorter one is ignored. */
	uint8_t min_len;
	/** Runs it, or NULL for a frame that only the module sends, or that never gets here. */
	void (*run)(const uint8_t *payload, uint8_t len);
	/** How many NodeIDs it has that are as long as the host chose, one after the other... */
	uint8_t ids;
	/** ...and where. Some commands take theirs by themselves. */
	uint8_t ids_at;
} commands[] = {
	{CMD_GET_INIT_DATA, 0, get_init_data},
	{CMD_SET_NODE_INFO, 4, set_node_info},
	{CMD_APPLICATION_COMMAND, 0, NULL},
	{CMD_GET_CONTROLLER_CAPABILITIES, 0, get_controller_capabilities},
	{CMD_SET_TIMEOUTS, 2, set_timeouts},
	{CMD_GET_CAPABILITIES, 0, get_capabilities},
	{CMD_SOFT_RESET, 0, soft_reset},
	{CMD_GET_PROTOCOL_VERSION, 0, get_protocol_version},
	{CMD_API_STARTED, 0, NULL},
	{CMD_SETUP, 1, setup},
	{CMD_SET_RECEIVE_MODE, 1, set_receive_mode},
	{CMD_SEND_NODE_INFO, 3, send_node_info, 1},
	{CMD_SEND_DATA, 2, send_data, 1},
	{CMD_SEND_DATA_MULTICAST, 2, send_data_multicast},
	{CMD_GET_LIBRARY_VERSION, 0, get_library_version},
	{CMD_SEND_DATA_ABORT, 0, NULL},
	{CMD_GET_NETWORK_IDS, 0, get_network_ids},
	{CMD_NETWORK_RESTORE, 2, network_restore},
	{CMD_CLEAR_TX_TIMERS, 0, clear_tx_timers},
	{CMD_GET_TX_TIMERS, 0, get_tx_timers},
	{CMD_GET_BACKGROUND_RSSI, 0, get_background_rssi},
	{CMD_SET_LBT_THRESHOLD, 2, set_lbt_threshold},
#ifdef CONFIG_ZWAVE_SERIAL_API_FIRMWARE_UPDATE
	{CMD_FIRMWARE_UPDATE, 2, firmware_update},
#endif
	{CMD_REMOVE_SPECIFIC_NODE, 3, remove_specific_node, 1, 1},
	{CMD_GET_NODE_PROTOCOL_INFO, 1, get_node_protocol_info, 1},
	{CMD_SET_DEFAULT, 1, set_default},
	{CMD_ASSIGN_RETURN_ROUTE, 3, assign_return_route, 2},
	{CMD_DELETE_RETURN_ROUTE, 2, delete_return_route, 1},
	{CMD_REQUEST_NEIGHBOR_UPDATE, 2, request_neighbor_update, 1},
	{CMD_APPLICATION_UPDATE, 0, NULL},
	{CMD_ADD_NODE, 2, add_node},
	{CMD_REMOVE_NODE, 2, remove_node},
	{CMD_CREATE_PRIMARY, 2, create_primary},
	{CMD_ADD_PRIMARY, 2, add_primary},
	{CMD_ASSIGN_PRIORITY_RETURN_ROUTE, 3 + ROUTE_LEN, assign_priority_return_route, 2},
	{CMD_SET_LEARN_MODE, 2, set_learn_mode},
	{CMD_ASSIGN_SUC_RETURN_ROUTE, 2, assign_suc_return_route, 1},
	{CMD_REQUEST_NETWORK_UPDATE, 1, request_network_update},
	{CMD_SET_SUC_NODE_ID, 5, set_suc_node_id, 1},
	{CMD_DELETE_SUC_RETURN_ROUTE, 2, delete_suc_return_route, 1},
	{CMD_GET_SUC_NODE_ID, 0, get_suc_node_id},
	{CMD_SEND_SUC_NODE_ID, 3, send_suc_node_id, 1},
	{CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE, 2 + ROUTE_LEN, assign_priority_suc_return_route, 1},
	{CMD_EXPLORE_INCLUSION, 0, explore_inclusion},
	{CMD_EXPLORE_EXCLUSION, 0, explore_exclusion},
	{CMD_REQUEST_NODE_INFO, 1, request_node_info, 1},
	{CMD_REMOVE_FAILED_NODE, 2, remove_failed_node, 1},
	{CMD_IS_FAILED_NODE, 1, is_failed_node, 1},
	{CMD_REPLACE_FAILED_NODE, 2, replace_failed_node, 1},
#ifdef CONFIG_ZWAVE_SERIAL_API_AES
	{CMD_ENCRYPT_AES, 2 * AES_LEN, encrypt_aes},
#endif
	{CMD_REQUEST_TYPE_NEIGHBOR_UPDATE, 3, request_type_neighbor_update, 1},
	{CMD_TRANSFER_PROTOCOL_CC, 3, transfer_protocol_cc, 1},
	{CMD_ENABLE_NLS, 1, enable_nls, 1},
	{CMD_GET_NLS_STATE, 1, get_nls_state, 1},
	{CMD_REQUEST_ENCRYPTION, 0, encryption_done},
	{CMD_GET_NEIGHBORS, 3, get_neighbors},
	{CMD_GET_ROUTING_TABLE, 1, get_routing_table},
	{CMD_LOCK_LAST_ROUTES, 1, lock_last_routes},
	{CMD_GET_PRIORITY_ROUTE, 1, get_priority_route, 1},
	{CMD_SET_PRIORITY_ROUTE, 1, set_priority_route, 1},
	{CMD_SEND_PROTOCOL_DATA, 4, send_protocol_data, 1},
	{CMD_SEND_TEST_FRAME, 3, send_test_frame, 1},
	{CMD_GET_PROTOCOL_STATUS, 0, get_protocol_status},
#ifdef CONFIG_ZWAVE_SERIAL_API_WATCHDOG
	{CMD_START_WATCHDOG, 0, start_watchdog},
	{CMD_STOP_WATCHDOG, 0, stop_watchdog},
#endif
	{CMD_SET_MAX_ROUTING_ATTEMPTS, 1, set_max_routing_attempts},
	{CMD_SHUTDOWN, 0, shutdown},
	{CMD_GET_LR_NODES, 1, get_lr_nodes},
	{CMD_GET_LR_CHANNEL, 0, get_lr_channel},
	{CMD_SET_LR_CHANNEL, 1, set_lr_channel},
	{CMD_SEND_NOP, 3, send_nop, 1},
	{CMD_GET_MANUFACTURER_INFO, 0, get_manufacturer_info},
};

static void get_capabilities(const uint8_t *p, uint8_t len)
{
	uint8_t res[8 + CMD_MASK_SIZE] = {config->version, config->revision};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	sys_put_be16(config->manufacturer_id, &res[2]);
	sys_put_be16(config->product_type_id, &res[4]);
	sys_put_be16(config->product_id, &res[6]);
	ARRAY_FOR_EACH(commands, i) {
		mask_write(&res[8], commands[i].id, true);
	}
	respond(CMD_GET_CAPABILITIES, res, sizeof(res));
}

/**
 * @brief Give the NodeIDs of a command 16 bits, if the host sends 8.
 *
 * @param out Where to put the command: 2 bytes for each of them longer than it is.
 * @param frame The command.
 * @param ids How many NodeIDs it has.
 * @param at Where they are.
 * @return Its new length.
 */
static uint8_t widen(uint8_t *out, const struct sapi_frame *frame, uint8_t ids, uint8_t at)
{
	memcpy(out, frame->payload, at);
	for (uint8_t i = 0; i < ids; i++) {
		sys_put_be16(frame->payload[at + i], &out[at + i * sizeof(uint16_t)]);
	}
	memcpy(&out[at + ids * sizeof(uint16_t)], &frame->payload[at + ids], frame->len - at - ids);

	return frame->len + ids;
}

/** The commands' thread. */
static void cmd_thread(void *p1, void *p2, void *p3)
{
	static struct sapi_frame frame;
	/* No command has more than two NodeIDs to widen. */
	static uint8_t widened[SAPI_MAX_PAYLOAD + 2];

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		bool known = false;

		sapi_link_receive(&frame);
		ARRAY_FOR_EACH(commands, i) {
			const uint8_t ids = commands[i].ids;

			if (commands[i].id == frame.id && commands[i].run != NULL &&
			    frame.len >= commands[i].min_len + (wide_ids() ? ids : 0)) {
				known = true;
#ifdef CONFIG_ZWAVE_SERIAL_API_FIRMWARE_UPDATE
				firmware_confirm();
#endif
				if (ids == 0 || wide_ids()) {
					commands[i].run(frame.payload, frame.len);
				} else {
					commands[i].run(widened, widen(widened, &frame, ids,
								       commands[i].ids_at));
				}
			}
		}
		if (!known) {
			LOG_WRN("command 0x%02x ignored", frame.id);
		}
	}
}

static K_THREAD_STACK_DEFINE(cmd_stack, CONFIG_ZWAVE_SERIAL_API_CMD_STACK_SIZE);
static struct k_thread cmd_thread_data;

int zwave_serial_api_start(const struct zwave_serial_api_config *cfg)
{
	static const struct zwave_nwk_cb nwk_cb = {
		.rx = on_nwk_rx,
		.event = on_nwk_event,
		.secure_send = on_nwk_secure_send,
	};
	static const struct zwave_ctl_cb ctl_cb = {
		.event = on_ctl_event,
		.node_info = on_ctl_node_info,
		.smart_start = on_ctl_smart_start,
		.registered = on_ctl_registered,
	};
	int ret;

	config = cfg;
	ret = zwave_ctl_init(&ctl, &nwk, cfg->radio, &node_info, &nwk_cb, &ctl_cb);
	if (ret == 0) {
		ret = settings_subsys_init();
	}
	if (ret == 0) {
		ARRAY_FOR_EACH(regions, i) {
			const bool b = regions[i].lr_b != 0 && regions[i].lr_b == nwk.mac.region;

			if (b || regions[i].region == nwk.mac.region) {
				radio_config.region = regions[i].code;
				if (regions[i].lr_b != 0) {
					radio_config.lr_channel = b ? LR_CHANNEL_B : LR_CHANNEL_A;
				}
			}
		}
		/* Without what the host stored, the defaults stay. */
		(void)settings_load_one(RADIO_CONFIG_KEY, &radio_config, sizeof(radio_config));
		ret = start_network();
	}
	if (ret == 0) {
		ret = sapi_link_start(cfg->uart);
	}
	if (ret != 0) {
		return ret;
	}
	/* shortcut: the reason of the reset is not told; hwinfo knows it on some targets. */
	notify_started(WAKE_UP_UNKNOWN);

	k_thread_create(&cmd_thread_data, cmd_stack, K_THREAD_STACK_SIZEOF(cmd_stack), cmd_thread,
			NULL, NULL, NULL, CONFIG_ZWAVE_SERIAL_API_CMD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&cmd_thread_data, "zwave_sapi_cmd");

	return 0;
}
