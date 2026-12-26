/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Serial API commands (5023 chapter 4), on top of the controller.
 *
 * Commands run one after another in a thread of their own, where sending a Z-Wave frame may
 * block. What a host may use is what Get Capabilities says: the command table below.
 *
 * shortcut: no Tx Status Report, no aborting of a frame on the air, 8-bit NodeIDs only, no reduced
 * power for adding nodes and FL nodes never skipped in the neighbour discovery.
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/controller.h>
#include <zephyr/zwave/serial_api.h>

#include "link.h"

LOG_MODULE_DECLARE(zwave_serial_api, CONFIG_ZWAVE_SERIAL_API_LOG_LEVEL);

/** Command identifiers (5023 chapter 4). */
enum sapi_cmd {
	CMD_GET_INIT_DATA = 0x02,
	CMD_SET_NODE_INFO = 0x03,
	CMD_APPLICATION_COMMAND = 0x04,
	CMD_GET_CONTROLLER_CAPABILITIES = 0x05,
	CMD_GET_CAPABILITIES = 0x07,
	CMD_SOFT_RESET = 0x08,
	CMD_GET_PROTOCOL_VERSION = 0x09,
	CMD_API_STARTED = 0x0A,
	CMD_SETUP = 0x0B,
	CMD_SEND_DATA = 0x13,
	CMD_GET_LIBRARY_VERSION = 0x15,
	CMD_SEND_DATA_ABORT = 0x16,
	CMD_GET_NETWORK_IDS = 0x20,
	CMD_GET_NODE_PROTOCOL_INFO = 0x41,
	CMD_SET_DEFAULT = 0x42,
	CMD_ASSIGN_RETURN_ROUTE = 0x46,
	CMD_DELETE_RETURN_ROUTE = 0x47,
	CMD_REQUEST_NEIGHBOR_UPDATE = 0x48,
	CMD_APPLICATION_UPDATE = 0x49,
	CMD_ADD_NODE = 0x4A,
	CMD_REMOVE_NODE = 0x4B,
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
	CMD_REQUEST_NODE_INFO = 0x60,
	CMD_REMOVE_FAILED_NODE = 0x61,
	CMD_IS_FAILED_NODE = 0x62,
	CMD_GET_NEIGHBORS = 0x80,
	CMD_GET_PRIORITY_ROUTE = 0x92,
	CMD_SET_PRIORITY_ROUTE = 0x93,
};

/** Bytes of the bitmask of supported commands. */
#define CMD_MASK_SIZE 32

/** Z-Wave API Version: version 4.0 of 5023, whose version 1.0 is 10. */
#define API_VERSION               13
/** Z-Wave API Capabilities: not the primary controller. */
#define API_CAP_SECONDARY         BIT(2)
/** Z-Wave API Capabilities: it is the SIS. */
#define API_CAP_SIS               BIT(3)
/** Chip Type and Version: a 700 series one or later, the last ones that are told apart. */
#define CHIP_TYPE                 0x08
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
/**
 * Protocol version told to the host. Hosts take it for that of Silicon Labs' protocol and enable
 * their features by it: this is the first one with SmartStart. Nodes are not told this one.
 */
#define HOST_VERSION              6
#define HOST_SUB_VERSION          1
/** Protocol Type: Z-Wave. */
#define PROTOCOL_TYPE_ZWAVE       0

/** Command Status: not accepted. */
#define STATUS_FAIL 0x00
/** Command Status: accepted. */
#define STATUS_OK   0x01

/** Z-Wave API Setup sub commands. */
#define SETUP_UNSUPPORTED     0x00
#define SETUP_GET_SUPPORTED   0x01
#define SETUP_GET_MAX_PAYLOAD 0x10
/**
 * Longest payload for Send Data, the one of R1 and R2 frames that carry a source route and an
 * S2 encapsulation; a node's rate is not known to the host.
 */
#define MAX_PAYLOAD           46

/** Tx Status: the destination has it. */
#define TX_OK     0x00
/** Tx Status: the destination did not answer. */
#define TX_NO_ACK 0x01
/** Tx Status: not sent. */
#define TX_FAIL   0x02

/** Request Node Neighbor Discovery: under way. */
#define DISCOVERY_STARTED 0x21
/** Request Node Neighbor Discovery: the node told its neighbours. */
#define DISCOVERY_DONE    0x22
/** Request Node Neighbor Discovery: it did not. */
#define DISCOVERY_FAILED  0x23

/** Rx Status: received as broadcast. */
#define RX_BROADCAST BIT(2)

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

/** Application Update events. */
#define UPDATE_SUC_ID       0x10
#define UPDATE_NODE_REMOVED 0x20
#define UPDATE_NODE_ADDED   0x40
#define UPDATE_NIF_FAILED   0x81
#define UPDATE_NIF_RECEIVED 0x84
#define UPDATE_PRIME        0x85
#define UPDATE_INCLUDED     0x86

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

/** Remove Failed Node: accepted, a callback follows. */
#define FAILED_STARTED     0x00
/** Remove Failed Node: refused, not in the node list. */
#define FAILED_NOT_IN_LIST BIT(3)
/** Remove Failed Node callback statuses. */
#define FAILED_NODE_OK     0x00
#define FAILED_REMOVED     0x01
#define FAILED_NOT_REMOVED 0x02

/** Request for a Node Information Frame: PROTOCOL Command Class (5006 clause 4.3.2.2). */
static const uint8_t request_nif[] = {0x01, 0x02};
/** Time for a node to send it. */
#define NIF_TIMEOUT K_SECONDS(2)

/** Time for the ACK to leave the UART before a reset. */
#define RESET_DELAY K_MSEC(10)

/** Generic and Specific Device Class until the host sets them: PC Controller. */
#define DEFAULT_GENERIC  0x02
#define DEFAULT_SPECIFIC 0x01

static const struct zwave_serial_api_config *config;
static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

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
	uint8_t node_id;
	/** A node was found and is being added or removed. */
	bool busy;
} mode;

/** Nodes that did not answer the last frame: bit 0 of the first byte is NodeID 1. */
static uint8_t failed[ZWAVE_NWK_NODE_MASK_SIZE];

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

/** Session of the last Request Node Neighbor Discovery command. */
static uint8_t discovery_session;
/** Sessions of commands under way, or 0. */
static uint8_t learn_session;
static uint8_t update_session;
static uint8_t suc_session;

/** Set or clear a node's bit in a bitmask. */
static void mask_write(uint8_t *mask, uint8_t node_id, bool value)
{
	WRITE_BIT(mask[(node_id - 1) / BITS_PER_BYTE], (node_id - 1) % BITS_PER_BYTE, value);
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
static void notify_node(uint8_t cmd, uint8_t first, uint8_t second, uint8_t node_id,
			const struct zwave_ctl_nif *nif)
{
	/* The list's length counts the three device classes as well. */
	uint8_t payload[SAPI_MAX_PAYLOAD] = {first, second, node_id, 0};
	size_t len = 4;

	if (cmd == CMD_APPLICATION_UPDATE) {
		/* It has no session. */
		payload[0] = second;
		payload[1] = node_id;
		payload[2] = 0;
		len = 3;
	}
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

/** Send a callback of the last Add or Remove Node command. */
static void notify_mode(enum mode_status status, uint8_t node_id, const struct zwave_ctl_nif *nif)
{
	if (mode.session != 0) {
		notify_node(mode.cmd, mode.session, status, node_id, nif);
	}
}

/** Send the callback of Set Learn Mode. */
static void notify_learn(uint8_t status, uint8_t node_id)
{
	/* The last byte: no status message. */
	const uint8_t payload[] = {learn_session, status, node_id, 0};

	if (learn_session != 0) {
		notify(CMD_SET_LEARN_MODE, payload, sizeof(payload));
	}
}

/** Controller callback: adding, removing or asking a node made progress. */
static void on_ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint8_t node_id)
{
	ARG_UNUSED(c);

	switch (event) {
	case ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED:
		call_back(CMD_REQUEST_NEIGHBOR_UPDATE, discovery_session, DISCOVERY_DONE);
		break;
	case ZWAVE_CTL_EVT_NEIGHBOURS_FAILED:
		call_back(CMD_REQUEST_NEIGHBOR_UPDATE, discovery_session, DISCOVERY_FAILED);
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
static void on_ctl_node_info(struct zwave_ctl *c, uint8_t node_id, const struct zwave_ctl_nif *nif)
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
static void on_ctl_registered(struct zwave_ctl *c, uint8_t node_id, const struct zwave_ctl_nif *nif)
{
	ARG_UNUSED(c);

	mask_write(failed, node_id, false);
	notify_node(CMD_APPLICATION_UPDATE, 0,
		    nif != NULL ? UPDATE_NODE_ADDED : UPDATE_NODE_REMOVED, node_id, nif);
}

/** Controller callback: a node waits for SmartStart, or is in a network already. */
static void on_ctl_smart_start(struct zwave_ctl *c, uint32_t nwi_home_id,
			       const struct zwave_ctl_nif *nif)
{
	/* Event, no NodeID, then the length of the rest or a reserved byte. */
	uint8_t payload[SAPI_MAX_PAYLOAD] = {nif != NULL ? UPDATE_PRIME : UPDATE_INCLUDED};
	/* The Rx Status, of the second only, stays 0. */
	size_t len = nif != NULL ? 3 : 4;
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
		payload[2] = len - 3;
	}
	notify(CMD_APPLICATION_UPDATE, payload, len);
}

/** Network layer callback: an application frame came. */
static void on_nwk_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	uint8_t payload[SAPI_MAX_PAYLOAD] = {rx->group ? RX_BROADCAST : 0, rx->src, rx->len};
	const size_t head = 3;

	ARG_UNUSED(n);

	/* shortcut: a multicast frame is told as broadcast, for the network layer has one flag. */
	if (head + rx->len + 1 > sizeof(payload)) {
		return;
	}
	memcpy(&payload[head], rx->data, rx->len);
	payload[head + rx->len] = (uint8_t)rx->rssi_dbm;
	if (IN_RANGE(rx->src, 1, ZWAVE_NODE_ID_MAX)) {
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
static uint8_t tx_status(uint8_t dst, int ret)
{
	if (IN_RANGE(dst, 1, ZWAVE_NODE_ID_MAX) && (ret == 0 || ret == -ETIMEDOUT)) {
		mask_write(failed, dst, ret != 0);
	}

	return ret == 0 ? TX_OK : ret == -ETIMEDOUT ? TX_NO_ACK : TX_FAIL;
}

/** Send a Z-Wave frame, blocking; returns its Tx Status. */
static uint8_t send(uint8_t dst, const uint8_t *data, uint8_t len)
{
	return tx_status(dst, zwave_nwk_send(&nwk, dst, data, len));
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

	/* The last byte, supported protocols, stays 0: no Z-Wave Long Range. */
	memcpy(&payload[6], node_ccs, node_info.cmd_classes_len);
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
	uint8_t caps = CTL_CAP_NO_NODES;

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

static void soft_reset(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(p);
	ARG_UNUSED(len);

#ifdef CONFIG_REBOOT
	k_sleep(RESET_DELAY);
	sys_reboot(SYS_REBOOT_COLD);
#else
	/* What a reset would end; the network is stored as it is. */
	(void)zwave_ctl_add_node(&ctl, ZWAVE_CTL_OFF);
	(void)zwave_ctl_remove_node(&ctl, ZWAVE_CTL_OFF);
	(void)zwave_ctl_smart_start(&ctl, false);
	(void)zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_OFF);
	mode.session = 0;
	notify_started(WAKE_UP_SOFT_RESET);
#endif
}

static void get_protocol_version(const uint8_t *p, uint8_t len)
{
	/* Revision and build number: none. */
	static const uint8_t res[] = {PROTOCOL_TYPE_ZWAVE, HOST_VERSION, HOST_SUB_VERSION, 0, 0, 0};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	respond(CMD_GET_PROTOCOL_VERSION, res, sizeof(res));
}

static void setup(const uint8_t *p, uint8_t len)
{
	/* The flags, then the same as a bitmask that starts at sub command 1. */
	uint8_t supported[2 + DIV_ROUND_UP(SETUP_GET_MAX_PAYLOAD, BITS_PER_BYTE)] = {
		SETUP_GET_SUPPORTED, SETUP_GET_SUPPORTED | SETUP_GET_MAX_PAYLOAD};
	const uint8_t max_payload[] = {SETUP_GET_MAX_PAYLOAD, MAX_PAYLOAD};
	const uint8_t unsupported[] = {SETUP_UNSUPPORTED, p[0]};

	ARG_UNUSED(len);

	switch (p[0]) {
	case SETUP_GET_SUPPORTED:
		mask_write(&supported[2], SETUP_GET_SUPPORTED, true);
		mask_write(&supported[2], SETUP_GET_MAX_PAYLOAD, true);
		respond(CMD_SETUP, supported, sizeof(supported));
		break;
	case SETUP_GET_MAX_PAYLOAD:
		respond(CMD_SETUP, max_payload, sizeof(max_payload));
		break;
	default:
		respond(CMD_SETUP, unsupported, sizeof(unsupported));
		break;
	}
}

/** Request: destination, length, data, Tx options, session. */
static void send_data(const uint8_t *p, uint8_t len)
{
	uint8_t data_len = p[1];

	if (data_len == 0 || data_len > MAX_PAYLOAD || len < 2 + data_len + 2) {
		respond_byte(CMD_SEND_DATA, STATUS_FAIL);
		return;
	}
	respond_byte(CMD_SEND_DATA, STATUS_OK);
	/* shortcut: the Tx options are not read: an ACK is always asked for, return routes used. */
	call_back(CMD_SEND_DATA, p[2 + data_len + 1], send(p[0], &p[2], data_len));
}

static void send_data_abort(const uint8_t *p, uint8_t len)
{
	/* The frame before it is over once this runs. */
	ARG_UNUSED(p);
	ARG_UNUSED(len);
}

static void get_library_version(const uint8_t *p, uint8_t len)
{
	uint8_t res[LIBRARY_VERSION_LEN + 1] = {0};

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	snprintf((char *)res, LIBRARY_VERSION_LEN, "Z-Wave %u.%02u", HOST_VERSION,
		 HOST_SUB_VERSION);
	res[LIBRARY_VERSION_LEN] = LIBRARY_STATIC_CONTROLLER;
	respond(CMD_GET_LIBRARY_VERSION, res, sizeof(res));
}

static void get_network_ids(const uint8_t *p, uint8_t len)
{
	uint8_t res[sizeof(uint32_t) + 1];

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	sys_put_be32(zwave_nwk_home_id(&nwk), res);
	res[sizeof(uint32_t)] = zwave_nwk_node_id(&nwk);
	respond(CMD_GET_NETWORK_IDS, res, sizeof(res));
}

/** Request: NodeID. */
static void get_node_protocol_info(const uint8_t *p, uint8_t len)
{
	struct zwave_ctl_node node;
	uint8_t res[sizeof(node.capability) + 3] = {0};

	ARG_UNUSED(len);

	if (zwave_ctl_node(&ctl, p[0], &node) == 0) {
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
		if ((p[0] & MODE_OPTION_LR) == 0) {
			ret = zwave_ctl_smart_start(&ctl, true);
		}
		break;
	case MODE_SMART_START_ADD:
		if (mode.busy || len < SMART_START_LEN || (p[0] & MODE_OPTION_LR) != 0) {
			break;
		}
		start_mode(CMD_ADD_NODE, p[1]);
		ret = zwave_ctl_smart_start_add(&ctl, sys_get_be32(&p[SMART_START_NWI]),
						sys_get_be32(&p[SMART_START_AUTH]));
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

	ARG_UNUSED(p);
	ARG_UNUSED(len);

	zwave_ctl_get_role(&ctl, &role);
	respond_byte(CMD_GET_SUC_NODE_ID, role.suc_id);
}

/** Request: NodeID, whether to be the SUC, Tx options, capabilities, session. */
static void set_suc_node_id(const uint8_t *p, uint8_t len)
{
	int ret;

	ARG_UNUSED(len);

	/* The answer of another controller may come before this thread goes on. */
	suc_session = p[4];
	/* shortcut: a SUC is always a SIS, as 5006 clause 4.5.7.3 has it. */
	ret = zwave_ctl_set_suc(&ctl, p[0], p[1] != 0);
	respond_byte(CMD_SET_SUC_NODE_ID, ret == 0 ? STATUS_OK : STATUS_FAIL);
	if (ret != 0) {
		suc_session = 0;
	} else if (p[0] == zwave_nwk_node_id(&nwk)) {
		suc_session = 0;
		call_back(CMD_SET_SUC_NODE_ID, p[4], SUC_SET);
	}
}

/** Request: NodeID, Tx options, session. */
static void send_suc_node_id(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_SEND_SUC_NODE_ID, STATUS_OK);
	call_back(CMD_SEND_SUC_NODE_ID, p[2], tx_status(p[0], zwave_ctl_send_suc_id(&ctl, p[0])));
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
			  ret == -EBUSY ? UPDATE_WAIT : UPDATE_DISABLED);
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

/** Request: NodeID. The Node Information Frame follows as an Application Update. */
static void request_node_info(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_REQUEST_NODE_INFO, STATUS_OK);
	k_sem_reset(&nif_sem);
	atomic_set(&nif_wanted, p[0]);
	if (send(p[0], request_nif, sizeof(request_nif)) == TX_OK &&
	    k_sem_take(&nif_sem, NIF_TIMEOUT) == 0) {
		return;
	}
	if (atomic_cas(&nif_wanted, p[0], 0)) {
		notify_node(CMD_APPLICATION_UPDATE, 0, UPDATE_NIF_FAILED, ZWAVE_NODE_ID_UNINIT,
			    NULL);
	}
}

/** Request: NodeID, session. */
static void remove_failed_node(const uint8_t *p, uint8_t len)
{
	int ret;

	ARG_UNUSED(len);

	if (p[0] == zwave_nwk_node_id(&nwk) || zwave_ctl_node(&ctl, p[0], NULL) != 0) {
		respond_byte(CMD_REMOVE_FAILED_NODE, FAILED_NOT_IN_LIST);
		return;
	}
	respond_byte(CMD_REMOVE_FAILED_NODE, FAILED_STARTED);
	ret = zwave_ctl_remove_failed(&ctl, p[0]);
	if (ret == 0) {
		mask_write(failed, p[0], false);
	}
	call_back(CMD_REMOVE_FAILED_NODE, p[1],
		  ret == 0        ? FAILED_REMOVED
		  : ret == -EBUSY ? FAILED_NODE_OK
				  : FAILED_NOT_REMOVED);
}

/** Request: NodeID. */
static void is_failed_node(const uint8_t *p, uint8_t len)
{
	const uint8_t bit = p[0] - 1;

	ARG_UNUSED(len);

	respond_byte(CMD_IS_FAILED_NODE,
		     IN_RANGE(p[0], 1, ZWAVE_NODE_ID_MAX) &&
			     (failed[bit / BITS_PER_BYTE] & BIT(bit % BITS_PER_BYTE)) != 0);
}

/** Request: NodeID, destination of the routes, session. */
static void assign_return_route(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_RETURN_ROUTE, p[2],
		  tx_status(p[0], zwave_ctl_assign_return_routes(&ctl, p[0], p[1])));
}

/** Request: NodeID, session. */
static void delete_return_route(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_DELETE_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_DELETE_RETURN_ROUTE, p[1],
		  tx_status(p[0], zwave_ctl_delete_return_routes(&ctl, p[0], false)));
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
	const struct zwave_nwk_route route = get_route(&p[2]);

	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_PRIORITY_RETURN_ROUTE, STATUS_OK);
	call_back(
		CMD_ASSIGN_PRIORITY_RETURN_ROUTE, p[2 + ROUTE_LEN],
		tx_status(p[0], zwave_ctl_assign_priority_return_route(&ctl, p[0], p[1], &route)));
}

/** Request: NodeID, session. */
static void assign_suc_return_route(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_SUC_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_SUC_RETURN_ROUTE, p[1],
		  tx_status(p[0], zwave_ctl_assign_suc_return_routes(&ctl, p[0], NULL)));
}

/** Request: NodeID, the first route, session. */
static void assign_priority_suc_return_route(const uint8_t *p, uint8_t len)
{
	const struct zwave_nwk_route route = get_route(&p[1]);

	ARG_UNUSED(len);

	respond_byte(CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE, p[1 + ROUTE_LEN],
		  tx_status(p[0], zwave_ctl_assign_suc_return_routes(&ctl, p[0], &route)));
}

/** Request: NodeID, session. */
static void delete_suc_return_route(const uint8_t *p, uint8_t len)
{
	ARG_UNUSED(len);

	respond_byte(CMD_DELETE_SUC_RETURN_ROUTE, STATUS_OK);
	call_back(CMD_DELETE_SUC_RETURN_ROUTE, p[1],
		  tx_status(p[0], zwave_ctl_delete_return_routes(&ctl, p[0], true)));
}

/** Request: NodeID, and the route unless it is to be forgotten. */
static void set_priority_route(const uint8_t *p, uint8_t len)
{
	uint8_t res[] = {p[0], STATUS_FAIL};
	struct zwave_nwk_route route;

	if (len == 1) {
		res[1] = zwave_ctl_set_priority_route(&ctl, p[0], NULL) == 0;
	} else if (len >= 1 + ROUTE_LEN && p[ROUTE_LEN] <= ZWAVE_RADIO_RATE_R3 + 1) {
		route = get_route(&p[1]);
		res[1] = zwave_ctl_set_priority_route(&ctl, p[0], &route) == 0;
	}
	respond(CMD_SET_PRIORITY_ROUTE, res, sizeof(res));
}

/** Request: NodeID. */
static void get_priority_route(const uint8_t *p, uint8_t len)
{
	uint8_t res[2 + ROUTE_LEN] = {p[0], ROUTE_NONE};
	struct zwave_nwk_route route = {0};

	ARG_UNUSED(len);

	if (zwave_ctl_priority_route(&ctl, p[0], &route)) {
		res[1] = ROUTE_PRIORITY;
	} else if (zwave_nwk_last_route(&nwk, p[0], &route)) {
		res[1] = ROUTE_LAST;
	}
	memcpy(&res[2], route.repeaters, route.hops);
	res[2 + ZWAVE_NWK_MAX_REPEATERS] = FIELD_GET(ZWAVE_NWK_ROUTE_RATE, route.flags);
	respond(CMD_GET_PRIORITY_ROUTE, res, sizeof(res));
}

/** Request: NodeID, session. It has callbacks but no response. */
static void request_neighbor_update(const uint8_t *p, uint8_t len)
{
	int ret;

	ARG_UNUSED(len);

	/* The end may come before this thread goes on. */
	k_sched_lock();
	ret = zwave_ctl_update_neighbours(&ctl, p[0]);
	if (ret == 0) {
		discovery_session = p[1];
	}
	call_back(CMD_REQUEST_NEIGHBOR_UPDATE, p[1],
		  ret == 0 ? DISCOVERY_STARTED : DISCOVERY_FAILED);
	k_sched_unlock();
}

/** Request: NodeID, whether to leave out bad links and nodes that do not repeat. */
static void get_neighbors(const uint8_t *p, uint8_t len)
{
	uint8_t res[ZWAVE_NWK_NODE_MASK_SIZE];

	ARG_UNUSED(len);

	/* shortcut: bad links are not told apart, as nothing measures them yet. */
	zwave_ctl_neighbours(&ctl, p[0], p[2] != 0, res);
	respond(CMD_GET_NEIGHBORS, res, sizeof(res));
}

static void get_capabilities(const uint8_t *p, uint8_t len);

/** The commands. */
static const struct {
	/** Its identifier. */
	uint8_t id;
	/** Shortest payload; a shorter one is ignored. */
	uint8_t min_len;
	/** Runs it, or NULL for a frame that only the module sends. */
	void (*run)(const uint8_t *payload, uint8_t len);
} commands[] = {
	{CMD_GET_INIT_DATA, 0, get_init_data},
	{CMD_SET_NODE_INFO, 4, set_node_info},
	{CMD_APPLICATION_COMMAND, 0, NULL},
	{CMD_GET_CONTROLLER_CAPABILITIES, 0, get_controller_capabilities},
	{CMD_GET_CAPABILITIES, 0, get_capabilities},
	{CMD_SOFT_RESET, 0, soft_reset},
	{CMD_GET_PROTOCOL_VERSION, 0, get_protocol_version},
	{CMD_API_STARTED, 0, NULL},
	{CMD_SETUP, 1, setup},
	{CMD_SEND_DATA, 2, send_data},
	{CMD_GET_LIBRARY_VERSION, 0, get_library_version},
	{CMD_SEND_DATA_ABORT, 0, send_data_abort},
	{CMD_GET_NETWORK_IDS, 0, get_network_ids},
	{CMD_GET_NODE_PROTOCOL_INFO, 1, get_node_protocol_info},
	{CMD_SET_DEFAULT, 1, set_default},
	{CMD_ASSIGN_RETURN_ROUTE, 3, assign_return_route},
	{CMD_DELETE_RETURN_ROUTE, 2, delete_return_route},
	{CMD_REQUEST_NEIGHBOR_UPDATE, 2, request_neighbor_update},
	{CMD_APPLICATION_UPDATE, 0, NULL},
	{CMD_ADD_NODE, 2, add_node},
	{CMD_REMOVE_NODE, 2, remove_node},
	{CMD_ADD_PRIMARY, 2, add_primary},
	{CMD_ASSIGN_PRIORITY_RETURN_ROUTE, 3 + ROUTE_LEN, assign_priority_return_route},
	{CMD_SET_LEARN_MODE, 2, set_learn_mode},
	{CMD_ASSIGN_SUC_RETURN_ROUTE, 2, assign_suc_return_route},
	{CMD_REQUEST_NETWORK_UPDATE, 1, request_network_update},
	{CMD_SET_SUC_NODE_ID, 5, set_suc_node_id},
	{CMD_DELETE_SUC_RETURN_ROUTE, 2, delete_suc_return_route},
	{CMD_GET_SUC_NODE_ID, 0, get_suc_node_id},
	{CMD_SEND_SUC_NODE_ID, 3, send_suc_node_id},
	{CMD_ASSIGN_PRIORITY_SUC_RETURN_ROUTE, 2 + ROUTE_LEN, assign_priority_suc_return_route},
	{CMD_REQUEST_NODE_INFO, 1, request_node_info},
	{CMD_REMOVE_FAILED_NODE, 2, remove_failed_node},
	{CMD_IS_FAILED_NODE, 1, is_failed_node},
	{CMD_GET_NEIGHBORS, 3, get_neighbors},
	{CMD_GET_PRIORITY_ROUTE, 1, get_priority_route},
	{CMD_SET_PRIORITY_ROUTE, 1, set_priority_route},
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

/** The commands' thread. */
static void cmd_thread(void *p1, void *p2, void *p3)
{
	static struct sapi_frame frame;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		bool known = false;

		sapi_link_receive(&frame);
		ARRAY_FOR_EACH(commands, i) {
			if (commands[i].id == frame.id && commands[i].run != NULL &&
			    frame.len >= commands[i].min_len) {
				known = true;
				commands[i].run(frame.payload, frame.len);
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
	static const struct zwave_nwk_cb nwk_cb = {.rx = on_nwk_rx, .event = on_nwk_event};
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
		ret = zwave_ctl_start(&ctl);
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
