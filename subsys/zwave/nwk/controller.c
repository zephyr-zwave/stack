/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave controller (5006 clauses 4.5.3 to 4.5.9): forms or joins a network, adds and
 *	  removes nodes and keeps the node list in settings, under "zwave_ctl/".
 *
 * Works on one node at a time, in the network layer's thread. Adding (5006 Figures 4.21, 4.22,
 * 4.26 and 4.27): Transfer Presentation every 2 s until a Node Information Frame comes, directly
 * or through repeaters, Assign IDs, NOP to verify, then neighbour discovery (Figure 4.45), and
 * the SUC's NodeID or routes to it. Removing (Figures 4.29 to 4.31) is the same with NodeID 0,
 * and the NOP must stay unanswered.
 *
 * Every table that goes to another controller, for its inclusion (Figure 4.44), a primary
 * controller shift (Figure 4.34) or an update (Figure 4.40), goes one command at a time, each
 * after the Command Complete to the last one.
 *
 * Long Range (chapter 6) has a node list of its own, and shorter ways: Assign IDs and Inclusion
 * Step Complete to add (Figure 6.2), Exclude Request Confirmation to remove (Figures 6.3 and 6.4).
 *
 * shortcut: every update is a full one, not a list of changes; needed if updates of networks with
 * many nodes take too long.
 */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "nwk_internal.h"

LOG_MODULE_DECLARE(zwave_nwk, CONFIG_ZWAVE_NWK_LOG_LEVEL);

/** nwkTransferPresentationRepeatTime (5006 Table 4.73). */
#define TP_REPEAT            K_SECONDS(2)
/** Longest neighbour discovery: a fixed part, for no clause gives one... */
#define DISCOVERY_MS         10000
/** ...and one for each node to probe, which may be gone: all the MAC's retransmissions. */
#define DISCOVERY_NODE_MS    200
/** The same for an FL node: the longest beam too, that of channel configuration 3. */
#define DISCOVERY_FL_NODE_MS (DISCOVERY_NODE_MS + ZWAVE_MAC_FRAGMENTED_BEAM_MS)
/** Data rate code of an enum zwave_radio_rate (5006 Table 4.34). */
#define RATE_CODE(rate)      ((rate) + 1)
/** Return routes given to a node (nwkRecommendedNumberOfReturnRoutes, 5006 Table 4.73). */
#define RETURN_ROUTES        4

/** Longest wait for another controller's next command or answer: with an Explore Frame each way. */
#define PEER_TIMEOUT        K_SECONDS(10)
/** nwkMinNetworkOperationBackOffTime (5006 Table 4.73). */
#define SIS_BACKOFF         K_MINUTES(1)
/** Bits that are 1 and 0 in every Auth HomeID (5006 clause 4.3.2.35.3). */
#define AUTH_HOME_ID_SET    0xC0000000U
#define AUTH_HOME_ID_CLEAR  0x00000001U
/** Between the first two Set NWI Mode Commands. */
#define NWI_REPEAT          K_SECONDS(3)
/** Longest wait for the SmartStart Inclusion Request, which follows a Prime by 4 s. */
#define SMART_START_WAIT    K_SECONDS(20)
/** How long a controller that left waits for the Transfer End on HomeID 0 (5006 4.5.5.1). */
#define FAREWELL_TIME       K_MSEC(500)
/** Timeout of NWI mode while a node is added... */
#define NWI_ADD_MIN         5
/** ...and for SmartStart: nwkMinNWIModeSmartStartDuration. */
#define NWI_SMART_START_MIN 60
/** Commands that transfer the table: one for the node and one for its neighbours, each. */
#define COPY_COMMANDS       (2 * ZWAVE_NODE_ID_MAX)
/** NodeIDs in one Reserve Node IDs Command (5006 clause 4.3.2.25). */
#define RESERVE_MAX         10
/** Destinations in one Static Route Request Command (5006 clause 4.3.2.21). */
#define ROUTE_REQUEST_DESTS 5

/** Most No Operations that ask whether a node took its IDs (nwkAssignIDConfirmationRetries). */
#define LR_CONFIRM_RETRIES     10
/** Longest time to go on without an acknowledgement (nwkNonSecureInclusionCommandTimeout). */
#define LR_INCLUSION_TIMEOUT   K_SECONDS(10)
/** Wait before removing a node of another network, for its own controller to be first... */
#define LR_FOREIGN_WAIT_MS     1000
/** ...and a random time on top; the node gives up after 1920 ms (5006 clause 6.5.6). */
#define LR_FOREIGN_WAIT_ADD_MS 850

/** This controller formed the network. */
#define ROLE_FORMED  BIT(0)
/** It is the primary controller, unless there is a SIS (5006 clause 4.5.7). */
#define ROLE_PRIMARY BIT(1)
/** The SUC is a SIS. */
#define ROLE_SIS     BIT(2)

/** SUC Capabilities: SIS (5006 Table 4.52). */
#define SUC_CAP_SIS     BIT(0)
/** State of Set SUC, Result of Set SUC ACK: enabled. */
#define SUC_ENABLED     0x01
/** Accept Lost: refused (5006 clause 4.3.2.23). */
#define LOST_REFUSED    0x04
/** Accept Lost: accepted. */
#define LOST_ACCEPTED   0x05
/** Node Mask Type: every node of the network (5006 clause 4.3.2.27). */
#define NODES_EXIST_ALL 0x00
/** Bitmask Length in the registered and transferred ranges. */
#define RANGE_MASK_LEN  GENMASK(4, 0)

/** Transfer End statuses (5006 Table 4.43). */
enum transfer_status {
	TRANSFER_FAILED = 0x00,
	TRANSFER_OK = 0x01,
	TRANSFER_UPDATE_DONE = 0x02,
	TRANSFER_ABORTED = 0x03,
	TRANSFER_WAIT = 0x04,
	TRANSFER_DISABLED = 0x05,
};

/** Settings subtree. */
#define STORE              "zwave_ctl"
/** HomeID, last assigned NodeID, own NodeID and roles, below @ref STORE. */
#define STORE_HOME         "home"
/** Nodes by NodeID, below @ref STORE. */
#define STORE_NODE         "n"
/** Nodes of Long Range by NodeID, below @ref STORE. */
#define STORE_LR_NODE      "l"
/** Priority routes by NodeID, below @ref STORE. */
#define STORE_PRIORITY     "p"
/** Mask of the nodes with Network Layer Security, below @ref STORE. */
#define STORE_NLS          "nls"
/** What was stored below @ref STORE_HOME when a controller was always node 1 and no SUC. */
#define STORE_HOME_OLD_LEN 5
/** The same before there was Long Range. */
#define STORE_HOME_NO_LR   8

/** What the controller is doing. */
enum ctl_mode {
	MODE_IDLE,
	MODE_ADD,
	MODE_REMOVE,
	/** Waiting for the SmartStart Inclusion Request of one node, then adding it. */
	MODE_SMART_START,
	/** Neighbour discovery of a node in the network. */
	MODE_UPDATE,
	/** The same for a lost node, which then gets routes to this SUC (5006 Figure 4.10). */
	MODE_LOST,
	/** Getting the node list of the SUC. */
	MODE_SYNC,
	/** As the SUC, giving the node list to a controller. */
	MODE_SERVE,
	/** Giving the SUC role to a controller. */
	MODE_SUC,
	/** Learn mode: joining or leaving a network, or getting the list of the primary. */
	MODE_LEARN,
};

/** How far it is with it. */
enum ctl_step {
	/** Waiting for a Node Information Frame, or in learn mode for a controller. */
	STEP_WAIT,
	/** Giving the node its IDs. */
	STEP_ASSIGN,
	/** About to send Find Nodes in Range. */
	STEP_START,
	/** Waiting for the Command Complete to Find Nodes in Range. */
	STEP_FIND,
	/** Waiting for Range Info. */
	STEP_GET,
	/** Sending the table: waiting for the Command Complete to the last command. */
	STEP_COPY,
	/** Waiting for the Nodes Exist Reply. */
	STEP_EXIST,
	/** Taking the table: waiting for the next command. */
	STEP_TAKE,
	/** Waiting for the Reserved IDs. */
	STEP_RESERVE,
	/** Waiting for the Set SUC ACK. */
	STEP_SUC_ACK,
	/** Left the network, waiting for the Transfer End. */
	STEP_FAREWELL,
};

/** The node list entry of a NodeID, 1 to @ref ZWAVE_NODE_ID_MAX. */
static struct zwave_ctl_node *entry(struct zwave_ctl *ctl, uint8_t id)
{
	return &ctl->nodes[id - 1];
}

/** Whether a NodeID is in the node list. No node has Generic Device Class 0. */
static bool in_list(struct zwave_ctl *ctl, uint16_t id)
{
	return id != ZWAVE_NODE_ID_UNINIT && id <= ZWAVE_NODE_ID_MAX &&
	       entry(ctl, id)->generic != 0;
}

/** The entry of a node of Long Range, or a free one for 0; NULL if there is none. */
static struct zwave_ctl_lr_node *lr_entry(struct zwave_ctl *ctl, uint16_t id)
{
	for (int i = 0; i < ARRAY_SIZE(ctl->lr_nodes); i++) {
		if (ctl->lr_nodes[i].id == id) {
			return &ctl->lr_nodes[i];
		}
	}

	return NULL;
}

/** Whether a NodeID is that of a node of Long Range in the network. */
static bool in_lr_list(struct zwave_ctl *ctl, uint16_t id)
{
	return id != ZWAVE_NODE_ID_UNINIT && lr_entry(ctl, id) != NULL;
}

/** This controller's NodeID. */
static uint8_t own_id(const struct zwave_ctl *ctl)
{
	return ctl->home.node_id;
}

/** Whether a node is a controller. */
static bool is_controller(const struct zwave_ctl_node *node)
{
	return node->basic != ZWAVE_NWK_BASIC_END_NODE;
}

/** Whether this controller is the SUC. */
static bool is_suc(const struct zwave_ctl *ctl)
{
	return ctl->home.suc_id == own_id(ctl);
}

/** Whether another controller is the SUC. */
static bool has_other_suc(const struct zwave_ctl *ctl)
{
	return ctl->home.suc_id != ZWAVE_NODE_ID_UNINIT && !is_suc(ctl);
}

/** Whether this is an inclusion controller: it gets its NodeIDs from the SIS. */
static bool is_inclusion(const struct zwave_ctl *ctl)
{
	return has_other_suc(ctl) && (ctl->home.role & ROLE_SIS) != 0;
}

/** Whether this controller gives out NodeIDs: the SIS, or without one the primary controller. */
static bool is_primary(const struct zwave_ctl *ctl)
{
	return (ctl->home.role & ROLE_SIS) != 0 ? is_suc(ctl)
						: (ctl->home.role & ROLE_PRIMARY) != 0;
}

/** Whether no other node is in the network. */
static bool is_alone(struct zwave_ctl *ctl)
{
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		if (id != own_id(ctl) && in_list(ctl, id)) {
			return false;
		}
	}

	return zwave_ctl_next_lr_node(ctl, 0) == 0;
}

/** Whether this controller can be the SUC: one that is moved about cannot. */
static bool can_be_suc(const struct zwave_ctl *ctl)
{
	return ctl->nwk->info->basic == ZWAVE_NWK_BASIC_STATIC_CONTROLLER;
}

/**
 * @brief Send a command to a node, through the application if Network Layer Security covers it
 *	  (5046 clause 4.2.7).
 *
 * shortcut: what the application takes counts as delivered; the answer or a timeout tells.
 */
static int ctl_send(struct zwave_ctl *ctl, uint16_t dst, const uint8_t *data, uint8_t len)
{
	if (zwave_ctl_nls(ctl, dst) && data[DL_CC] == ZWAVE_CC_PROTOCOL &&
	    zwave_nwk_nls_covered(data[DL_CMD]) && ctl->nwk->cb->secure_send != NULL) {
		return ctl->nwk->cb->secure_send(ctl->nwk, dst, data, len);
	}

	return zwave_nwk_send(ctl->nwk, dst, data, len);
}

/** Store the HomeID, the last assigned NodeID, the own one and the roles. */
static int save_home(struct zwave_ctl *ctl)
{
	int ret = settings_save_one(STORE "/" STORE_HOME, &ctl->home, sizeof(ctl->home));

	if (ret != 0) {
		LOG_ERR("storing the network failed: %d", ret);
	}

	return ret;
}

/** Store the node list entry of a NodeID, or delete it if there is none. */
static void save_node(struct zwave_ctl *ctl, uint8_t id)
{
	char key[sizeof(STORE "/" STORE_NODE "/255")];
	int ret;

	snprintf(key, sizeof(key), STORE "/" STORE_NODE "/%u", id);
	if (in_list(ctl, id)) {
		ret = settings_save_one(key, entry(ctl, id), sizeof(struct zwave_ctl_node));
	} else {
		ret = settings_delete(key);
	}
	if (ret != 0) {
		LOG_ERR("storing node %u failed: %d", id, ret);
	}
}

/** Put a node of Long Range in the node list, or its new entry in place of the old one. */
static int put_lr_node(struct zwave_ctl *ctl, uint16_t id, const struct zwave_ctl_node *node)
{
	struct zwave_ctl_lr_node *lr = in_lr_list(ctl, id) ? lr_entry(ctl, id) : lr_entry(ctl, 0);
	char key[sizeof(STORE "/" STORE_LR_NODE "/65535")];

	if (lr == NULL) {
		return -ENOMEM;
	}
	memcpy(lr->info.capability, node->capability, sizeof(lr->info.capability));
	lr->info.generic = node->generic;
	lr->info.specific = node->specific;
	lr->id = id;
	snprintf(key, sizeof(key), STORE "/" STORE_LR_NODE "/%u", id);

	return settings_save_one(key, &lr->info, sizeof(lr->info));
}

/** Drop a node of Long Range from the node list. */
static void drop_lr_node(struct zwave_ctl *ctl, uint16_t id)
{
	struct zwave_ctl_lr_node *lr = lr_entry(ctl, id);
	char key[sizeof(STORE "/" STORE_LR_NODE "/65535")];

	if (lr == NULL) {
		return;
	}
	memset(lr, 0, sizeof(*lr));
	snprintf(key, sizeof(key), STORE "/" STORE_LR_NODE "/%u", id);
	if (settings_delete(key) != 0) {
		LOG_ERR("node %u stays in settings", id);
	}
}

/** Load one setting; see settings_load_direct_cb. The first error stays in @c load_err. */
static int load(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg, void *param)
{
	struct zwave_ctl *ctl = param;
	const char *next;
	void *dst = NULL;
	size_t size = 0;

	if (settings_name_steq(key, STORE_HOME, &next) && next == NULL) {
		dst = &ctl->home;
		size = len == STORE_HOME_OLD_LEN || len == STORE_HOME_NO_LR ? len
									    : sizeof(ctl->home);
	} else if (settings_name_steq(key, STORE_NODE, &next) && next != NULL) {
		unsigned long id = strtoul(next, NULL, 10);

		if (id != ZWAVE_NODE_ID_UNINIT && id <= ZWAVE_NODE_ID_MAX) {
			dst = entry(ctl, id);
			size = sizeof(struct zwave_ctl_node);
		}
	} else if (settings_name_steq(key, STORE_LR_NODE, &next) && next != NULL) {
		unsigned long id = strtoul(next, NULL, 10);
		struct zwave_ctl_lr_node *lr = lr_entry(ctl, 0);

		if (IN_RANGE(id, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX) && lr != NULL) {
			lr->id = id;
			dst = &lr->info;
			size = sizeof(lr->info);
		}
	} else if (settings_name_steq(key, STORE_PRIORITY, &next) && next != NULL) {
		unsigned long id = strtoul(next, NULL, 10);

		if (id != ZWAVE_NODE_ID_UNINIT && id <= ZWAVE_NODE_ID_MAX) {
			dst = &ctl->priority[id - 1];
			size = sizeof(ctl->priority[0]);
		}
	}
	if (settings_name_steq(key, STORE_NLS, &next) && next == NULL) {
		dst = ctl->nls;
		size = sizeof(ctl->nls);
	}
	if (dst == NULL || len != size || read_cb(cb_arg, dst, size) != size) {
		LOG_ERR("cannot read %s", key);
		ctl->load_err = -EIO;
	}

	return 0;
}

/** Take the roles of a controller that formed the network (5006 clauses 4.5.3 and 4.5.7.3). */
static void form(struct zwave_ctl *ctl)
{
	ctl->home.node_id = ZWAVE_CTL_NODE_ID;
	ctl->home.role = ROLE_FORMED | ROLE_PRIMARY;
	ctl->home.suc_id = ZWAVE_NODE_ID_UNINIT;
	if (can_be_suc(ctl)) {
		ctl->home.role |= ROLE_SIS;
		ctl->home.suc_id = ZWAVE_CTL_NODE_ID;
	}
}

/** Put the own entry in the node list; what others said of its neighbours stays. */
static int set_own_entry(struct zwave_ctl *ctl)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_ctl_node *node = entry(ctl, own_id(ctl));
	struct zwave_ctl_nif nif;
	int ret = zwave_nwk_nif_encode(ctl->nwk->info, zwave_mac_ch3(&ctl->nwk->mac), buf,
				       sizeof(buf));

	if (ret >= 0) {
		ret = zwave_nwk_nif_decode(buf, ret, &nif);
	}
	if (ret == 0) {
		memcpy(nif.node.neighbours, node->neighbours, sizeof(node->neighbours));
		*node = nif.node;
	}

	return ret;
}

/** Set or, with a data rate of 0, forget the priority route to a node, here and in settings. */
static int set_priority(struct zwave_ctl *ctl, uint8_t id,
			const struct zwave_ctl_priority *priority)
{
	char key[sizeof(STORE "/" STORE_PRIORITY "/255")];

	if (memcmp(&ctl->priority[id - 1], priority, sizeof(*priority)) == 0) {
		return 0;
	}
	ctl->priority[id - 1] = *priority;
	snprintf(key, sizeof(key), STORE "/" STORE_PRIORITY "/%u", id);

	return priority->rate != 0 ? settings_save_one(key, priority, sizeof(*priority))
				   : settings_delete(key);
}

/** Note whether a node has Network Layer Security, here and in settings. */
static int set_nls(struct zwave_ctl *ctl, uint8_t id, bool on)
{
	if (zwave_ctl_nls(ctl, id) == on) {
		return 0;
	}
	WRITE_BIT(ctl->nls[(id - 1) / BITS_PER_BYTE], (id - 1) % BITS_PER_BYTE, on);

	return settings_save_one(STORE "/" STORE_NLS, ctl->nls, sizeof(ctl->nls));
}

/** Forget every node. */
static void clear_nodes(struct zwave_ctl *ctl)
{
	for (uint16_t id; (id = zwave_ctl_next_lr_node(ctl, 0)) != 0;) {
		drop_lr_node(ctl, id);
	}
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		if (in_list(ctl, id)) {
			memset(entry(ctl, id), 0, sizeof(struct zwave_ctl_node));
			save_node(ctl, id);
			(void)set_priority(ctl, id, &(const struct zwave_ctl_priority){0});
			(void)set_nls(ctl, id, false);
		}
	}
}

/** Put the controller in a new network, on a HomeID of its own; the node list is empty. */
static int new_network(struct zwave_ctl *ctl)
{
	int ret;

	ctl->home.home_id = zwave_nwk_random_home_id();
	ctl->home.last_id = ZWAVE_CTL_NODE_ID;
	ctl->home.last_lr_id = 0;
	form(ctl);
	ret = set_own_entry(ctl);

	return ret != 0 ? ret : save_home(ctl);
}

/** Whether node @p a said that it reaches node @p b. */
static bool is_neighbour(struct zwave_ctl *ctl, uint8_t a, uint8_t b)
{
	return (entry(ctl, a)->neighbours[(b - 1) / BITS_PER_BYTE] &
		BIT((b - 1) % BITS_PER_BYTE)) != 0;
}

/** Set whether node @p a reaches node @p b. */
static void set_neighbour(struct zwave_ctl *ctl, uint8_t a, uint8_t b, bool on)
{
	WRITE_BIT(entry(ctl, a)->neighbours[(b - 1) / BITS_PER_BYTE], (b - 1) % BITS_PER_BYTE, on);
}

/** Whether two nodes reach each other, as one of them said: the older one was not asked again. */
static bool linked(struct zwave_ctl *ctl, uint8_t a, uint8_t b)
{
	return is_neighbour(ctl, a, b) || is_neighbour(ctl, b, a);
}

/** Drop a node from the node list, and from every node's neighbours. */
static void drop_node(struct zwave_ctl *ctl, uint8_t id)
{
	memset(entry(ctl, id), 0, sizeof(struct zwave_ctl_node));
	save_node(ctl, id);
	(void)set_priority(ctl, id, &(const struct zwave_ctl_priority){0});
	(void)set_nls(ctl, id, false);
	for (int i = 1; i <= ZWAVE_NODE_ID_MAX; i++) {
		if (is_neighbour(ctl, i, id)) {
			set_neighbour(ctl, i, id, false);
			save_node(ctl, i);
		}
	}
	if (ctl->home.suc_id == id) {
		ctl->home.suc_id = ZWAVE_NODE_ID_UNINIT;
		ctl->home.role &= ~ROLE_SIS;
		(void)save_home(ctl);
	}
}

/** Free NodeID for a new node, or 0: the next one, so that a removed one is not reused soon. */
static uint8_t free_id(struct zwave_ctl *ctl)
{
	for (int i = 0; i < ZWAVE_NODE_ID_MAX; i++) {
		uint8_t id = (ctl->home.last_id + i) % ZWAVE_NODE_ID_MAX + 1;

		if (!in_list(ctl, id)) {
			return id;
		}
	}

	return ZWAVE_NODE_ID_UNINIT;
}

/** The same for a node of Long Range. */
static uint16_t free_lr_id(struct zwave_ctl *ctl)
{
	const uint16_t max = zwave_ctl_lr_max_id(ctl);
	uint16_t id = ctl->home.last_lr_id;

	for (int i = ZWAVE_NODE_ID_LR_MIN; i <= max; i++) {
		id = IN_RANGE(id, ZWAVE_NODE_ID_LR_MIN, max - 1) ? id + 1 : ZWAVE_NODE_ID_LR_MIN;
		if (!in_lr_list(ctl, id)) {
			return id;
		}
	}

	return ZWAVE_NODE_ID_UNINIT;
}

/** Go to a step and give it a time; the timer's function acts by step. */
static void enter_step(struct zwave_ctl *ctl, enum ctl_step step, k_timeout_t timeout)
{
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->step = step;
	/* The timer of the last step may be waiting in the queue already: see work_fn(). */
	ctl->due = sys_timepoint_calc(timeout);
	k_work_reschedule_for_queue(&ctl->nwk->workq, &ctl->work, timeout);
	k_mutex_unlock(&ctl->lock);
}

/** Do nothing further; NWI mode ends, unless SmartStart needs it. */
static void go_idle(struct zwave_ctl *ctl)
{
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->mode = MODE_IDLE;
	ctl->step = STEP_WAIT;
	/* Cancelled in its own function it could not start again; it does nothing when idle. */
	if ((k_work_delayable_busy_get(&ctl->work) & K_WORK_RUNNING) == 0) {
		(void)k_work_cancel_delayable(&ctl->work);
	}
	k_work_reschedule_for_queue(&ctl->nwk->workq, &ctl->nwi_work, K_NO_WAIT);
	zwave_nwk_update_promiscuous(ctl->nwk);
	k_mutex_unlock(&ctl->lock);
}

/**
 * @brief Tell the network which NWI mode is needed now, if that changed or half of it is over;
 *	  the first time twice, as nothing acknowledges it.
 */
static void nwi_work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct zwave_ctl *ctl = CONTAINER_OF(dwork, struct zwave_ctl, nwi_work);
	uint8_t minutes = 0;
	int ret;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	/* Nothing repeats for the nodes of Long Range. */
	if (ctl->smart_start || (ctl->mode == MODE_SMART_START && !ctl->lr)) {
		minutes = NWI_SMART_START_MIN;
	} else if (ctl->mode == MODE_ADD && ctl->wide) {
		minutes = NWI_ADD_MIN;
	}
	if (minutes == 0 && !ctl->nwi_on) {
		k_mutex_unlock(&ctl->lock);
		return;
	}
	if (minutes != 0) {
		k_work_reschedule_for_queue(&ctl->nwk->workq, dwork,
					    ctl->nwi_on ? K_MINUTES(minutes / 2) : NWI_REPEAT);
	}
	ctl->nwi_on = minutes != 0;
	k_mutex_unlock(&ctl->lock);

	ret = zwave_nwk_send_nwi_mode(ctl->nwk, minutes);
	if (ret != 0) {
		LOG_WRN("Set NWI Mode failed: %d", ret);
	}
}

/** Start or stop a mode that waits for a node; see @ref zwave_ctl_add_node. */
static int set_mode(struct zwave_ctl *ctl, enum ctl_mode mode, enum zwave_ctl_scope scope)
{
	int ret = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode != MODE_IDLE && (ctl->step != STEP_WAIT || ctl->mode == MODE_LEARN)) {
		ret = -EBUSY;
	} else if (scope != ZWAVE_CTL_OFF) {
		ctl->mode = mode;
		ctl->shift = false;
		ctl->only_id = ZWAVE_NODE_ID_UNINIT;
		ctl->wide = scope == ZWAVE_CTL_WIDE;
		/* No NWI mode for removing: tell the network so (5006 Figure 4.31). */
		ctl->nwi_on = ctl->nwi_on || (mode == MODE_REMOVE && ctl->wide);
		k_work_reschedule_for_queue(&ctl->nwk->workq, &ctl->nwi_work, K_NO_WAIT);
		/* Joining nodes are on HomeIDs of their own. */
		zwave_nwk_update_promiscuous(ctl->nwk);
		enter_step(ctl, STEP_WAIT, K_NO_WAIT);
	} else if (ctl->mode == mode || (ctl->mode == MODE_SMART_START && mode == MODE_ADD)) {
		go_idle(ctl);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_add_node(struct zwave_ctl *ctl, enum zwave_ctl_scope scope)
{
	if (scope != ZWAVE_CTL_OFF && !is_primary(ctl) && !is_inclusion(ctl)) {
		return -EPERM;
	}

	return set_mode(ctl, MODE_ADD, scope);
}

int zwave_ctl_remove_node(struct zwave_ctl *ctl, enum zwave_ctl_scope scope)
{
	if (scope != ZWAVE_CTL_OFF && !is_primary(ctl) && !is_inclusion(ctl)) {
		return -EPERM;
	}

	return set_mode(ctl, MODE_REMOVE, scope);
}

int zwave_ctl_remove_specific(struct zwave_ctl *ctl, enum zwave_ctl_scope scope, uint16_t node_id)
{
	int ret;

	if (scope != ZWAVE_CTL_OFF && !in_list(ctl, node_id) && !in_lr_list(ctl, node_id)) {
		return -ENOENT;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = zwave_ctl_remove_node(ctl, scope);
	if (ret == 0) {
		ctl->only_id = node_id;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

/** Add a controller, or take one of the network, and give it the primary role. */
static int shift_primary(struct zwave_ctl *ctl, enum zwave_ctl_scope scope)
{
	int ret;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = set_mode(ctl, MODE_ADD, scope);
	if (ret == 0) {
		ctl->shift = scope != ZWAVE_CTL_OFF;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_shift_primary(struct zwave_ctl *ctl, enum zwave_ctl_scope scope)
{
	/* With a SIS, whoever has it is the one that gives out NodeIDs. */
	if (scope != ZWAVE_CTL_OFF &&
	    (!is_primary(ctl) || ctl->home.suc_id != ZWAVE_NODE_ID_UNINIT)) {
		return -EPERM;
	}

	return shift_primary(ctl, scope);
}

int zwave_ctl_create_primary(struct zwave_ctl *ctl, enum zwave_ctl_scope scope)
{
	if (scope != ZWAVE_CTL_OFF && (!is_suc(ctl) || (ctl->home.role & ROLE_PRIMARY) != 0)) {
		return -EPERM;
	}

	return shift_primary(ctl, scope);
}

int zwave_ctl_smart_start(struct zwave_ctl *ctl, bool on)
{
	if (on && !is_primary(ctl)) {
		return -EPERM;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->smart_start = on;
	zwave_nwk_update_promiscuous(ctl->nwk);
	k_work_reschedule_for_queue(&ctl->nwk->workq, &ctl->nwi_work, K_NO_WAIT);
	k_mutex_unlock(&ctl->lock);

	return 0;
}

int zwave_ctl_smart_start_add(struct zwave_ctl *ctl, uint32_t nwi_home_id, uint32_t auth_home_id,
			      bool lr)
{
	int ret;

	if (!is_primary(ctl)) {
		return -EPERM;
	}
	if (lr && !zwave_ctl_has_lr(ctl)) {
		return -ENOTSUP;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = set_mode(ctl, MODE_SMART_START, ZWAVE_CTL_WIDE);
	if (ret == 0) {
		ctl->lr = lr;
		ctl->nwi_home_id = nwi_home_id;
		/* zwave-js gives the bytes of the DSK with these bits the other way round. */
		ctl->auth_home_id = (auth_home_id | AUTH_HOME_ID_SET) & ~AUTH_HOME_ID_CLEAR;
		enter_step(ctl, STEP_WAIT, SMART_START_WAIT);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

/** Whether the node to add gets the NodeID of a failed one. */
static bool is_replacing(const struct zwave_ctl *ctl)
{
	return ctl->mode == MODE_ADD && ctl->only_id != ZWAVE_NODE_ID_UNINIT;
}

/** Done with the node: end the mode, or wait for another one after a failure. */
static void finish(struct zwave_ctl *ctl, enum zwave_ctl_event event, uint16_t node_id)
{
	if (event == ZWAVE_CTL_EVT_NODE_FAILED && ctl->mode != MODE_SMART_START &&
	    !is_replacing(ctl)) {
		enter_step(ctl, STEP_WAIT, TP_REPEAT);
	} else {
		go_idle(ctl);
	}
	ctl->cb->event(ctl, event, node_id);
}

/** Send Assign IDs to a node, on its HomeID or, with @p home_id 0, on this network's. */
static int assign_ids(struct zwave_ctl *ctl, uint32_t home_id, uint32_t ack_home_id, uint8_t dst,
		      uint8_t new_id)
{
	uint8_t cmd[ASSIGN_ID_LEN] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, new_id};

	if (new_id != ZWAVE_NODE_ID_UNINIT) {
		sys_put_be32(ctl->home.home_id, &cmd[ASSIGN_ID_HOME]);
	}
	if (ctl->route.hops != 0) {
		return zwave_nwk_send_via(ctl->nwk, home_id, dst, &ctl->route, cmd, sizeof(cmd));
	}

	return zwave_nwk_send_direct(ctl->nwk, home_id, ack_home_id, dst, cmd, sizeof(cmd), true,
				     ctl->rate, 0);
}

/** Send a NOP to a node, the way its Node Information Frame came; 0 if it answers. */
static int nop(struct zwave_ctl *ctl, uint8_t dst)
{
	static const uint8_t cmd[] = {ZWAVE_CC_NO_OPERATION};

	if (ctl->route.hops != 0) {
		return zwave_nwk_send_via(ctl->nwk, 0, dst, &ctl->route, cmd, sizeof(cmd));
	}

	return zwave_nwk_send_direct(ctl->nwk, 0, 0, dst, cmd, sizeof(cmd), true, ctl->rate, 0);
}

/**
 * @brief Whether a round of the neighbour discovery of @c ctl->node_id asks for node @p id: the
 *	  AL nodes first, then the FL nodes, which take a beam each.
 */
static bool probes(struct zwave_ctl *ctl, uint8_t id, bool fl)
{
	if (id == ctl->node_id || !in_list(ctl, id)) {
		return false;
	}

	return fl ? zwave_ctl_node_fl_interval_ms(entry(ctl, id)) != 0
		  : zwave_ctl_node_listening(entry(ctl, id));
}

/**
 * @brief Ask a node which nodes it reaches (5006 clause 4.3.2.4).
 *
 * @param ctl The controller.
 * @param fl Whether to ask for the FL nodes instead of the AL ones.
 * @return 0, -ENOENT if there is none to ask for or the node sends no beams for it, or the error of
 * @ref zwave_nwk_send.
 */
static int find_neighbours(struct zwave_ctl *ctl, bool fl)
{
	uint8_t cmd[DL_PARAM + 1 + ZWAVE_NWK_NODE_MASK_SIZE + 2] = {
		ZWAVE_CC_PROTOCOL,
		ZWAVE_CMD_FIND_NODES_IN_RANGE,
	};
	uint8_t *mask = &cmd[DL_PARAM + 1];
	uint8_t mask_len = 0;
	int count = 0;
	int ret;

	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		if (probes(ctl, id, fl) &&
		    (!fl || zwave_ctl_node_beams(entry(ctl, ctl->node_id)))) {
			mask[(id - 1) / BITS_PER_BYTE] |= BIT((id - 1) % BITS_PER_BYTE);
			mask_len = (id - 1) / BITS_PER_BYTE + 1;
			count++;
		}
	}
	if (count == 0) {
		return -ENOENT;
	}
	/*
	 * Speed Present stays 0, unlike 5006 clause 4.3.2.4.1 asks: Silicon Labs' nodes ignore the
	 * whole command when it is set, and use the Data rate that follows either way.
	 */
	cmd[DL_PARAM] = FIELD_PREP(FIND_MASK_LEN, mask_len);
	/* 250 ms nodes may be asked for with the longer beam (5006 clause 4.3.2.4). */
	mask[mask_len] = fl ? WAKE_UP_1000MS : WAKE_UP_NONE;
	mask[mask_len + 1] =
		FIELD_PREP(FIND_DATA_RATE, RATE_CODE(zwave_nwk_default_rate(ctl->nwk)));

	ctl->fl_round = fl;
	enter_step(ctl, STEP_FIND,
		   K_MSEC(DISCOVERY_MS + count * (fl ? DISCOVERY_FL_NODE_MS : DISCOVERY_NODE_MS)));
	ret = ctl_send(ctl, ctl->node_id, cmd, DL_PARAM + 1 + mask_len + 2);
	if (ret != 0) {
		LOG_WRN("Find Nodes in Range to %u failed: %d", ctl->node_id, ret);
	}

	return ret;
}

/** Take the answer to @ref find_neighbours; it also settles what the others said before. */
static void take_neighbours(struct zwave_ctl *ctl, const uint8_t *mask, uint8_t mask_len)
{
	struct zwave_ctl_node *node = entry(ctl, ctl->node_id);

	k_mutex_lock(&ctl->lock, K_FOREVER);
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		const int byte = (id - 1) / BITS_PER_BYTE;
		const uint8_t bit = BIT((id - 1) % BITS_PER_BYTE);

		if (!probes(ctl, id, ctl->fl_round)) {
			continue;
		}
		if (byte < mask_len && (mask[byte] & bit) != 0) {
			node->neighbours[byte] |= bit;
			continue;
		}
		node->neighbours[byte] &= ~bit;
		if (is_neighbour(ctl, id, ctl->node_id)) {
			set_neighbour(ctl, id, ctl->node_id, false);
			save_node(ctl, id);
		}
	}
	k_mutex_unlock(&ctl->lock);
	save_node(ctl, ctl->node_id);
}

/** Send a command of one parameter. */
static int send_byte(struct zwave_ctl *ctl, uint8_t dst, enum zwave_protocol_cmd command,
		     uint8_t value)
{
	const uint8_t cmd[] = {ZWAVE_CC_PROTOCOL, command, value};

	return ctl_send(ctl, dst, cmd, sizeof(cmd));
}

/**
 * @brief Send what the node list says of a node: New Node Registered or, with the next sequence
 *	  number, Transfer Node Information. Generic Device Class 0 for a node that is not there.
 *
 * @param ctl The controller.
 * @param dst Destination.
 * @param command Which of the two.
 * @param id The node.
 * @param ccs Its Command Classes, or NULL.
 * @param ccs_len Their number.
 */
static int send_node(struct zwave_ctl *ctl, uint8_t dst, enum zwave_protocol_cmd command,
		     uint8_t id, const uint8_t *ccs, uint8_t ccs_len)
{
	const struct zwave_ctl_node *node = entry(ctl, id);
	uint8_t cmd[ZWAVE_RADIO_MAX_FRAME_SIZE] = {ZWAVE_CC_PROTOCOL, command};
	uint8_t len = DL_PARAM;

	if (command == ZWAVE_CMD_TRANSFER_NODE_INFO) {
		cmd[len++] = ++ctl->copy_seq;
	}
	cmd[len++] = id;
	memcpy(&cmd[len], node->capability, sizeof(node->capability));
	len += sizeof(node->capability);
	if (is_controller(node)) {
		cmd[len++] = node->basic;
	}
	cmd[len++] = node->generic;
	cmd[len++] = node->specific;
	if (ccs_len != 0) {
		memcpy(&cmd[len], ccs, ccs_len);
	}

	return ctl_send(ctl, dst, cmd, len + ccs_len);
}

/** Send the neighbours of a node: New Range Registered or Transfer Range Information. */
static int send_range(struct zwave_ctl *ctl, uint8_t dst, enum zwave_protocol_cmd command,
		      uint8_t id)
{
	uint8_t cmd[DL_PARAM + 3 + ZWAVE_NWK_NODE_MASK_SIZE] = {ZWAVE_CC_PROTOCOL, command};
	uint8_t len = DL_PARAM;
	uint8_t mask_len = ZWAVE_NWK_NODE_MASK_SIZE;

	while (mask_len > 1 && entry(ctl, id)->neighbours[mask_len - 1] == 0) {
		mask_len--;
	}
	if (command == ZWAVE_CMD_TRANSFER_RANGE_INFO) {
		cmd[len++] = ++ctl->copy_seq;
	}
	cmd[len++] = id;
	cmd[len++] = mask_len;
	memcpy(&cmd[len], entry(ctl, id)->neighbours, mask_len);

	return ctl_send(ctl, dst, cmd, len + mask_len);
}

/** Tell the SUC, if it is another controller, that a node left (5006 4.5.8.2 and 4.5.9.2). */
static void tell_removed(struct zwave_ctl *ctl, uint8_t id)
{
	if (has_other_suc(ctl) &&
	    send_node(ctl, ctl->home.suc_id, ZWAVE_CMD_NEW_NODE_REGISTERED, id, NULL, 0) != 0) {
		LOG_WRN("the SUC does not know that node %u left", id);
	}
}

/** Tell a controller which node is the SUC, unless it is that one (5006 clause 4.3.2.17). */
static int send_suc_id(struct zwave_ctl *ctl, uint8_t dst)
{
	const uint8_t cmd[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SUC_NODE_ID, ctl->home.suc_id,
			       (ctl->home.role & ROLE_SIS) != 0 ? SUC_CAP_SIS : 0};

	return dst == ctl->home.suc_id ? 0 : ctl_send(ctl, dst, cmd, sizeof(cmd));
}

/** Be the SUC, and tell the other controllers, but for @p except (5006 clause 4.5.7.3). */
static int take_suc(struct zwave_ctl *ctl, bool sis, uint8_t except)
{
	int ret;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->home.suc_id = own_id(ctl);
	WRITE_BIT(ctl->home.role, LOG2(ROLE_SIS), sis);
	ret = save_home(ctl);
	k_mutex_unlock(&ctl->lock);
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX && ret == 0; id++) {
		if (id != except && id != own_id(ctl) && in_list(ctl, id) &&
		    is_controller(entry(ctl, id)) && send_suc_id(ctl, id) != 0) {
			LOG_WRN("node %u does not know the SUC", id);
		}
	}

	return ret;
}

/** Send the next command of the table to @c ctl->peer, or what ends it. */
static void copy_next(struct zwave_ctl *ctl);

/** The table went to the other controller, or not: end what it was for. */
static void copy_end(struct zwave_ctl *ctl, bool ok)
{
	if (ctl->mode == MODE_SERVE) {
		(void)send_byte(ctl, ctl->peer, ZWAVE_CMD_TRANSFER_END,
				ok ? TRANSFER_UPDATE_DONE : TRANSFER_FAILED);
		go_idle(ctl);
		return;
	}
	if (!ok) {
		LOG_WRN("node %u did not take the node list", ctl->peer);
	}
	if (ok && ctl->shift) {
		ok = send_byte(ctl, ctl->peer, ZWAVE_CMD_TRANSFER_NEW_PRIMARY,
			       ctl->nwk->info->generic) == 0;
		if (ok) {
			ctl->home.role &= ~ROLE_PRIMARY;
			(void)save_home(ctl);
		}
	}
	/* After that, with which the new primary controller forgets a SUC that hands over all. */
	if (ok && ctl->home.suc_id != ZWAVE_NODE_ID_UNINIT) {
		ok = send_suc_id(ctl, ctl->peer) == 0;
	}
	(void)send_byte(ctl, ctl->peer, ZWAVE_CMD_TRANSFER_END,
			!ok          ? TRANSFER_FAILED
			: ctl->shift ? TRANSFER_OK
				     : TRANSFER_UPDATE_DONE);
	if (ctl->shift) {
		finish(ctl, ok ? ZWAVE_CTL_EVT_PRIMARY_SHIFTED : ZWAVE_CTL_EVT_NODE_FAILED,
		       ctl->peer);
	} else {
		finish(ctl, ZWAVE_CTL_EVT_NODE_ADDED, ctl->peer);
	}
}

static void copy_next(struct zwave_ctl *ctl)
{
	const bool serve = ctl->mode == MODE_SERVE;
	uint8_t exist[DL_PARAM + 2 + ZWAVE_NWK_NODE_MASK_SIZE] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NODES_EXIST, NODES_EXIST_ALL,
		ZWAVE_NWK_NODE_MASK_SIZE};
	int ret;

	for (; ctl->copy_at < COPY_COMMANDS; ctl->copy_at++) {
		/* An update takes node by node, a replication all the ranges after the nodes. */
		const uint8_t id =
			1 + (serve ? ctl->copy_at / 2 : ctl->copy_at % ZWAVE_NODE_ID_MAX);
		const bool range =
			serve ? ctl->copy_at % 2 != 0 : ctl->copy_at >= ZWAVE_NODE_ID_MAX;

		if (!in_list(ctl, id)) {
			continue;
		}
		enter_step(ctl, STEP_COPY, PEER_TIMEOUT);
		if (range) {
			ret = send_range(ctl, ctl->peer,
					 serve ? ZWAVE_CMD_NEW_RANGE_REGISTERED
					       : ZWAVE_CMD_TRANSFER_RANGE_INFO,
					 id);
		} else {
			ret = send_node(ctl, ctl->peer,
					serve ? ZWAVE_CMD_NEW_NODE_REGISTERED
					      : ZWAVE_CMD_TRANSFER_NODE_INFO,
					id, NULL, 0);
		}
		if (ret != 0) {
			copy_end(ctl, false);
		}
		return;
	}
	if (!serve) {
		copy_end(ctl, true);
		return;
	}
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		WRITE_BIT(exist[DL_PARAM + 2 + (id - 1) / BITS_PER_BYTE], (id - 1) % BITS_PER_BYTE,
			  in_list(ctl, id));
	}
	enter_step(ctl, STEP_EXIST, PEER_TIMEOUT);
	if (ctl_send(ctl, ctl->peer, exist, sizeof(exist)) != 0) {
		copy_end(ctl, false);
	}
}

/** Give the whole node list to a controller, as the mode asks. */
static void copy_start(struct zwave_ctl *ctl, uint8_t peer)
{
	ctl->peer = peer;
	ctl->copy_at = 0;
	ctl->copy_seq = sys_rand32_get();
	ctl->done_seq = 0;
	copy_next(ctl);
}

/** The node being added has its neighbours: tell the SUC of it, and it of the SUC. */
static void added(struct zwave_ctl *ctl)
{
	const uint8_t id = ctl->node_id;

	if (has_other_suc(ctl) &&
	    (send_node(ctl, ctl->home.suc_id, ZWAVE_CMD_NEW_NODE_REGISTERED, id, ctl->ccs,
		       ctl->ccs_len) != 0 ||
	     send_range(ctl, ctl->home.suc_id, ZWAVE_CMD_NEW_RANGE_REGISTERED, id) != 0)) {
		LOG_WRN("the SUC does not know node %u", id);
	}
	if (is_controller(entry(ctl, id))) {
		copy_start(ctl, id);
		return;
	}
	if (ctl->home.suc_id != ZWAVE_NODE_ID_UNINIT &&
	    zwave_ctl_assign_suc_return_routes(ctl, id, NULL) != 0) {
		LOG_WRN("node %u did not get its routes to the SUC", id);
	}
	finish(ctl, ZWAVE_CTL_EVT_NODE_ADDED, id);
}

/** End the neighbour discovery. A node being added is in the network either way. */
static void discovery_end(struct zwave_ctl *ctl, bool ok)
{
	const uint8_t id = ctl->node_id;

	if (!ok) {
		LOG_WRN("node %u did not complete neighbour discovery", id);
	}
	switch (ctl->mode) {
	case MODE_ADD:
	case MODE_SMART_START:
		added(ctl);
		break;
	case MODE_LOST:
		ok = zwave_ctl_assign_suc_return_routes(ctl, id, NULL) == 0;
		(void)send_byte(ctl, id, ZWAVE_CMD_TRANSFER_END,
				ok ? TRANSFER_OK : TRANSFER_FAILED);
		go_idle(ctl);
		break;
	default:
		finish(ctl, ok ? ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED : ZWAVE_CTL_EVT_NEIGHBOURS_FAILED,
		       id);
		break;
	}
}

/** Ask the SUC for its node list (5006 clause 4.5.9.1). */
static void sync_start(struct zwave_ctl *ctl);

/** How long this controller may not ask the SUC for an update. */
static k_timeout_t update_hold(const struct zwave_ctl *ctl)
{
	return ctl->held_suc == ctl->home.suc_id ? sys_timepoint_timeout(ctl->update_after)
						 : K_NO_WAIT;
}

/** Obey what the Transfer End of the SUC asks before the next update (5006 Table 4.43). */
static void hold_updates(struct zwave_ctl *ctl, uint8_t status)
{
	if (status != TRANSFER_ABORTED && status != TRANSFER_WAIT && status != TRANSFER_DISABLED) {
		return;
	}
	ctl->held_suc = ctl->home.suc_id;
	ctl->update_after =
		sys_timepoint_calc(status == TRANSFER_DISABLED ? K_FOREVER : SIS_BACKOFF);
}

/** The update from the SUC ended; an inclusion controller goes on to get a NodeID. */
static void sync_end(struct zwave_ctl *ctl, bool ok)
{
	if (ctl->mode != MODE_ADD) {
		finish(ctl, ok ? ZWAVE_CTL_EVT_UPDATED : ZWAVE_CTL_EVT_UPDATE_FAILED,
		       ctl->home.suc_id);
		return;
	}
	if (ok) {
		enter_step(ctl, STEP_RESERVE, PEER_TIMEOUT);
		ok = send_byte(ctl, ctl->home.suc_id, ZWAVE_CMD_RESERVE_NODE_IDS, 1) == 0;
	}
	if (!ok) {
		LOG_WRN("the SIS gives no NodeID");
		if (K_TIMEOUT_EQ(update_hold(ctl), K_FOREVER)) {
			go_idle(ctl);
		} else {
			enter_step(ctl, STEP_WAIT, SIS_BACKOFF);
		}
		ctl->cb->event(ctl, ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
	}
}

static void sync_start(struct zwave_ctl *ctl)
{
	static const uint8_t cmd[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_UPDATE_START};

	enter_step(ctl, STEP_TAKE, PEER_TIMEOUT);
	if (ctl_send(ctl, ctl->home.suc_id, cmd, sizeof(cmd)) != 0) {
		sync_end(ctl, false);
	}
}

/** Learn mode ended: back to the own network if it brought no other. */
static void learn_finish(struct zwave_ctl *ctl, enum zwave_ctl_event event)
{
	if (zwave_nwk_node_id(ctl->nwk) == ZWAVE_NODE_ID_UNINIT) {
		zwave_nwk_set_address(ctl->nwk, ctl->home.home_id, own_id(ctl));
	}
	go_idle(ctl);
	/* A network joined again starts afresh. */
	ctl->held_suc = ZWAVE_NODE_ID_UNINIT;
	if (event == ZWAVE_CTL_EVT_LEARN_DONE && (ctl->home.role & ROLE_PRIMARY) != 0 &&
	    ctl->home.suc_id == ZWAVE_NODE_ID_UNINIT && can_be_suc(ctl)) {
		/* Handed the primary role in a network without a SUC (5006 clause 4.5.7.3). */
		(void)take_suc(ctl, true, ZWAVE_NODE_ID_UNINIT);
	}
	ctl->cb->event(ctl, event, own_id(ctl));
}

/** A step took too long. */
static void step_timeout(struct zwave_ctl *ctl, enum ctl_step step)
{
	switch (step) {
	case STEP_COPY:
	case STEP_EXIST:
		copy_end(ctl, false);
		break;
	case STEP_TAKE:
		if (ctl->mode == MODE_LEARN) {
			/* The controller is in the network, with or without its node list. */
			LOG_WRN("the node list did not come");
			learn_finish(ctl, ctl->joined ? ZWAVE_CTL_EVT_LEARN_DONE
						      : ZWAVE_CTL_EVT_LEARN_FAILED);
			break;
		}
		__fallthrough;
	case STEP_RESERVE:
		sync_end(ctl, false);
		break;
	case STEP_SUC_ACK:
		finish(ctl, ZWAVE_CTL_EVT_SUC_REFUSED, ctl->peer);
		break;
	case STEP_FAREWELL:
		if (new_network(ctl) != 0) {
			LOG_ERR("no new network");
		}
		zwave_nwk_set_address(ctl->nwk, ctl->home.home_id, own_id(ctl));
		learn_finish(ctl, ZWAVE_CTL_EVT_LEFT);
		break;
	default:
		discovery_end(ctl, false);
		break;
	}
}

/** Broadcast a Transfer Presentation, for the nodes in learn mode (5006 clause 4.3.2.8). */
static void present(struct zwave_ctl *ctl)
{
	const uint8_t tp[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION,
			      TP_OPT_NWI |
				      (ctl->mode == MODE_ADD ? TP_OPT_INCLUDE : TP_OPT_EXCLUDE)};
	int ret = zwave_nwk_send_direct(ctl->nwk, 0, 0, ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp),
					false, zwave_nwk_default_rate(ctl->nwk), 0);

	if (ret != 0) {
		LOG_WRN("Transfer Presentation failed: %d", ret);
	}
}

/** The timer: repeat the Transfer Presentation, start what was asked for, or give up a step. */
static void work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct zwave_ctl *ctl = CONTAINER_OF(dwork, struct zwave_ctl, work);
	enum ctl_mode mode;
	enum ctl_step step;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	mode = sys_timepoint_expired(ctl->due) ? ctl->mode : MODE_IDLE;
	step = ctl->step;
	if (step == STEP_WAIT && (mode == MODE_ADD || mode == MODE_REMOVE)) {
		if (mode == MODE_REMOVE || !is_inclusion(ctl) || ctl->reserved_id != 0 ||
		    is_replacing(ctl)) {
			enter_step(ctl, STEP_WAIT, TP_REPEAT);
			k_mutex_unlock(&ctl->lock);
			present(ctl);
			return;
		}
		/* An inclusion controller needs a NodeID first (5006 Figure 4.38). */
		const k_timeout_t hold = update_hold(ctl);

		if (K_TIMEOUT_EQ(hold, K_FOREVER)) {
			k_mutex_unlock(&ctl->lock);
			go_idle(ctl);
			ctl->cb->event(ctl, ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
			return;
		}
		if (!K_TIMEOUT_EQ(hold, K_NO_WAIT)) {
			enter_step(ctl, STEP_WAIT, hold);
			k_mutex_unlock(&ctl->lock);
			return;
		}
		ctl->step = STEP_START;
		k_mutex_unlock(&ctl->lock);
		sync_start(ctl);
		return;
	}
	k_mutex_unlock(&ctl->lock);

	if (mode == MODE_IDLE || (mode == MODE_LEARN && step == STEP_WAIT)) {
		return;
	}
	if (mode == MODE_SMART_START && step == STEP_WAIT) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
	} else if (step != STEP_START) {
		step_timeout(ctl, step);
	} else if (mode == MODE_SYNC) {
		sync_start(ctl);
	} else {
		const bool fl_only = mode == MODE_UPDATE && ctl->fl_only;
		const int ret = find_neighbours(ctl, fl_only);

		if (ret != 0) {
			/* Without FL nodes there is nothing to find. */
			discovery_end(ctl, fl_only && ret == -ENOENT);
		}
	}
}

/** Add the node that sent @p nif (5006 Figures 4.21, 4.22, 4.26 and 4.27). */
static void include(struct zwave_ctl *ctl, const struct zwave_mac_frame *f,
		    const struct zwave_ctl_nif *nif)
{
	const uint32_t home_id = ctl->mode == MODE_SMART_START ? ctl->auth_home_id : f->home_id;
	const bool replace = is_replacing(ctl);
	uint8_t id = replace ? ctl->only_id : is_inclusion(ctl) ? ctl->reserved_id : free_id(ctl);

	ctl->reserved_id = ZWAVE_NODE_ID_UNINIT;
	if (id == ZWAVE_NODE_ID_UNINIT) {
		LOG_WRN("no NodeID left");
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	/* Before the node may have it, so that it is never given out twice. */
	ctl->home.last_id = replace ? ctl->home.last_id : id;
	if (save_home(ctl) != 0) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
		return;
	}

	/* The ACK may get lost while the node takes its IDs: the NOP decides. */
	(void)assign_ids(ctl, home_id, 0, f->src, id);
	if (nop(ctl, id) != 0) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->node_id = id;
	if (replace) {
		drop_node(ctl, id);
	}
	*entry(ctl, id) = nif->node;
	ctl->ccs_len = MIN(nif->cmd_classes_len, sizeof(ctl->ccs));
	memcpy(ctl->ccs, nif->cmd_classes, ctl->ccs_len);
	ctl->nwk->last_rate[id] = ctl->route.hops == 0 ? ctl->rate + 1 : 0;
	k_mutex_unlock(&ctl->lock);
	zwave_nwk_set_last_route(ctl->nwk, id, ctl->route.hops != 0 ? &ctl->route : NULL);
	save_node(ctl, id);

	if (ctl->cb->node_info != NULL) {
		ctl->cb->node_info(ctl, id, nif);
	}
	if (find_neighbours(ctl, false) != 0) {
		discovery_end(ctl, false);
	}
}

/** Remove the node that sent a Node Information Frame (5006 Figures 4.29 to 4.31). */
static void exclude(struct zwave_ctl *ctl, const struct zwave_mac_frame *f,
		    const struct zwave_ctl_nif *nif)
{
	static const uint8_t end[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_END, TRANSFER_OK};
	bool foreign = f->home_id != ctl->home.home_id;
	uint8_t id = foreign ? ZWAVE_NODE_ID_UNINIT : f->src;

	/* A foreign node hears this network's HomeID and answers on its own. */
	if (assign_ids(ctl, 0, foreign ? f->home_id : 0, f->src, ZWAVE_NODE_ID_UNINIT) != 0 ||
	    (!foreign && nop(ctl, f->src) == 0)) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	if (is_controller(&nif->node) && ctl->route.hops == 0) {
		(void)zwave_nwk_send_no_home(ctl->nwk, end, sizeof(end), ctl->rate);
	}
	if (!foreign) {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		drop_node(ctl, f->src);
		k_mutex_unlock(&ctl->lock);
		tell_removed(ctl, f->src);
	}
	if (ctl->cb->node_info != NULL) {
		ctl->cb->node_info(ctl, id, nif);
	}
	finish(ctl, ZWAVE_CTL_EVT_NODE_REMOVED, id);
}

/**
 * @brief Handle a Node Information Frame, or an Exclude or SmartStart Inclusion Request, which
 *	  say the same, by mode.
 */
static void node_info(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		      uint8_t len)
{
	const bool own = f->home_id == ctl->home.home_id;
	const bool joining = f->src == ZWAVE_NODE_ID_UNINIT || f->src == ZWAVE_NODE_ID_JOINING;
	const bool included =
		!joining && f->src <= ZWAVE_NODE_ID_MAX && !(own && f->src == own_id(ctl));
	struct zwave_ctl_nif nif;
	enum ctl_mode mode;
	/* A controller of this network in learn mode gets the node list. */
	bool copy = false;
	bool ours = false;

	if (zwave_nwk_nif_decode(p, len, &nif) != 0 || nif.node.generic == 0) {
		return;
	}

	k_mutex_lock(&ctl->lock, K_FOREVER);
	mode = ctl->step == STEP_WAIT ? ctl->mode : MODE_IDLE;
	switch (p[DL_CMD]) {
	case ZWAVE_CMD_NODE_INFO:
		copy = mode == MODE_ADD && !is_replacing(ctl) && own && in_list(ctl, f->src) &&
		       included && is_controller(entry(ctl, f->src)) && is_primary(ctl);
		ours = copy || (mode == MODE_REMOVE && included) ||
		       (mode == MODE_ADD && joining &&
			(!is_inclusion(ctl) || is_replacing(ctl) ||
			 ctl->reserved_id != ZWAVE_NODE_ID_UNINIT) &&
			(!ctl->shift || is_controller(&nif.node)));
		break;
	case ZWAVE_CMD_EXCLUDE_REQUEST:
		ours = mode == MODE_REMOVE && included && own;
		break;
	case ZWAVE_CMD_SMART_START_INCLUDE:
		ours = mode == MODE_SMART_START && !ctl->lr && joining &&
		       f->home_id == ctl->nwi_home_id;
		break;
	default:
		break;
	}
	if (mode == MODE_REMOVE && ctl->only_id != ZWAVE_NODE_ID_UNINIT &&
	    !(own && f->src == ctl->only_id)) {
		ours = false;
	}
	if (ours) {
		ctl->step = STEP_ASSIGN;
		ctl->rate = f->rate;
		ctl->route = ctl->nwk->rx_route;
		(void)k_work_cancel_delayable(&ctl->work);
	}
	k_mutex_unlock(&ctl->lock);

	if (ours) {
		ctl->cb->event(ctl, ZWAVE_CTL_EVT_NODE_FOUND, own ? f->src : ZWAVE_NODE_ID_UNINIT);
	}
	if (copy) {
		copy_start(ctl, f->src);
	} else if (ours && mode == MODE_REMOVE) {
		exclude(ctl, f, &nif);
	} else if (ours) {
		include(ctl, f, &nif);
	} else if (p[DL_CMD] == ZWAVE_CMD_NODE_INFO && own && in_list(ctl, f->src) &&
		   ctl->cb->node_info != NULL) {
		/* Not expected by the network layer: for the application (5006 4.3.2.1.3). */
		ctl->cb->node_info(ctl, f->src, &nif);
	}
}

bool zwave_ctl_has_lr(const struct zwave_ctl *ctl)
{
	const enum zwave_radio_region region = ctl->nwk->mac.region;

	return IS_ENABLED(CONFIG_ZWAVE_NWK_LR) &&
	       (region == ZWAVE_RADIO_REGION_US_LR_A || region == ZWAVE_RADIO_REGION_US_LR_B ||
		region == ZWAVE_RADIO_REGION_EU_LR_A || region == ZWAVE_RADIO_REGION_EU_LR_B);
}

uint16_t zwave_ctl_next_lr_node(struct zwave_ctl *ctl, uint16_t after)
{
	uint16_t next = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	for (int i = 0; i < ARRAY_SIZE(ctl->lr_nodes); i++) {
		const uint16_t id = ctl->lr_nodes[i].id;

		if (id > after && (next == 0 || id < next)) {
			next = id;
		}
	}
	k_mutex_unlock(&ctl->lock);

	return next;
}

uint16_t zwave_ctl_lr_max_id(const struct zwave_ctl *ctl)
{
	return ctl->home.lr_max_id != 0 ? ctl->home.lr_max_id : ZWAVE_NODE_ID_LR_MAX;
}

int zwave_ctl_set_lr_max_id(struct zwave_ctl *ctl, uint16_t max_id)
{
	int ret;

	if (!IN_RANGE(max_id, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX)) {
		return -EINVAL;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->home.lr_max_id = max_id;
	ret = save_home(ctl);
	k_mutex_unlock(&ctl->lock);

	return ret;
}

/** Send a command with a NodeID and a HomeID: Assign IDs or Exclude Request Confirmation. */
static int send_lr_ids(struct zwave_ctl *ctl, uint32_t home_id, uint16_t dst, bool ack,
		       enum zwave_lr_cmd command, uint16_t node_id, uint32_t ids_home_id)
{
	uint8_t cmd[LR_IDS_LEN] = {ZWAVE_CC_LONG_RANGE, command};

	sys_put_be16(node_id, &cmd[DL_PARAM]);
	sys_put_be32(ids_home_id, &cmd[LR_IDS_HOME]);

	return zwave_nwk_send_direct(ctl->nwk, home_id, 0, dst, cmd, sizeof(cmd), ack,
				     ZWAVE_RADIO_RATE_LR1, 0);
}

/** Add the node that asked for it in Long Range (5006 clause 6.5.2). */
static void include_lr(struct zwave_ctl *ctl, const struct zwave_ctl_nif *nif)
{
	static const uint8_t nop_cmd[] = {ZWAVE_CC_LONG_RANGE, ZWAVE_LR_CMD_NO_OPERATION};
	static const uint8_t complete[] = {ZWAVE_CC_LONG_RANGE,
					   ZWAVE_LR_CMD_INCLUSION_STEP_COMPLETE};
	const k_timepoint_t end = sys_timepoint_calc(LR_INCLUSION_TIMEOUT);
	const uint16_t id = lr_entry(ctl, 0) != NULL ? free_lr_id(ctl) : ZWAVE_NODE_ID_UNINIT;
	int ret;

	if (id == ZWAVE_NODE_ID_UNINIT) {
		LOG_WRN("no room for another node");
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	/* Before the node may have it, so that it is never given out twice. */
	ctl->home.last_lr_id = id;
	if (save_home(ctl) != 0) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
		return;
	}

	ret = send_lr_ids(ctl, ctl->auth_home_id, ZWAVE_NODE_ID_UNINIT, true,
			  ZWAVE_LR_CMD_ASSIGN_ID, id, ctl->home.home_id);
	/* The ACK may have got lost: whether the node answers with its new NodeID tells. */
	for (int i = 0; i < LR_CONFIRM_RETRIES && ret != 0 && !sys_timepoint_expired(end); i++) {
		ret = zwave_nwk_send_direct(ctl->nwk, 0, 0, id, nop_cmd, sizeof(nop_cmd), true,
					    ZWAVE_RADIO_RATE_LR1, 0);
	}
	if (ret == 0) {
		ret = zwave_nwk_send_direct(ctl->nwk, 0, 0, id, complete, sizeof(complete), true,
					    ZWAVE_RADIO_RATE_LR1, 0);
	}
	if (ret == 0) {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		ret = put_lr_node(ctl, id, &nif->node);
		k_mutex_unlock(&ctl->lock);
	}
	if (ret != 0) {
		LOG_WRN("node %u was not added: %d", id, ret);
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	if (ctl->cb->node_info != NULL) {
		ctl->cb->node_info(ctl, id, nif);
	}
	finish(ctl, ZWAVE_CTL_EVT_NODE_ADDED, id);
}

/** Remove the node that asked for it in Long Range (5006 clauses 6.5.5 and 6.5.6). */
static void exclude_lr(struct zwave_ctl *ctl, const struct zwave_mac_frame *f,
		       const struct zwave_ctl_nif *nif)
{
	const bool foreign = f->home_id != ctl->home.home_id;
	const uint16_t id = foreign ? ZWAVE_NODE_ID_UNINIT : f->src;

	if (foreign) {
		/*
		 * shortcut: nothing else is received meanwhile, use the timer if that ever
		 * matters while nodes are removed.
		 */
		k_sleep(K_MSEC(LR_FOREIGN_WAIT_MS + sys_rand32_get() % LR_FOREIGN_WAIT_ADD_MS));
	}
	/* A foreign node acknowledges on its own HomeID alone, so it is not asked to. */
	if (send_lr_ids(ctl, 0, f->src, !foreign, ZWAVE_LR_CMD_EXCLUDE_CONFIRM, f->src,
			f->home_id) != 0) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	if (!foreign) {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		drop_lr_node(ctl, id);
		k_mutex_unlock(&ctl->lock);
	}
	if (ctl->cb->node_info != NULL) {
		ctl->cb->node_info(ctl, id, nif);
	}
	finish(ctl, ZWAVE_CTL_EVT_NODE_REMOVED, id);
}

/** Handle an Inclusion or Exclude Request in Long Range, by mode. */
static void lr_request(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		       uint8_t len)
{
	const bool own = f->home_id == ctl->home.home_id;
	const bool remove = p[DL_CMD] == ZWAVE_LR_CMD_EXCLUDE_REQUEST;
	struct zwave_ctl_nif nif;
	bool ours;

	if (zwave_nwk_lr_nif_decode(p, len, &nif) != 0) {
		return;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (remove) {
		ours = ctl->mode == MODE_REMOVE && is_primary(ctl) &&
		       IN_RANGE(f->src, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX) &&
		       (ctl->only_id == ZWAVE_NODE_ID_UNINIT || (own && f->src == ctl->only_id));
	} else {
		ours = ctl->mode == MODE_SMART_START && ctl->lr && f->src == ZWAVE_NODE_ID_UNINIT &&
		       f->home_id == ctl->nwi_home_id;
	}
	ours = ours && ctl->step == STEP_WAIT;
	if (ours) {
		ctl->step = STEP_ASSIGN;
		(void)k_work_cancel_delayable(&ctl->work);
	}
	k_mutex_unlock(&ctl->lock);

	if (!ours) {
		return;
	}
	ctl->cb->event(ctl, ZWAVE_CTL_EVT_NODE_FOUND, own ? f->src : ZWAVE_NODE_ID_UNINIT);
	if (remove) {
		exclude_lr(ctl, f, &nif);
	} else {
		include_lr(ctl, &nif);
	}
}

void zwave_ctl_lr_rx(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		     uint8_t len)
{
	const bool smart_start = ctl->smart_start && ctl->cb->smart_start != NULL;
	struct zwave_ctl_nif nif;

	if (len < DL_PARAM || p[DL_CC] != ZWAVE_CC_LONG_RANGE) {
		return;
	}
	switch (p[DL_CMD]) {
	case ZWAVE_LR_CMD_SMART_START_PRIME:
		if (smart_start && zwave_nwk_lr_nif_decode(p, len, &nif) == 0) {
			ctl->cb->smart_start(ctl, f->home_id, &nif, true);
		}
		break;
	case ZWAVE_LR_CMD_INCLUDED_NODE_INFO:
		if (smart_start && len >= DL_PARAM + sizeof(uint32_t)) {
			ctl->cb->smart_start(ctl, sys_get_be32(&p[DL_PARAM]), NULL, true);
		}
		break;
	case ZWAVE_LR_CMD_SMART_START_INCLUDE:
	case ZWAVE_LR_CMD_EXCLUDE_REQUEST:
		lr_request(ctl, f, p, len);
		break;
	case ZWAVE_LR_CMD_REQUEST_NODE_INFO:
		/* Not to a broadcast (5006 clause 6.3.1.3.3). */
		if (f->home_id == ctl->home.home_id && f->dst == own_id(ctl)) {
			uint8_t own[ZWAVE_RADIO_MAX_FRAME_SIZE];
			const int n = zwave_nwk_lr_nif_encode(
				ctl->nwk->info, ZWAVE_LR_CMD_NODE_INFO, own, sizeof(own));

			if (n > 0) {
				(void)zwave_nwk_reply(ctl->nwk, f->src, own, n);
			}
		}
		break;
	case ZWAVE_LR_CMD_NODE_INFO:
		if (f->home_id == ctl->home.home_id && in_lr_list(ctl, f->src) &&
		    zwave_nwk_lr_nif_decode(p, len, &nif) == 0 && ctl->cb->node_info != NULL) {
			ctl->cb->node_info(ctl, f->src, &nif);
		}
		break;
	default:
		break;
	}
}

bool zwave_ctl_wants(struct zwave_ctl *ctl, const struct zwave_mac_frame *f)
{
	if (f->rate == ZWAVE_RADIO_RATE_LR1) {
		/* Its requests are broadcast, on the HomeID of the node. */
		return f->dst == ZWAVE_NODE_ID_LR_BROADCAST && zwave_ctl_hears_all(ctl) &&
		       f->payload_len >= DL_PARAM && f->payload[DL_CC] == ZWAVE_CC_LONG_RANGE;
	}

	return (ctl->mode == MODE_ADD || ctl->mode == MODE_REMOVE) &&
	       f->header_type == ZWAVE_MAC_HDR_SINGLECAST &&
	       (f->dst == ZWAVE_NODE_ID_BROADCAST || f->dst == ctl->nwk->node_id) &&
	       f->payload_len > DL_CMD && f->payload[DL_CC] == ZWAVE_CC_PROTOCOL &&
	       f->payload[DL_CMD] == ZWAVE_CMD_NODE_INFO;
}

bool zwave_ctl_hears_all(const struct zwave_ctl *ctl)
{
	return ctl->mode == MODE_ADD || ctl->mode == MODE_REMOVE || ctl->mode == MODE_SMART_START ||
	       ctl->smart_start;
}

/** Tell the application of a node that waits for SmartStart, or that is in a network already. */
static void smart_start_rx(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
			   uint8_t len)
{
	struct zwave_ctl_nif nif;

	if (!ctl->smart_start || ctl->cb->smart_start == NULL) {
		return;
	}
	if (p[DL_CMD] == ZWAVE_CMD_SMART_START_PRIME) {
		if (zwave_nwk_nif_decode(p, len, &nif) == 0) {
			ctl->cb->smart_start(ctl, f->home_id, &nif, false);
		}
	} else if (len >= DL_PARAM + sizeof(uint32_t)) {
		ctl->cb->smart_start(ctl, sys_get_be32(&p[DL_PARAM]), NULL, false);
	}
}

/** Tell the application what another controller did. */
static void tell_registered(struct zwave_ctl *ctl, uint8_t id, const struct zwave_ctl_nif *nif)
{
	if (ctl->cb->registered != NULL) {
		ctl->cb->registered(ctl, id, nif);
	}
}

/** Take a node's entry, at its NodeID in @p p and followed by what a NIF says; false if bad. */
static bool take_node(struct zwave_ctl *ctl, const uint8_t *p, uint8_t len,
		      struct zwave_ctl_nif *nif)
{
	const uint8_t id = p[0];
	struct zwave_ctl_node *node;
	bool changed;

	/* The decoder expects two bytes before the capabilities, one of which it does not read. */
	if (id == ZWAVE_NODE_ID_UNINIT || id > ZWAVE_NODE_ID_MAX ||
	    zwave_nwk_nif_decode(p - 1, len + 1, nif) != 0) {
		return false;
	}
	if (id == own_id(ctl) || nif->node.generic == 0) {
		return true;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	node = entry(ctl, id);
	memcpy(nif->node.neighbours, node->neighbours, sizeof(node->neighbours));
	changed = memcmp(node, &nif->node, sizeof(*node)) != 0;
	if (changed) {
		*node = nif->node;
		save_node(ctl, id);
	}
	k_mutex_unlock(&ctl->lock);
	if (changed) {
		tell_registered(ctl, id, nif);
	}

	return true;
}

/** Take a node's neighbours: its NodeID, the mask's length and the mask. */
static void take_range(struct zwave_ctl *ctl, const uint8_t *p, uint8_t len)
{
	uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE] = {0};
	uint8_t mask_len;

	if (len < 2) {
		return;
	}
	mask_len = FIELD_GET(RANGE_MASK_LEN, p[1]);
	if (mask_len > sizeof(mask) || len != 2 + mask_len) {
		return;
	}
	memcpy(mask, &p[2], mask_len);
	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (in_list(ctl, p[0]) && memcmp(entry(ctl, p[0])->neighbours, mask, sizeof(mask)) != 0) {
		memcpy(entry(ctl, p[0])->neighbours, mask, sizeof(mask));
		save_node(ctl, p[0]);
	}
	k_mutex_unlock(&ctl->lock);
}

/** Drop a node that another controller removed. */
static void take_removed(struct zwave_ctl *ctl, uint8_t id)
{
	bool there;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	there = in_list(ctl, id);
	if (there) {
		drop_node(ctl, id);
	}
	k_mutex_unlock(&ctl->lock);
	if (there) {
		tell_registered(ctl, id, NULL);
	}
}

/** Drop the nodes that are not in a mask. */
static void keep_nodes(struct zwave_ctl *ctl, const uint8_t *mask, uint8_t mask_len)
{
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		const int byte = (id - 1) / BITS_PER_BYTE;

		if (id != own_id(ctl) &&
		    (byte >= mask_len || (mask[byte] & BIT((id - 1) % BITS_PER_BYTE)) == 0)) {
			take_removed(ctl, id);
		}
	}
}

/** Take the primary controller's node list in learn mode (5006 Figures 4.34 and 4.44). */
static void learn_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	struct zwave_ctl_nif nif;
	const uint8_t *body = &p[DL_PARAM + 1];

	if (ctl->mode != MODE_LEARN || len <= DL_PARAM ||
	    (ctl->step != STEP_TAKE && p[DL_CMD] != ZWAVE_CMD_TRANSFER_NODE_INFO)) {
		return;
	}
	if (ctl->step == STEP_WAIT) {
		if (!ctl->nwk->learn_update) {
			return;
		}
		/* From now on, only this. */
		(void)zwave_nwk_learn(ctl->nwk, false);
	}
	if (p[DL_CMD] == ZWAVE_CMD_TRANSFER_NODE_INFO ||
	    p[DL_CMD] == ZWAVE_CMD_TRANSFER_RANGE_INFO) {
		/* The same number again is the same command (5006 clause 4.3.2.9.1). */
		const uint16_t taken = sys_get_be16(&p[DL_CMD]);

		if (taken == ctl->taken) {
			return;
		}
		ctl->taken = taken;
	}
	enter_step(ctl, STEP_TAKE, PEER_TIMEOUT);
	switch (p[DL_CMD]) {
	case ZWAVE_CMD_TRANSFER_NODE_INFO:
		if (len > DL_PARAM + 1 && take_node(ctl, body, len - DL_PARAM - 1, &nif)) {
			WRITE_BIT(ctl->seen[(body[0] - 1) / BITS_PER_BYTE],
				  (body[0] - 1) % BITS_PER_BYTE, true);
		}
		zwave_nwk_send_complete(ctl->nwk, src);
		break;
	case ZWAVE_CMD_TRANSFER_RANGE_INFO:
		take_range(ctl, body, len - DL_PARAM - 1);
		zwave_nwk_send_complete(ctl->nwk, src);
		break;
	case ZWAVE_CMD_TRANSFER_NEW_PRIMARY:
		ctl->home.role |= ROLE_PRIMARY;
		if (ctl->home.suc_id == src) {
			/* It gave that role up before, or it could not give this one away. */
			ctl->home.suc_id = ZWAVE_NODE_ID_UNINIT;
			ctl->home.role &= ~ROLE_SIS;
		}
		(void)save_home(ctl);
		break;
	case ZWAVE_CMD_TRANSFER_END:
		if (p[DL_PARAM] == TRANSFER_OK || p[DL_PARAM] == TRANSFER_UPDATE_DONE) {
			keep_nodes(ctl, ctl->seen, sizeof(ctl->seen));
			learn_finish(ctl, ZWAVE_CTL_EVT_LEARN_DONE);
		} else {
			learn_finish(ctl, ctl->joined ? ZWAVE_CTL_EVT_LEARN_DONE
						      : ZWAVE_CTL_EVT_LEARN_FAILED);
		}
		break;
	default:
		break;
	}
}

/** Whether a Range Registered Command names none but nodes of the list (5012 3.64). */
static bool range_known(struct zwave_ctl *ctl, const uint8_t *p, uint8_t len)
{
	bool known = true;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	for (int i = 0; i < (len - 2) * BITS_PER_BYTE && known; i++) {
		known = (p[2 + i / BITS_PER_BYTE] & BIT(i % BITS_PER_BYTE)) == 0 ||
			in_list(ctl, i + 1);
	}
	k_mutex_unlock(&ctl->lock);

	return known;
}

/** Take the node list of the SUC (5006 Figure 4.40), or, as the SUC, a change to the own one. */
static void registered_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	const bool sync =
		ctl->step == STEP_TAKE && ctl->mode != MODE_LEARN && src == ctl->home.suc_id;
	const uint8_t id = p[DL_PARAM];
	struct zwave_ctl_nif nif;

	if (len <= DL_PARAM || (!sync && !is_suc(ctl)) || !is_controller(entry(ctl, src))) {
		return;
	}
	if (sync) {
		enter_step(ctl, STEP_TAKE, PEER_TIMEOUT);
	}
	if (p[DL_CMD] == ZWAVE_CMD_NEW_RANGE_REGISTERED) {
		/* The SUC's list may still be on the way, so only reports to it are checked. */
		if (sync || range_known(ctl, &p[DL_PARAM], len - DL_PARAM)) {
			take_range(ctl, &p[DL_PARAM], len - DL_PARAM);
		}
	} else if (take_node(ctl, &p[DL_PARAM], len - DL_PARAM, &nif) && nif.node.generic == 0 &&
		   id != own_id(ctl)) {
		take_removed(ctl, id);
	}
	if (sync) {
		zwave_nwk_send_complete(ctl->nwk, src);
	}
}

/** Answer Nodes Exist, which ends an update (5006 clause 4.3.2.27). */
static void nodes_exist_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	uint8_t reply[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NODES_EXIST_REPLY, 0, false};

	if (len < DL_PARAM + 2 || len < DL_PARAM + 2 + p[DL_PARAM + 1]) {
		return;
	}
	reply[DL_PARAM] = p[DL_PARAM];
	if (ctl->step == STEP_TAKE && ctl->mode != MODE_LEARN && src == ctl->home.suc_id &&
	    p[DL_PARAM] == NODES_EXIST_ALL) {
		enter_step(ctl, STEP_TAKE, PEER_TIMEOUT);
		keep_nodes(ctl, &p[DL_PARAM + 2], p[DL_PARAM + 1]);
		reply[DL_PARAM + 1] = true;
	}
	(void)ctl_send(ctl, src, reply, sizeof(reply));
}

/** Give the node list to a controller that asks for it (5006 clause 4.3.2.16.3). */
static void update_start_rx(struct zwave_ctl *ctl, uint8_t src)
{
	bool busy;

	if (!is_suc(ctl)) {
		if (ctl->home.suc_id != ZWAVE_NODE_ID_UNINIT) {
			(void)send_suc_id(ctl, src);
		}
		return;
	}
	if (!is_controller(entry(ctl, src))) {
		(void)send_byte(ctl, src, ZWAVE_CMD_TRANSFER_END, TRANSFER_DISABLED);
		return;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	busy = ctl->mode != MODE_IDLE;
	if (!busy) {
		ctl->mode = MODE_SERVE;
		ctl->step = STEP_START;
	}
	k_mutex_unlock(&ctl->lock);
	if (busy) {
		(void)send_byte(ctl, src, ZWAVE_CMD_TRANSFER_END, TRANSFER_WAIT);
	} else {
		copy_start(ctl, src);
	}
}

/** Give out NodeIDs to an inclusion controller (5006 clause 4.3.2.25.3). */
static void reserve_rx(struct zwave_ctl *ctl, uint8_t src, uint8_t count)
{
	uint8_t cmd[DL_PARAM + 1 + RESERVE_MAX] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_RESERVED_IDS};
	uint8_t granted = 0;

	if (!is_suc(ctl) || (ctl->home.role & ROLE_SIS) == 0 || count == 0 || count > RESERVE_MAX) {
		return;
	}
	while (granted < count) {
		const uint8_t id = free_id(ctl);

		if (id == ZWAVE_NODE_ID_UNINIT) {
			break;
		}
		ctl->home.last_id = id;
		cmd[DL_PARAM + 1 + granted++] = id;
	}
	if (save_home(ctl) != 0) {
		granted = 0;
	}
	cmd[DL_PARAM] = granted;
	(void)ctl_send(ctl, src, cmd, DL_PARAM + 1 + granted);
}

/** Take over the SUC role, if this controller can (5006 clause 4.3.2.18.3). */
static void set_suc_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	uint8_t ack[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SET_SUC_ACK, 0, 0};

	if (len < DL_PARAM + 2 || p[DL_PARAM] != SUC_ENABLED || !is_controller(entry(ctl, src))) {
		return;
	}
	/* The SUC so far may hand its role over. */
	if (can_be_suc(ctl) && (!has_other_suc(ctl) || ctl->home.suc_id == src)) {
		ack[DL_PARAM] = SUC_ENABLED;
		ack[DL_PARAM + 1] = p[DL_PARAM + 1] & SUC_CAP_SIS;
	}
	if (ctl_send(ctl, src, ack, sizeof(ack)) == 0 && ack[DL_PARAM] == SUC_ENABLED) {
		(void)take_suc(ctl, ack[DL_PARAM + 1] != 0, src);
		ctl->cb->event(ctl, ZWAVE_CTL_EVT_SUC_CHANGED, own_id(ctl));
	}
}

/** Remember the SUC (5006 clause 4.3.2.17.3). */
static void suc_id_rx(struct zwave_ctl *ctl, const uint8_t *p, uint8_t len)
{
	const bool sis = len > DL_PARAM + 1 && (p[DL_PARAM + 1] & SUC_CAP_SIS) != 0;

	if (len <= DL_PARAM || p[DL_PARAM] > ZWAVE_NODE_ID_MAX || p[DL_PARAM] == own_id(ctl) ||
	    is_suc(ctl) ||
	    (p[DL_PARAM] == ctl->home.suc_id && sis == ((ctl->home.role & ROLE_SIS) != 0))) {
		return;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->home.suc_id = p[DL_PARAM];
	WRITE_BIT(ctl->home.role, LOG2(ROLE_SIS), sis && p[DL_PARAM] != ZWAVE_NODE_ID_UNINIT);
	(void)save_home(ctl);
	k_mutex_unlock(&ctl->lock);
	ctl->cb->event(ctl, ZWAVE_CTL_EVT_SUC_CHANGED, p[DL_PARAM]);
}

/** Give an end node routes to the nodes it asks for (5006 clause 4.5.9.5). */
static void route_request_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	uint8_t status = TRANSFER_UPDATE_DONE;

	if (len < DL_PARAM + ROUTE_REQUEST_DESTS || !is_suc(ctl)) {
		return;
	}
	if (ctl->mode != MODE_IDLE) {
		(void)send_byte(ctl, src, ZWAVE_CMD_TRANSFER_END, TRANSFER_WAIT);
		return;
	}
	for (int i = DL_PARAM; i < DL_PARAM + ROUTE_REQUEST_DESTS; i++) {
		if (p[i] != ZWAVE_NODE_ID_UNINIT &&
		    zwave_ctl_assign_return_routes(ctl, src, p[i]) != 0) {
			status = TRANSFER_FAILED;
		}
	}
	(void)send_byte(ctl, src, ZWAVE_CMD_TRANSFER_END, status);
}

/** Help a lost end node, as the SUC, or pass its call on (5006 clause 4.3.2.22.3). */
static void lost_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	const uint8_t id = p[DL_PARAM];
	bool accept;

	if (len <= DL_PARAM) {
		return;
	}
	if (!is_suc(ctl)) {
		if (has_other_suc(ctl) && ctl->home.suc_id != src) {
			(void)ctl_send(ctl, ctl->home.suc_id, p, len);
		}
		return;
	}
	if (!in_list(ctl, id) || is_controller(entry(ctl, id))) {
		return;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	accept = ctl->mode == MODE_IDLE;
	if (accept) {
		ctl->mode = MODE_LOST;
		ctl->node_id = id;
		ctl->step = STEP_START;
	}
	k_mutex_unlock(&ctl->lock);
	(void)send_byte(ctl, id, ZWAVE_CMD_ACCEPT_LOST, accept ? LOST_ACCEPTED : LOST_REFUSED);
	if (accept) {
		enter_step(ctl, STEP_START, K_NO_WAIT);
	}
}

/** Handle a command between the nodes of this network, sent to this controller alone. */
static void own_rx(struct zwave_ctl *ctl, uint8_t src, const uint8_t *p, uint8_t len)
{
	const uint8_t param = len > DL_PARAM ? p[DL_PARAM] : 0;

	switch (p[DL_CMD]) {
	case ZWAVE_CMD_COMMAND_COMPLETE:
		/* A number seen before tells of what is done already (5006 clause 4.3.2.7). */
		if (ctl->step == STEP_COPY && src == ctl->peer &&
		    (param == 0 || param != ctl->done_seq)) {
			ctl->done_seq = param;
			ctl->copy_at++;
			copy_next(ctl);
		}
		break;
	case ZWAVE_CMD_TRANSFER_END:
		if (ctl->step == STEP_TAKE && ctl->mode != MODE_LEARN) {
			if (src == ctl->home.suc_id) {
				hold_updates(ctl, param);
				sync_end(ctl,
					 param == TRANSFER_UPDATE_DONE || param == TRANSFER_OK);
			}
			break;
		}
		__fallthrough;
	case ZWAVE_CMD_TRANSFER_NODE_INFO:
	case ZWAVE_CMD_TRANSFER_RANGE_INFO:
	case ZWAVE_CMD_TRANSFER_NEW_PRIMARY:
		learn_rx(ctl, src, p, len);
		break;
	case ZWAVE_CMD_NEW_NODE_REGISTERED:
	case ZWAVE_CMD_NEW_RANGE_REGISTERED:
		registered_rx(ctl, src, p, len);
		break;
	case ZWAVE_CMD_NODES_EXIST:
		nodes_exist_rx(ctl, src, p, len);
		break;
	case ZWAVE_CMD_NODES_EXIST_REPLY:
		if (ctl->step == STEP_EXIST && src == ctl->peer) {
			copy_end(ctl, true);
		}
		break;
	case ZWAVE_CMD_UPDATE_START:
		update_start_rx(ctl, src);
		break;
	case ZWAVE_CMD_RESERVE_NODE_IDS:
		reserve_rx(ctl, src, param);
		break;
	case ZWAVE_CMD_RESERVED_IDS:
		if (ctl->step != STEP_RESERVE || src != ctl->home.suc_id) {
			break;
		}
		if (param == 0 || len <= DL_PARAM + 1 || p[DL_PARAM + 1] > ZWAVE_NODE_ID_MAX ||
		    in_list(ctl, p[DL_PARAM + 1])) {
			sync_end(ctl, false);
			break;
		}
		ctl->reserved_id = p[DL_PARAM + 1];
		enter_step(ctl, STEP_WAIT, K_NO_WAIT);
		break;
	case ZWAVE_CMD_SET_SUC:
		set_suc_rx(ctl, src, p, len);
		break;
	case ZWAVE_CMD_SET_SUC_ACK:
		if (ctl->step != STEP_SUC_ACK || src != ctl->peer) {
			break;
		}
		if (param != SUC_ENABLED) {
			finish(ctl, ZWAVE_CTL_EVT_SUC_REFUSED, src);
			break;
		}
		ctl->home.suc_id = src;
		WRITE_BIT(ctl->home.role, LOG2(ROLE_SIS),
			  len > DL_PARAM + 1 && (p[DL_PARAM + 1] & SUC_CAP_SIS) != 0);
		(void)save_home(ctl);
		finish(ctl, ZWAVE_CTL_EVT_SUC_CHANGED, src);
		break;
	case ZWAVE_CMD_SUC_NODE_ID:
		suc_id_rx(ctl, p, len);
		break;
	case ZWAVE_CMD_STATIC_ROUTE_REQUEST:
		route_request_rx(ctl, src, p, len);
		break;
	case ZWAVE_CMD_LOST:
		lost_rx(ctl, src, p, len);
		break;
	default:
		break;
	}
}

/** Handle the answers to a neighbour discovery (5006 Figure 4.45). */
static void discovery_rx(struct zwave_ctl *ctl, const uint8_t *p, uint8_t len)
{
	const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE,
			       ctl->fl_round ? WAKE_UP_1000MS : WAKE_UP_NONE};
	uint8_t mask_len;
	int ret;

	if (p[DL_CMD] == ZWAVE_CMD_COMMAND_COMPLETE && ctl->step == STEP_FIND) {
		enter_step(ctl, STEP_GET, K_MSEC(DISCOVERY_MS));
		ret = ctl_send(ctl, ctl->node_id, get, sizeof(get));
		if (ret != 0) {
			LOG_WRN("Get Nodes in Range to %u failed: %d", ctl->node_id, ret);
		}
		return;
	}
	if (p[DL_CMD] != ZWAVE_CMD_NODE_RANGE_INFO || ctl->step != STEP_GET || len <= DL_PARAM) {
		return;
	}
	mask_len = FIELD_GET(FIND_MASK_LEN, p[DL_PARAM]);
	if (len < DL_PARAM + 1 + mask_len || mask_len > ZWAVE_NWK_NODE_MASK_SIZE) {
		return;
	}
	take_neighbours(ctl, &p[DL_PARAM + 1], mask_len);
	ret = 0;
	/* FL nodes need not find each other (5006 clause 4.3.2.4). */
	if (!ctl->fl_round && zwave_ctl_node_listening(entry(ctl, ctl->node_id))) {
		ret = find_neighbours(ctl, true);
		if (ret == 0) {
			return;
		}
	}
	discovery_end(ctl, ret == 0 || ret == -ENOENT);
}

void zwave_ctl_rx(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		  uint8_t len)
{
	switch (p[DL_CMD]) {
	case ZWAVE_CMD_NODE_INFO:
	case ZWAVE_CMD_EXCLUDE_REQUEST:
	case ZWAVE_CMD_SMART_START_INCLUDE:
		node_info(ctl, f, p, len);
		return;
	case ZWAVE_CMD_SMART_START_PRIME:
	case ZWAVE_CMD_INCLUDED_NODE_INFO:
		smart_start_rx(ctl, f, p, len);
		return;
	default:
		break;
	}

	/* The rest is singlecast, between nodes of the network. */
	if (f->header_type == ZWAVE_MAC_HDR_MULTICAST || f->dst != own_id(ctl) ||
	    f->home_id != ctl->home.home_id || f->src == own_id(ctl) ||
	    zwave_nwk_node_id(ctl->nwk) != own_id(ctl)) {
		return;
	}
	if ((ctl->step == STEP_FIND || ctl->step == STEP_GET) && f->src == ctl->node_id) {
		discovery_rx(ctl, p, len);
	}
	/* A joining controller learns the others only now. */
	if (in_list(ctl, f->src) || ctl->mode == MODE_LEARN) {
		own_rx(ctl, f->src, p, len);
	}
}

int zwave_ctl_learn_mode(struct zwave_ctl *ctl, enum zwave_ctl_learn learn)
{
	const bool alone = is_alone(ctl);
	int ret = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (learn == ZWAVE_CTL_LEARN_OFF) {
		if (ctl->mode != MODE_LEARN) {
			/* Nothing to stop. */
		} else if (ctl->step != STEP_WAIT) {
			ret = -EBUSY;
		} else {
			(void)zwave_nwk_learn(ctl->nwk, false);
			if (ctl->mode == MODE_LEARN && ctl->step == STEP_WAIT) {
				if (zwave_nwk_node_id(ctl->nwk) == ZWAVE_NODE_ID_UNINIT) {
					zwave_nwk_set_address(ctl->nwk, ctl->home.home_id,
							      own_id(ctl));
				}
				go_idle(ctl);
			}
		}
	} else if (ctl->mode != MODE_IDLE) {
		ret = -EBUSY;
	} else if (!alone && is_primary(ctl)) {
		/* The other nodes would lose the one that gives out their NodeIDs. */
		ret = -EPERM;
	} else {
		ctl->mode = MODE_LEARN;
		ctl->step = STEP_WAIT;
		ctl->joined = false;
		memset(ctl->seen, 0, sizeof(ctl->seen));
		ctl->taken = 0;
		if (learn == ZWAVE_CTL_LEARN_JOIN && alone) {
			/* As a node in no network, until it is in another. */
			zwave_nwk_set_address(ctl->nwk, zwave_nwk_random_home_id(),
					      ZWAVE_NODE_ID_UNINIT);
		}
		ctl->nwk->learn_update = learn == ZWAVE_CTL_LEARN_JOIN && !alone;
		ret = zwave_nwk_learn(ctl->nwk, true);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

void zwave_ctl_learned(struct zwave_ctl *ctl, enum zwave_nwk_event event)
{
	k_mutex_lock(&ctl->lock, K_FOREVER);
	switch (event) {
	case ZWAVE_NWK_EVT_INCLUDED:
		/* A secondary controller, until it is told otherwise (5006 clause 4.5.7.1). */
		clear_nodes(ctl);
		ctl->home.home_id = zwave_nwk_home_id(ctl->nwk);
		ctl->home.node_id = zwave_nwk_node_id(ctl->nwk);
		ctl->home.last_id = ctl->home.node_id;
		ctl->home.suc_id = ZWAVE_NODE_ID_UNINIT;
		ctl->home.role = 0;
		ctl->joined = true;
		(void)save_home(ctl);
		(void)set_own_entry(ctl);
		enter_step(ctl, STEP_TAKE, PEER_TIMEOUT);
		k_mutex_unlock(&ctl->lock);
		return;
	case ZWAVE_NWK_EVT_EXCLUDED:
		/* Without a HomeID stored, a controller that starts forms a network. */
		clear_nodes(ctl);
		ctl->home.home_id = 0;
		(void)save_home(ctl);
		zwave_nwk_set_address(ctl->nwk, 0, ZWAVE_NODE_ID_UNINIT);
		enter_step(ctl, STEP_FAREWELL, FAREWELL_TIME);
		k_mutex_unlock(&ctl->lock);
		return;
	default:
		break;
	}
	k_mutex_unlock(&ctl->lock);
	learn_finish(ctl, ZWAVE_CTL_EVT_LEARN_FAILED);
}

int zwave_ctl_request_update(struct zwave_ctl *ctl)
{
	int ret = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (!has_other_suc(ctl)) {
		ret = -ENOENT;
	} else if (ctl->mode != MODE_IDLE) {
		ret = -EBUSY;
	} else if (!K_TIMEOUT_EQ(update_hold(ctl), K_NO_WAIT)) {
		ret = K_TIMEOUT_EQ(update_hold(ctl), K_FOREVER) ? -EPERM : -EAGAIN;
	} else {
		ctl->mode = MODE_SYNC;
		enter_step(ctl, STEP_START, K_NO_WAIT);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_set_suc(struct zwave_ctl *ctl, uint16_t node_id, bool on)
{
	const uint8_t cmd[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SET_SUC, SUC_ENABLED, SUC_CAP_SIS};
	int ret = 0;

	if (node_id == own_id(ctl) && !on) {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		if (is_suc(ctl)) {
			ctl->home.suc_id = ZWAVE_NODE_ID_UNINIT;
			ctl->home.role &= ~ROLE_SIS;
			ret = save_home(ctl);
		}
		k_mutex_unlock(&ctl->lock);
		return ret;
	}
	if (node_id == own_id(ctl) && is_suc(ctl)) {
		return 0;
	}
	/* One SUC at most, and only the primary controller names it (5006 clause 4.5.7.3). */
	if (!on || ctl->home.suc_id != ZWAVE_NODE_ID_UNINIT || !is_primary(ctl)) {
		return -EPERM;
	}
	if (node_id == own_id(ctl)) {
		return can_be_suc(ctl) ? take_suc(ctl, true, ZWAVE_NODE_ID_UNINIT) : -EPERM;
	}
	if (!in_list(ctl, node_id) || !is_controller(entry(ctl, node_id))) {
		return -ENOENT;
	}

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode != MODE_IDLE) {
		ret = -EBUSY;
	} else {
		ctl->mode = MODE_SUC;
		ctl->peer = node_id;
		enter_step(ctl, STEP_SUC_ACK, PEER_TIMEOUT);
	}
	k_mutex_unlock(&ctl->lock);
	if (ret == 0) {
		ret = ctl_send(ctl, node_id, cmd, sizeof(cmd));
		if (ret != 0) {
			go_idle(ctl);
		}
	}

	return ret;
}

int zwave_ctl_send_suc_id(struct zwave_ctl *ctl, uint16_t node_id)
{
	if (!in_list(ctl, node_id) || !is_controller(entry(ctl, node_id))) {
		return -ENOENT;
	}

	return send_suc_id(ctl, node_id);
}

void zwave_ctl_get_role(struct zwave_ctl *ctl, struct zwave_ctl_role *role)
{
	k_mutex_lock(&ctl->lock, K_FOREVER);
	*role = (struct zwave_ctl_role){
		.suc_id = ctl->home.suc_id,
		.sis = (ctl->home.role & ROLE_SIS) != 0,
		.primary = is_primary(ctl),
		.formed = (ctl->home.role & ROLE_FORMED) != 0,
	};
	k_mutex_unlock(&ctl->lock);
}

/** Try to reach a node that listens: 0 if it has failed; see @ref zwave_ctl_remove_failed. */
static int probe_failed(struct zwave_ctl *ctl, uint16_t node_id)
{
	static const uint8_t nop_cmd[] = {ZWAVE_CC_NO_OPERATION};
	static const uint8_t lr_nop_cmd[] = {ZWAVE_CC_LONG_RANGE, ZWAVE_LR_CMD_NO_OPERATION};
	const bool lr = node_id >= ZWAVE_NODE_ID_LR_MIN;
	struct zwave_ctl_node node;
	int ret = zwave_ctl_node(ctl, node_id, &node);

	if (ret != 0 || node_id == own_id(ctl)) {
		return -ENOENT;
	}
	if (zwave_ctl_node_listening(&node) || zwave_ctl_node_fl_interval_ms(&node) != 0) {
		ret = ctl_send(ctl, node_id, lr ? lr_nop_cmd : nop_cmd,
			       lr ? sizeof(lr_nop_cmd) : sizeof(nop_cmd));
		if (ret != -ETIMEDOUT) {
			return ret == 0 ? -EADDRINUSE : ret;
		}
	}

	return 0;
}

int zwave_ctl_replace_failed(struct zwave_ctl *ctl, uint16_t node_id)
{
	int ret = is_primary(ctl) || is_inclusion(ctl) ? probe_failed(ctl, node_id) : -EPERM;

	if (ret == 0 && node_id >= ZWAVE_NODE_ID_LR_MIN) {
		/* Its nodes join by SmartStart alone, which gives them a new NodeID. */
		ret = -ENOTSUP;
	}
	if (ret != 0) {
		return ret;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = ctl->mode == MODE_IDLE ? zwave_ctl_add_node(ctl, ZWAVE_CTL_WIDE) : -EBUSY;
	if (ret == 0) {
		ctl->only_id = node_id;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_remove_failed(struct zwave_ctl *ctl, uint16_t node_id)
{
	int ret = probe_failed(ctl, node_id);

	if (ret != 0) {
		return ret;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode != MODE_IDLE && ctl->step != STEP_WAIT) {
		ret = -EBUSY;
	} else {
		if (node_id >= ZWAVE_NODE_ID_LR_MIN) {
			drop_lr_node(ctl, node_id);
		} else {
			drop_node(ctl, node_id);
		}
		ret = 0;
	}
	k_mutex_unlock(&ctl->lock);
	if (ret == 0 && node_id < ZWAVE_NODE_ID_LR_MIN) {
		tell_removed(ctl, node_id);
	}

	return ret;
}

int zwave_ctl_update_neighbours(struct zwave_ctl *ctl, uint16_t node_id, bool fl_only)
{
	int ret = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (!in_list(ctl, node_id) || node_id == own_id(ctl)) {
		ret = -ENOENT;
	} else if (fl_only && !zwave_ctl_node_listening(entry(ctl, node_id))) {
		ret = -ENOTSUP;
	} else if (ctl->mode != MODE_IDLE) {
		ret = -EBUSY;
	} else {
		ctl->mode = MODE_UPDATE;
		ctl->fl_only = fl_only;
		ctl->node_id = node_id;
		enter_step(ctl, STEP_START, K_NO_WAIT);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

void zwave_ctl_neighbours(struct zwave_ctl *ctl, uint16_t node_id, bool repeaters_only,
			  uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE])
{
	memset(mask, 0, ZWAVE_NWK_NODE_MASK_SIZE);
	k_mutex_lock(&ctl->lock, K_FOREVER);
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX && in_list(ctl, node_id); id++) {
		if (id != node_id && linked(ctl, node_id, id) &&
		    (!repeaters_only || zwave_ctl_node_repeats(entry(ctl, id)))) {
			mask[(id - 1) / BITS_PER_BYTE] |= BIT((id - 1) % BITS_PER_BYTE);
		}
	}
	k_mutex_unlock(&ctl->lock);
}

/**
 * @brief Find a shortest route: breadth first over the links between repeaters.
 *
 * @param ctl The controller; locked.
 * @param from NodeID of the source.
 * @param to NodeID of the destination.
 * @param used Per NodeID, not 0 for the repeaters not to use; those of the route are added.
 * @param route Filled in.
 * @return Whether there is one.
 */
static bool find_route(struct zwave_ctl *ctl, uint8_t from, uint8_t to,
		       uint8_t used[ZWAVE_NODE_ID_MAX + 1], struct zwave_nwk_route *route)
{
	/* The node each one was reached from; and how many repeaters lead to it. */
	uint8_t parent[ZWAVE_NODE_ID_MAX + 1] = {0};
	uint8_t repeaters[ZWAVE_NODE_ID_MAX + 1] = {0};
	uint8_t queue[ZWAVE_NODE_ID_MAX];
	/* The last repeater is to wake an FL node. */
	const bool beam = zwave_ctl_node_fl_interval_ms(entry(ctl, to)) != 0;
	int head = 0;
	int tail = 0;

	parent[from] = from;
	queue[tail++] = from;
	while (head < tail && parent[to] == 0) {
		const uint8_t at = queue[head++];

		for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
			if (parent[id] != 0 || !in_list(ctl, id) || !linked(ctl, at, id) ||
			    (id == to
				     ? at == from || (beam && !zwave_ctl_node_beams(entry(ctl, at)))
				     : used[id] != 0 || repeaters[at] == ZWAVE_NWK_MAX_REPEATERS ||
					       !zwave_ctl_node_repeats(entry(ctl, id)))) {
				continue;
			}
			parent[id] = at;
			repeaters[id] = repeaters[at] + 1;
			queue[tail++] = id;
		}
	}
	if (parent[to] == 0) {
		return false;
	}

	memset(route, 0, sizeof(*route));
	route->hops = repeaters[parent[to]];
	for (uint8_t id = parent[to], i = route->hops; i > 0; id = parent[id]) {
		route->repeaters[--i] = id;
		used[id] = 1;
	}

	return true;
}

uint8_t zwave_ctl_routes(struct zwave_ctl *ctl, uint16_t from, uint16_t to,
			 struct zwave_nwk_route *routes, uint8_t max)
{
	uint8_t used[ZWAVE_NODE_ID_MAX + 1] = {0};
	uint8_t count = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	while (from != to && in_list(ctl, from) && in_list(ctl, to) && count < max &&
	       find_route(ctl, from, to, used, &routes[count])) {
		count++;
	}
	k_mutex_unlock(&ctl->lock);

	return count;
}

/** Send one Assign (SUC) Return Route Command (5006 clauses 4.3.2.12 and 4.3.2.20). */
static int assign_route(struct zwave_ctl *ctl, bool suc, uint8_t node_id, uint8_t dst,
			uint8_t number, const struct zwave_nwk_route *route)
{
	uint8_t cmd[ARR_LEN] = {
		ZWAVE_CC_PROTOCOL,
		suc ? ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE : ZWAVE_CMD_ASSIGN_RETURN_ROUTE, dst};
	const uint8_t rate = FIELD_GET(ZWAVE_NWK_ROUTE_RATE, route->flags);
	uint8_t wake_up = 0;

	switch (zwave_ctl_node_fl_interval_ms(entry(ctl, dst))) {
	case ZWAVE_MAC_FL_250MS:
		wake_up = ARR_WAKE_UP_250MS;
		break;
	case ZWAVE_MAC_FL_1000MS:
		wake_up = ARR_WAKE_UP_1000MS;
		break;
	default:
		break;
	}
	cmd[ARR_ROUTE] = FIELD_PREP(ARR_ROUTE_NUMBER, number) | FIELD_PREP(ARR_HOPS, route->hops);
	memcpy(&cmd[ARR_REPEATERS], route->repeaters, route->hops);
	cmd[ARR_DST_INFO] =
		FIELD_PREP(ARR_DST_SPEED,
			   rate != 0 ? rate : RATE_CODE(zwave_nwk_default_rate(ctl->nwk))) |
		FIELD_PREP(ARR_DST_WAKE_UP, wake_up);

	return ctl_send(ctl, node_id, cmd, sizeof(cmd));
}

/**
 * @brief Calculate routes from a node to another and give them to it.
 *
 * @param ctl The controller.
 * @param suc Whether they are the routes to the SUC.
 * @param node_id The node that gets them.
 * @param dst Their destination.
 * @param priority The one to be tried first, or NULL.
 */
static int assign_routes(struct zwave_ctl *ctl, bool suc, uint16_t node_id, uint16_t dst,
			 const struct zwave_nwk_route *priority)
{
	/* The priority route, then direct range. */
	struct zwave_nwk_route routes[1 + RETURN_ROUTES] = {0};
	uint8_t count;
	uint8_t first = 1;
	int ret = 0;

	if (node_id == own_id(ctl) || node_id == dst || !in_list(ctl, node_id) ||
	    !in_list(ctl, dst) || is_controller(entry(ctl, node_id))) {
		return -ENOENT;
	}
	count = 2 + zwave_ctl_routes(ctl, node_id, dst, &routes[2], RETURN_ROUTES - 1);
	/* Without direct range, only if nothing is known, so that the node drops its old routes. */
	if (count > 2 && !linked(ctl, node_id, dst)) {
		first = 2;
	}
	if (priority != NULL) {
		first--;
		routes[first] = *priority;
	}
	for (uint8_t i = first; i < MIN(count, first + RETURN_ROUTES) && ret == 0; i++) {
		ret = assign_route(ctl, suc, node_id, dst, i - first, &routes[i]);
	}
	if (ret == 0 && priority != NULL) {
		/* Route Number 0, once it is there (5006 clause 4.3.2.31). */
		const uint8_t cmd[ARP_LEN] = {ZWAVE_CC_PROTOCOL,
					      suc ? ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE_PRIORITY
						  : ZWAVE_CMD_ASSIGN_RETURN_ROUTE_PRIORITY,
					      dst};

		ret = ctl_send(ctl, node_id, cmd, sizeof(cmd));
	}

	return ret;
}

int zwave_ctl_assign_return_routes(struct zwave_ctl *ctl, uint16_t node_id, uint16_t dst)
{
	return assign_routes(ctl, false, node_id, dst, NULL);
}

int zwave_ctl_assign_priority_return_route(struct zwave_ctl *ctl, uint16_t node_id, uint16_t dst,
					   const struct zwave_nwk_route *priority)
{
	return assign_routes(ctl, false, node_id, dst, priority);
}

int zwave_ctl_assign_suc_return_routes(struct zwave_ctl *ctl, uint16_t node_id,
				       const struct zwave_nwk_route *priority)
{
	return assign_routes(ctl, true, node_id, ctl->home.suc_id, priority);
}

int zwave_ctl_delete_return_routes(struct zwave_ctl *ctl, uint16_t node_id, bool suc)
{
	const uint8_t dst = suc ? ctl->home.suc_id : own_id(ctl);

	if (node_id == own_id(ctl) || !in_list(ctl, node_id) || !in_list(ctl, dst)) {
		return -ENOENT;
	}

	/*
	 * No clause describes a deletion: a new set of routes to the controller that is direct
	 * range alone. shortcut: other destinations keep theirs, needed if nodes associated with
	 * each other are to forget them.
	 */
	return assign_route(ctl, suc, node_id, dst, 0, &(const struct zwave_nwk_route){0});
}

int zwave_ctl_node(struct zwave_ctl *ctl, uint16_t node_id, struct zwave_ctl_node *node)
{
	int ret = -ENOENT;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (in_list(ctl, node_id)) {
		if (node != NULL) {
			*node = *entry(ctl, node_id);
		}
		ret = 0;
	} else if (in_lr_list(ctl, node_id)) {
		const struct zwave_ctl_lr_node *lr = lr_entry(ctl, node_id);

		if (node != NULL) {
			*node = (struct zwave_ctl_node){
				.basic = ZWAVE_NWK_BASIC_END_NODE,
				.generic = lr->info.generic,
				.specific = lr->info.specific,
			};
			memcpy(node->capability, lr->info.capability, sizeof(node->capability));
		}
		ret = 0;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

bool zwave_ctl_nls(const struct zwave_ctl *ctl, uint16_t node_id)
{
	return node_id != ZWAVE_NODE_ID_UNINIT && node_id <= ZWAVE_NODE_ID_MAX &&
	       (ctl->nls[(node_id - 1) / BITS_PER_BYTE] & BIT((node_id - 1) % BITS_PER_BYTE)) != 0;
}

bool zwave_ctl_is_serving(const struct zwave_ctl *ctl)
{
	return ctl->mode == MODE_SERVE;
}

int zwave_ctl_enable_nls(struct zwave_ctl *ctl, uint16_t node_id)
{
	int ret = -ENOENT;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (in_list(ctl, node_id)) {
		ret = set_nls(ctl, node_id, true);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_restore_home(struct zwave_ctl *ctl, uint32_t home_id, uint8_t node_id)
{
	int ret;

	if (home_id == 0 || node_id == ZWAVE_NODE_ID_UNINIT || node_id > ZWAVE_NODE_ID_MAX) {
		return -EINVAL;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode != MODE_IDLE || !is_alone(ctl)) {
		ret = -EBUSY;
	} else {
		clear_nodes(ctl);
		form(ctl);
		ctl->home.home_id = home_id;
		ctl->home.node_id = node_id;
		ctl->home.last_id = node_id;
		ctl->home.suc_id = can_be_suc(ctl) ? node_id : ZWAVE_NODE_ID_UNINIT;
		ret = set_own_entry(ctl);
		if (ret == 0) {
			ret = save_home(ctl);
		}
		zwave_nwk_set_address(ctl->nwk, home_id, node_id);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_restore_node(struct zwave_ctl *ctl, uint16_t node_id,
			   const struct zwave_ctl_node *node)
{
	int ret = 0;

	if (IN_RANGE(node_id, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX)) {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		ret = put_lr_node(ctl, node_id, node);
		if (ret == 0 && node_id > ctl->home.last_lr_id) {
			ctl->home.last_lr_id = node_id;
			ret = save_home(ctl);
		}
		k_mutex_unlock(&ctl->lock);
		return ret;
	}
	if (node_id == ZWAVE_NODE_ID_UNINIT || node_id > ZWAVE_NODE_ID_MAX || node->generic == 0) {
		return -EINVAL;
	}
	if (node_id == own_id(ctl)) {
		/* Its entry follows the firmware. */
		return 0;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	*entry(ctl, node_id) = *node;
	save_node(ctl, node_id);
	/* Every restored node is a neighbour of this one until it is asked (5023 4.7.1.2). */
	set_neighbour(ctl, own_id(ctl), node_id, true);
	if (node_id > ctl->home.last_id) {
		ctl->home.last_id = node_id;
		ret = save_home(ctl);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_restore_neighbours(struct zwave_ctl *ctl, uint16_t node_id,
				 const uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE])
{
	int ret = -ENOENT;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (in_list(ctl, node_id)) {
		memcpy(entry(ctl, node_id)->neighbours, mask, ZWAVE_NWK_NODE_MASK_SIZE);
		save_node(ctl, node_id);
		ret = 0;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_init(struct zwave_ctl *ctl, struct zwave_nwk *nwk, const struct device *radio,
		   const struct zwave_nwk_node_info *info, const struct zwave_nwk_cb *nwk_cb,
		   const struct zwave_ctl_cb *cb)
{
	int ret;

	if (info->basic == ZWAVE_NWK_BASIC_END_NODE || info->fl_interval_ms != 0) {
		return -EINVAL;
	}
	ret = zwave_nwk_init(nwk, radio, info, nwk_cb);
	if (ret != 0) {
		return ret;
	}

	memset(ctl, 0, sizeof(*ctl));
	ctl->nwk = nwk;
	ctl->cb = cb;
	k_mutex_init(&ctl->lock);
	k_work_init_delayable(&ctl->work, work_fn);
	k_work_init_delayable(&ctl->nwi_work, nwi_work_fn);
	nwk->ctl = ctl;

	return 0;
}

int zwave_ctl_set_priority_route(struct zwave_ctl *ctl, uint16_t node_id,
				 const struct zwave_nwk_route *route)
{
	struct zwave_ctl_priority priority = {0};
	int ret;

	if (!in_list(ctl, node_id) || node_id == own_id(ctl)) {
		return -ENOENT;
	}
	if (route != NULL) {
		priority.rate = FIELD_GET(ZWAVE_NWK_ROUTE_RATE, route->flags);
		if (priority.rate == 0 || route->hops > ZWAVE_NWK_MAX_REPEATERS) {
			return -EINVAL;
		}
		for (int i = 0; i < route->hops; i++) {
			if (!in_list(ctl, route->repeaters[i])) {
				return -EINVAL;
			}
			priority.repeaters[i] = route->repeaters[i];
		}
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = set_priority(ctl, node_id, &priority);
	k_mutex_unlock(&ctl->lock);

	return ret;
}

bool zwave_ctl_priority_route(struct zwave_ctl *ctl, uint16_t node_id,
			      struct zwave_nwk_route *route)
{
	const struct zwave_ctl_priority *priority;

	if (node_id == ZWAVE_NODE_ID_UNINIT || node_id > ZWAVE_NODE_ID_MAX ||
	    ctl->priority[node_id - 1].rate == 0) {
		return false;
	}
	priority = &ctl->priority[node_id - 1];
	*route = (struct zwave_nwk_route){
		.flags = FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, priority->rate),
	};
	while (route->hops < ZWAVE_NWK_MAX_REPEATERS && priority->repeaters[route->hops] != 0) {
		route->repeaters[route->hops] = priority->repeaters[route->hops];
		route->hops++;
	}

	return true;
}

int zwave_ctl_start(struct zwave_ctl *ctl)
{
	int ret = settings_subsys_init();

	if (ret == 0) {
		ret = settings_load_subtree_direct(STORE, load, ctl);
	}
	if (ret == 0) {
		ret = ctl->load_err;
	}
	if (ret != 0) {
		return ret;
	}
	if (ctl->home.home_id == 0) {
		ret = new_network(ctl);
	} else {
		if (ctl->home.node_id == ZWAVE_NODE_ID_UNINIT) {
			/* Stored before there were roles, by a controller that formed it. */
			form(ctl);
		}
		/* It follows the firmware and the frequency plan. */
		ret = set_own_entry(ctl);
	}
	if (ret != 0) {
		return ret;
	}

	return zwave_nwk_start(ctl->nwk, ctl->home.home_id, own_id(ctl));
}

int zwave_ctl_reset(struct zwave_ctl *ctl)
{
	int ret;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = ctl->mode == MODE_LEARN ? zwave_ctl_learn_mode(ctl, ZWAVE_CTL_LEARN_OFF)
				      : set_mode(ctl, ctl->mode, ZWAVE_CTL_OFF);
	if (ret == 0) {
		ctl->smart_start = false;
		zwave_nwk_update_promiscuous(ctl->nwk);
		/* The nodes first: a reset cut short must not leave them in the new network. */
		clear_nodes(ctl);
		ret = new_network(ctl);
	}
	k_mutex_unlock(&ctl->lock);

	return ret == 0 ? zwave_nwk_start(ctl->nwk, ctl->home.home_id, own_id(ctl)) : ret;
}
