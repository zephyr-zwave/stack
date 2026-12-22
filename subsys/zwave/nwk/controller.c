/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave primary controller (5006 clauses 4.5.3 to 4.5.6): forms a network, adds and
 *	  removes nodes and keeps the node list in settings, under "zwave_ctl/".
 *
 * Works on one node at a time, in the network layer's thread. Adding (5006 Figure 4.21):
 * Transfer Presentation every 2 s until a Node Information Frame comes, Assign IDs, NOP to
 * verify, then neighbour discovery (Figure 4.45). Removing (Figures 4.29 and 4.30) is the same
 * with NodeID 0, and the NOP must stay unanswered.
 *
 * shortcut: classic and direct range only. No Network Wide Inclusion, SmartStart, SUC or SIS,
 * replication or leaving as a controller; each needs its own step in this state machine.
 */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "nwk_internal.h"

LOG_MODULE_DECLARE(zwave_nwk, CONFIG_ZWAVE_NWK_LOG_LEVEL);

/** nwkTransferPresentationRepeatTime (5006 Table 4.73). */
#define TP_REPEAT         K_SECONDS(2)
/** Longest neighbour discovery: a fixed part, for no clause gives one... */
#define DISCOVERY_MS      10000
/** ...and one for each node to probe, which may be gone: all the MAC's retransmissions. */
#define DISCOVERY_NODE_MS 200
/** Find Nodes in Range: Data rate code of an enum zwave_radio_rate (5006 Table 4.34). */
#define FIND_RATE(rate)   ((rate) + 1)

/** Settings subtree. */
#define STORE      "zwave_ctl"
/** HomeID and last assigned NodeID, below @ref STORE. */
#define STORE_HOME "home"
/** Nodes by NodeID, below @ref STORE. */
#define STORE_NODE "n"

/** What the controller is doing. */
enum ctl_mode {
	MODE_IDLE,
	MODE_ADD,
	MODE_REMOVE,
};

/** How far it is with it. */
enum ctl_step {
	/** Waiting for a Node Information Frame. */
	STEP_WAIT,
	/** Giving the node its IDs. */
	STEP_ASSIGN,
	/** Waiting for the Command Complete to Find Nodes in Range. */
	STEP_FIND,
	/** Waiting for Range Info. */
	STEP_GET,
};

/** The node list entry of a NodeID, 1 to @ref ZWAVE_NODE_ID_MAX. */
static struct zwave_ctl_node *entry(struct zwave_ctl *ctl, uint8_t id)
{
	return &ctl->nodes[id - 1];
}

/** Whether a NodeID is in the node list. No node has Generic Device Class 0. */
static bool in_list(struct zwave_ctl *ctl, uint8_t id)
{
	return id != ZWAVE_NODE_ID_UNINIT && id <= ZWAVE_NODE_ID_MAX &&
	       entry(ctl, id)->generic != 0;
}

/** Store the HomeID and the last assigned NodeID. */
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

/** Load one setting; see settings_load_direct_cb. The first error stays in @c load_err. */
static int load(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg, void *param)
{
	struct zwave_ctl *ctl = param;
	const char *next;
	void *dst = NULL;
	size_t size = 0;

	if (settings_name_steq(key, STORE_HOME, &next) && next == NULL) {
		dst = &ctl->home;
		size = sizeof(ctl->home);
	} else if (settings_name_steq(key, STORE_NODE, &next) && next != NULL) {
		unsigned long id = strtoul(next, NULL, 10);

		if (id > ZWAVE_CTL_NODE_ID && id <= ZWAVE_NODE_ID_MAX) {
			dst = entry(ctl, id);
			size = sizeof(struct zwave_ctl_node);
		}
	}
	if (dst == NULL || len != size || read_cb(cb_arg, dst, size) != size) {
		LOG_ERR("cannot read %s", key);
		ctl->load_err = -EIO;
	}

	return 0;
}

/** Put the controller in a new network, on a HomeID of its own. */
static int new_network(struct zwave_ctl *ctl)
{
	ctl->home.home_id = zwave_nwk_random_home_id();
	ctl->home.last_id = ZWAVE_CTL_NODE_ID;

	return save_home(ctl);
}

/** Drop a node from the node list, and from every node's neighbours. */
static void drop_node(struct zwave_ctl *ctl, uint8_t id)
{
	const int byte = (id - 1) / BITS_PER_BYTE;
	const uint8_t bit = BIT((id - 1) % BITS_PER_BYTE);

	memset(entry(ctl, id), 0, sizeof(struct zwave_ctl_node));
	save_node(ctl, id);
	for (int i = ZWAVE_CTL_NODE_ID + 1; i <= ZWAVE_NODE_ID_MAX; i++) {
		if (entry(ctl, i)->neighbours[byte] & bit) {
			entry(ctl, i)->neighbours[byte] &= ~bit;
			save_node(ctl, i);
		}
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

/** Go to a step and give it a time; the timer's function acts by step. */
static void enter_step(struct zwave_ctl *ctl, enum ctl_step step, k_timeout_t timeout)
{
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->step = step;
	k_work_reschedule_for_queue(&zwave_nwk_workq, &ctl->work, timeout);
	k_mutex_unlock(&ctl->lock);
}

/** Start or stop a mode; see @ref zwave_ctl_add_node. */
static int set_mode(struct zwave_ctl *ctl, enum ctl_mode mode, bool on)
{
	int ret = 0;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode != MODE_IDLE && ctl->step != STEP_WAIT) {
		ret = -EBUSY;
	} else if (on) {
		ctl->mode = mode;
		/* Joining nodes are on HomeIDs of their own. */
		zwave_mac_set_promiscuous(&ctl->nwk->mac, true);
		enter_step(ctl, STEP_WAIT, K_NO_WAIT);
	} else if (ctl->mode == mode) {
		ctl->mode = MODE_IDLE;
		zwave_mac_set_promiscuous(&ctl->nwk->mac, false);
		(void)k_work_cancel_delayable(&ctl->work);
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_add_node(struct zwave_ctl *ctl, bool on)
{
	return set_mode(ctl, MODE_ADD, on);
}

int zwave_ctl_remove_node(struct zwave_ctl *ctl, bool on)
{
	return set_mode(ctl, MODE_REMOVE, on);
}

/** Done with the node: end the mode, or wait for another one after a failure. */
static void finish(struct zwave_ctl *ctl, enum zwave_ctl_event event, uint8_t node_id)
{
	if (event == ZWAVE_CTL_EVT_NODE_FAILED) {
		enter_step(ctl, STEP_WAIT, TP_REPEAT);
	} else {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		ctl->step = STEP_WAIT;
		(void)set_mode(ctl, ctl->mode, false);
		k_mutex_unlock(&ctl->lock);
	}
	ctl->cb->event(ctl, event, node_id);
}

/** The timer: repeat the Transfer Presentation, or give up a neighbour discovery. */
static void work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct zwave_ctl *ctl = CONTAINER_OF(dwork, struct zwave_ctl, work);
	uint8_t tp[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_OPT_NWI};
	int ret;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode == MODE_IDLE) {
		k_mutex_unlock(&ctl->lock);
		return;
	}
	if (ctl->step != STEP_WAIT) {
		k_mutex_unlock(&ctl->lock);
		LOG_WRN("node %u did not complete neighbour discovery", ctl->node_id);
		finish(ctl, ZWAVE_CTL_EVT_NODE_ADDED, ctl->node_id);
		return;
	}
	tp[DL_PARAM] |= ctl->mode == MODE_ADD ? TP_OPT_INCLUDE : TP_OPT_EXCLUDE;
	enter_step(ctl, STEP_WAIT, TP_REPEAT);
	k_mutex_unlock(&ctl->lock);

	ret = zwave_nwk_send_direct(ctl->nwk, 0, 0, ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp), false,
				    DEFAULT_RATE);
	if (ret != 0) {
		LOG_WRN("Transfer Presentation failed: %d", ret);
	}
}

/** Send Assign IDs to a node, on its HomeID or, with @p home_id 0, on this network's. */
static int assign_ids(struct zwave_ctl *ctl, uint32_t home_id, uint32_t ack_home_id, uint8_t dst,
		      uint8_t new_id)
{
	uint8_t cmd[ASSIGN_ID_LEN] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, new_id};

	if (new_id != ZWAVE_NODE_ID_UNINIT) {
		sys_put_be32(ctl->home.home_id, &cmd[ASSIGN_ID_HOME]);
	}

	return zwave_nwk_send_direct(ctl->nwk, home_id, ack_home_id, dst, cmd, sizeof(cmd), true,
				     ctl->rate);
}

/** Send a NOP to a node; 0 if it answers. */
static int nop(struct zwave_ctl *ctl, uint8_t dst)
{
	static const uint8_t cmd[] = {ZWAVE_CC_NO_OPERATION};

	return zwave_nwk_send_direct(ctl->nwk, 0, 0, dst, cmd, sizeof(cmd), true, ctl->rate);
}

/** Ask the new node which AL nodes it reaches (5006 clause 4.3.2.4). */
static void find_neighbours(struct zwave_ctl *ctl)
{
	uint8_t cmd[DL_PARAM + 1 + ZWAVE_NWK_NODE_MASK_SIZE + 2] = {
		ZWAVE_CC_PROTOCOL,
		ZWAVE_CMD_FIND_NODES_IN_RANGE,
	};
	uint8_t *mask = &cmd[DL_PARAM + 1];
	uint8_t mask_len = 0;
	int count = 0;
	int ret;

	/* shortcut: no FL neighbours, which take a beam each; needed for routes to FL nodes. */
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		if (id == ctl->node_id || !in_list(ctl, id) ||
		    !zwave_ctl_node_listening(entry(ctl, id))) {
			continue;
		}
		mask[(id - 1) / BITS_PER_BYTE] |= BIT((id - 1) % BITS_PER_BYTE);
		mask_len = (id - 1) / BITS_PER_BYTE + 1;
		count++;
	}
	cmd[DL_PARAM] = FIND_SPEED_PRESENT | FIELD_PREP(FIND_MASK_LEN, mask_len);
	mask[mask_len] = WAKE_UP_NONE;
	mask[mask_len + 1] = FIELD_PREP(FIND_DATA_RATE, FIND_RATE(DEFAULT_RATE));

	enter_step(ctl, STEP_FIND, K_MSEC(DISCOVERY_MS + count * DISCOVERY_NODE_MS));
	ret = zwave_nwk_send_direct(ctl->nwk, 0, 0, ctl->node_id, cmd,
				    DL_PARAM + 1 + mask_len + 2, true, ctl->rate);
	if (ret != 0) {
		LOG_WRN("Find Nodes in Range to %u failed: %d", ctl->node_id, ret);
	}
}

/** Add the node that sent @p nif (5006 Figure 4.21). */
static void include(struct zwave_ctl *ctl, const struct zwave_mac_frame *f,
		    const struct zwave_ctl_nif *nif)
{
	uint8_t id = free_id(ctl);

	if (id == ZWAVE_NODE_ID_UNINIT) {
		LOG_WRN("no NodeID left");
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	/* Before the node may have it, so that it is never given out twice. */
	ctl->home.last_id = id;
	if (save_home(ctl) != 0) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
		return;
	}

	/* The ACK may get lost while the node takes its IDs: the NOP decides. */
	(void)assign_ids(ctl, f->home_id, 0, f->src, id);
	if (nop(ctl, id) != 0) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	k_mutex_lock(&ctl->lock, K_FOREVER);
	ctl->node_id = id;
	*entry(ctl, id) = nif->node;
	ctl->nwk->last_rate[id] = ctl->rate + 1;
	k_mutex_unlock(&ctl->lock);
	save_node(ctl, id);

	if (ctl->cb->node_info != NULL) {
		ctl->cb->node_info(ctl, id, nif);
	}
	find_neighbours(ctl);
}

/** Remove the node that sent a Node Information Frame (5006 Figures 4.29 and 4.30). */
static void exclude(struct zwave_ctl *ctl, const struct zwave_mac_frame *f,
		    const struct zwave_ctl_nif *nif)
{
	bool foreign = f->home_id != ctl->home.home_id;
	uint8_t id = foreign ? ZWAVE_NODE_ID_UNINIT : f->src;

	/* A foreign node hears this network's HomeID and answers on its own. */
	if (assign_ids(ctl, 0, foreign ? f->home_id : 0, f->src, ZWAVE_NODE_ID_UNINIT) != 0 ||
	    (!foreign && nop(ctl, f->src) == 0)) {
		finish(ctl, ZWAVE_CTL_EVT_NODE_FAILED, id);
		return;
	}
	if (!foreign) {
		k_mutex_lock(&ctl->lock, K_FOREVER);
		drop_node(ctl, f->src);
		k_mutex_unlock(&ctl->lock);
	}
	if (ctl->cb->node_info != NULL) {
		ctl->cb->node_info(ctl, id, nif);
	}
	finish(ctl, ZWAVE_CTL_EVT_NODE_REMOVED, id);
}

/** Handle a Node Information Frame, by mode. */
static void node_info(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		      uint8_t len)
{
	bool own = f->home_id == ctl->home.home_id;
	bool joining = f->src == ZWAVE_NODE_ID_UNINIT || f->src == ZWAVE_NODE_ID_JOINING;
	bool included = !joining && f->src <= ZWAVE_NODE_ID_MAX &&
			!(own && f->src == ZWAVE_CTL_NODE_ID);
	struct zwave_ctl_nif nif;
	enum ctl_mode mode;

	if (zwave_nwk_nif_decode(p, len, &nif) != 0 || nif.node.generic == 0) {
		return;
	}

	k_mutex_lock(&ctl->lock, K_FOREVER);
	mode = ctl->step == STEP_WAIT ? ctl->mode : MODE_IDLE;
	if ((mode == MODE_ADD && joining) || (mode == MODE_REMOVE && included)) {
		ctl->step = STEP_ASSIGN;
		ctl->rate = f->rate;
		(void)k_work_cancel_delayable(&ctl->work);
	} else {
		mode = MODE_IDLE;
	}
	k_mutex_unlock(&ctl->lock);

	if (mode != MODE_IDLE) {
		ctl->cb->event(ctl, ZWAVE_CTL_EVT_NODE_FOUND, own ? f->src : ZWAVE_NODE_ID_UNINIT);
	}
	if (mode == MODE_ADD) {
		include(ctl, f, &nif);
	} else if (mode == MODE_REMOVE) {
		exclude(ctl, f, &nif);
	} else if (own && in_list(ctl, f->src) && ctl->cb->node_info != NULL) {
		/* Not expected by the network layer: for the application (5006 4.3.2.1.3). */
		ctl->cb->node_info(ctl, f->src, &nif);
	}
}

bool zwave_ctl_wants(struct zwave_ctl *ctl, const struct zwave_mac_frame *f)
{
	return ctl->mode != MODE_IDLE && f->header_type == ZWAVE_MAC_HDR_SINGLECAST &&
	       (f->dst == ZWAVE_NODE_ID_BROADCAST || f->dst == ctl->nwk->node_id) &&
	       f->payload_len > DL_CMD && f->payload[DL_CC] == ZWAVE_CC_PROTOCOL &&
	       f->payload[DL_CMD] == ZWAVE_CMD_NODE_INFO;
}

void zwave_ctl_rx(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		  uint8_t len)
{
	static const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE,
				      WAKE_UP_NONE};
	bool from_new = ctl->mode == MODE_ADD && f->src == ctl->node_id;
	uint8_t mask_len;
	int ret;

	switch (p[DL_CMD]) {
	case ZWAVE_CMD_NODE_INFO:
		node_info(ctl, f, p, len);
		break;
	case ZWAVE_CMD_COMMAND_COMPLETE:
		if (from_new && ctl->step == STEP_FIND) {
			enter_step(ctl, STEP_GET, K_MSEC(DISCOVERY_MS));
			ret = zwave_nwk_send_direct(ctl->nwk, 0, 0, f->src, get, sizeof(get), true,
						    ctl->rate);
			if (ret != 0) {
				LOG_WRN("Get Nodes in Range to %u failed: %d", f->src, ret);
			}
		}
		break;
	case ZWAVE_CMD_NODE_RANGE_INFO:
		if (!from_new || ctl->step != STEP_GET || len <= DL_PARAM) {
			break;
		}
		mask_len = FIELD_GET(FIND_MASK_LEN, p[DL_PARAM]);
		if (len < DL_PARAM + 1 + mask_len || mask_len > ZWAVE_NWK_NODE_MASK_SIZE) {
			break;
		}
		k_mutex_lock(&ctl->lock, K_FOREVER);
		memcpy(entry(ctl, f->src)->neighbours, &p[DL_PARAM + 1], mask_len);
		k_mutex_unlock(&ctl->lock);
		save_node(ctl, f->src);
		finish(ctl, ZWAVE_CTL_EVT_NODE_ADDED, f->src);
		break;
	default:
		break;
	}
}

int zwave_ctl_remove_failed(struct zwave_ctl *ctl, uint8_t node_id)
{
	static const uint8_t cmd[] = {ZWAVE_CC_NO_OPERATION};
	struct zwave_ctl_node node;
	int ret = zwave_ctl_node(ctl, node_id, &node);

	if (ret != 0 || node_id == ZWAVE_CTL_NODE_ID) {
		return -ENOENT;
	}
	if (zwave_ctl_node_fl_interval_ms(&node) != 0) {
		/* shortcut: reaching it takes a beam; lift this when the driver sends them. */
		return -ENOTSUP;
	}
	if (zwave_ctl_node_listening(&node)) {
		ret = zwave_nwk_send(ctl->nwk, node_id, cmd, sizeof(cmd));
		if (ret != -ETIMEDOUT) {
			return ret == 0 ? -EBUSY : ret;
		}
	}

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (ctl->mode != MODE_IDLE && ctl->step != STEP_WAIT) {
		ret = -EBUSY;
	} else {
		drop_node(ctl, node_id);
		ret = 0;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_node(struct zwave_ctl *ctl, uint8_t node_id, struct zwave_ctl_node *node)
{
	int ret = -ENOENT;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	if (in_list(ctl, node_id)) {
		if (node != NULL) {
			*node = *entry(ctl, node_id);
		}
		ret = 0;
	}
	k_mutex_unlock(&ctl->lock);

	return ret;
}

int zwave_ctl_init(struct zwave_ctl *ctl, struct zwave_nwk *nwk, const struct device *radio,
		   const struct zwave_nwk_node_info *info, const struct zwave_nwk_cb *nwk_cb,
		   const struct zwave_ctl_cb *cb)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_ctl_nif nif;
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
	nwk->ctl = ctl;

	/* The controller's own entry is not stored: it follows the firmware. */
	ret = zwave_nwk_nif_encode(info, buf, sizeof(buf));
	if (ret >= 0) {
		ret = zwave_nwk_nif_decode(buf, ret, &nif);
	}
	if (ret == 0) {
		*entry(ctl, ZWAVE_CTL_NODE_ID) = nif.node;
	}

	return ret;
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
		if (ret != 0) {
			return ret;
		}
	}

	return zwave_nwk_start(ctl->nwk, ctl->home.home_id, ZWAVE_CTL_NODE_ID);
}

int zwave_ctl_reset(struct zwave_ctl *ctl)
{
	int ret;

	k_mutex_lock(&ctl->lock, K_FOREVER);
	ret = set_mode(ctl, ctl->mode, false);
	if (ret == 0) {
		/* The nodes first: a reset cut short must not leave them in the new network. */
		for (int id = ZWAVE_CTL_NODE_ID + 1; id <= ZWAVE_NODE_ID_MAX; id++) {
			if (in_list(ctl, id)) {
				memset(entry(ctl, id), 0, sizeof(struct zwave_ctl_node));
				save_node(ctl, id);
			}
		}
		ret = new_network(ctl);
	}
	k_mutex_unlock(&ctl->lock);

	return ret == 0 ? zwave_nwk_start(ctl->nwk, ctl->home.home_id, ZWAVE_CTL_NODE_ID) : ret;
}
