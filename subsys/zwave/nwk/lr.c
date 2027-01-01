/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave network layer of an end node in Long Range (5006 chapter 6).
 *
 * All frames go directly between the node and the controller. The node joins by SmartStart only.
 */

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "nwk_internal.h"

LOG_MODULE_DECLARE(zwave_nwk, CONFIG_ZWAVE_NWK_LOG_LEVEL);

/** nwkNonSecureInclusionCommandTimeout: between the commands of an inclusion, before S2. */
#define INCLUSION_STEP_TIMEOUT K_SECONDS(10)
/** NodeID in Assign IDs and Exclude Request Confirmation: 12 bits. */
#define IDS_NODE_MASK          GENMASK(11, 0)

bool zwave_nwk_lr_able(const struct zwave_nwk *nwk)
{
	/* Long Range has no nodes that wake every 250 ms (5006 Table 6.4). */
	return nwk->ctl == NULL && nwk->info->fl_interval_ms != ZWAVE_MAC_FL_250MS &&
	       zwave_mac_region_lr(zwave_mac_region_for(nwk->mac.region, true));
}

int zwave_nwk_change_region(struct zwave_nwk *nwk, enum zwave_radio_region region)
{
	const bool started = nwk->mac.started;
	int ret = 0;

	if (region == nwk->mac.region) {
		return 0;
	}
	if (started) {
		ret = zwave_mac_stop(&nwk->mac);
	}
	if (ret == 0) {
		ret = zwave_mac_set_region(&nwk->mac, region);
	}
	if (started) {
		/* Also when it kept the old channels. */
		int err = zwave_mac_start(&nwk->mac);

		ret = ret != 0 ? ret : err;
	}
	if (ret != 0) {
		LOG_ERR("changing the frequency plan failed: %d", ret);
	}

	return ret;
}

void zwave_nwk_use_lr(struct zwave_nwk *nwk, bool lr)
{
	if (nwk->ctl == NULL) {
		(void)zwave_nwk_change_region(nwk, zwave_mac_region_for(nwk->mac.region, lr));
	}
}

/** Broadcast what the node advertises with @p cmd, on @p home_id or, if 0, on its own. */
static int broadcast_info(struct zwave_nwk *nwk, enum zwave_lr_cmd cmd, uint32_t home_id)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len = zwave_nwk_lr_nif_encode(nwk->info, cmd, buf, sizeof(buf));

	return len < 0 ? len
		       : zwave_nwk_send_direct(nwk, home_id, 0, ZWAVE_NODE_ID_BROADCAST, buf, len,
					       false, ZWAVE_RADIO_RATE_LR1, 0);
}

int zwave_nwk_lr_smart_start(struct zwave_nwk *nwk, bool include)
{
	nwk->smart_start_lr_asked = nwk->smart_start_lr_asked || include;

	return broadcast_info(
		nwk, include ? ZWAVE_LR_CMD_SMART_START_INCLUDE : ZWAVE_LR_CMD_SMART_START_PRIME,
		nwk->nwi_home_id);
}

int zwave_nwk_lr_exclude_request(struct zwave_nwk *nwk)
{
	return broadcast_info(nwk, ZWAVE_LR_CMD_EXCLUDE_REQUEST, 0);
}

int zwave_nwk_lr_included_info(struct zwave_nwk *nwk)
{
	uint8_t info[DL_PARAM + sizeof(uint32_t)] = {ZWAVE_CC_LONG_RANGE,
						     ZWAVE_LR_CMD_INCLUDED_NODE_INFO};

	sys_put_be32(nwk->nwi_home_id, &info[DL_PARAM]);

	return zwave_nwk_send_direct(nwk, 0, 0, ZWAVE_NODE_ID_BROADCAST, info, sizeof(info), false,
				     ZWAVE_RADIO_RATE_LR1, 0);
}

/** Take the NodeID and HomeID of a new network (5006 clause 6.3.1.4.3). */
static void assign_ids(struct zwave_nwk *nwk, const uint8_t *p, uint8_t len)
{
	uint16_t node;
	uint32_t home;

	/* Only as the answer to an Inclusion Request. */
	if (!nwk->smart_start || !nwk->smart_start_lr_asked || len < LR_IDS_LEN) {
		return;
	}
	node = sys_get_be16(&p[DL_PARAM]) & IDS_NODE_MASK;
	home = sys_get_be32(&p[LR_IDS_HOME]);
	if (!IN_RANGE(node, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX) || home == 0) {
		return;
	}
	nwk->smart_start = false;
	k_work_cancel_delayable(&nwk->smart_start_work);
	zwave_nwk_set_address(nwk, home, node);
	nwk->learn_included = true;
}

/** Whether an Exclude Request Confirmation is for this node. */
static bool confirms_exclusion(const struct zwave_nwk *nwk, const uint8_t *p, uint8_t len)
{
	return nwk->learning && !nwk->learn_included && nwk->node_id != ZWAVE_NODE_ID_UNINIT &&
	       len >= LR_IDS_LEN && p[DL_CC] == ZWAVE_CC_LONG_RANGE &&
	       p[DL_CMD] == ZWAVE_LR_CMD_EXCLUDE_CONFIRM &&
	       (sys_get_be16(&p[DL_PARAM]) & IDS_NODE_MASK) == nwk->node_id &&
	       sys_get_be32(&p[LR_IDS_HOME]) == nwk->home_id;
}

bool zwave_nwk_lr_is_exclusion(const struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	return f->dst == nwk->node_id && confirms_exclusion(nwk, f->payload, f->payload_len);
}

void zwave_nwk_lr_rx(struct zwave_nwk *nwk, const struct zwave_mac_frame *f, const uint8_t *p,
		     uint8_t len)
{
	uint8_t nif[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int nif_len;

	if (f->dst == ZWAVE_NODE_ID_LR_BROADCAST) {
		/* What a node takes is singlecast. */
		return;
	}
	if (len >= DL_PARAM && p[DL_CC] == ZWAVE_CC_LONG_RANGE) {
		switch (p[DL_CMD]) {
		case ZWAVE_LR_CMD_NO_OPERATION:
			zwave_nwk_heard(nwk);
			break;
		case ZWAVE_LR_CMD_REQUEST_NODE_INFO:
			zwave_nwk_heard(nwk);
			nif_len = zwave_nwk_lr_nif_encode(nwk->info, ZWAVE_LR_CMD_NODE_INFO, nif,
							  sizeof(nif));
			if (nif_len > 0) {
				(void)zwave_nwk_reply(nwk, f->src, nif, nif_len);
			}
			break;
		case ZWAVE_LR_CMD_ASSIGN_ID:
			if (!nwk->rx_secure) {
				assign_ids(nwk, p, len);
			}
			break;
		case ZWAVE_LR_CMD_INCLUSION_STEP_COMPLETE:
			if (!nwk->rx_secure && nwk->learn_included) {
				zwave_nwk_learn_end(nwk, ZWAVE_NWK_EVT_INCLUDED);
			}
			break;
		case ZWAVE_LR_CMD_EXCLUDE_CONFIRM:
			if (!nwk->rx_secure && confirms_exclusion(nwk, p, len)) {
				zwave_nwk_leave(nwk);
				if (nwk->nwi_home_id != 0) {
					zwave_nwk_set_address(nwk, nwk->nwi_home_id,
							      ZWAVE_NODE_ID_UNINIT);
				}
				zwave_nwk_learn_end(nwk, ZWAVE_NWK_EVT_EXCLUDED);
			}
			break;
		default:
			break;
		}
	}
	/* Assign IDs, No Operation or another command: the inclusion goes on. */
	if (nwk->learn_included) {
		k_work_reschedule_for_queue(&nwk->workq, &nwk->learn_timeout,
					    INCLUSION_STEP_TIMEOUT);
	}
}
