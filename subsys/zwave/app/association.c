/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The Lifeline association group, managed by the Association (version 2, 5046 clause
 *	  3.2.4), Multi Channel Association (version 3, 5046 clause 3.2.34) and Association Group
 *	  Information (version 3, 5046 clause 3.2.10) Command Classes.
 */

#include <string.h>

#include "app_internal.h"

/** Association Set; same value in Multi Channel Association. */
#define ASSOCIATION_SET                   0x01
/** Association Get. */
#define ASSOCIATION_GET                   0x02
/** Association Report. */
#define ASSOCIATION_REPORT                0x03
/** Association Remove. */
#define ASSOCIATION_REMOVE                0x04
/** Association Supported Groupings Get. */
#define ASSOCIATION_GROUPINGS_GET         0x05
/** Association Supported Groupings Report. */
#define ASSOCIATION_GROUPINGS_REPORT      0x06
/** Association Specific Group Get. */
#define ASSOCIATION_SPECIFIC_GROUP_GET    0x0B
/** Association Specific Group Report. */
#define ASSOCIATION_SPECIFIC_GROUP_REPORT 0x0C
/** Multi Channel Association: separates NodeID from End Point destinations. */
#define MCA_MARKER                        0x00
/** Association Group Name Get (5046 clause 3.2.8.4). */
#define AGI_NAME_GET                      0x01
/** Association Group Name Report. */
#define AGI_NAME_REPORT                   0x02
/** Association Group Info Get. */
#define AGI_INFO_GET                      0x03
/** Association Group Info Report. */
#define AGI_INFO_REPORT                   0x04
/** Association Group Command List Get. */
#define AGI_CMD_LIST_GET                  0x05
/** Association Group Command List Report. */
#define AGI_CMD_LIST_REPORT               0x06
/** Association Group Info Get/Report: List Mode. */
#define AGI_LIST_MODE_GET                 BIT(6)
/** Association Group Info Report: List Mode. */
#define AGI_LIST_MODE_REPORT              BIT(7)
/** AGI profile General:Lifeline (5046 Table 3.36). */
#define AGI_PROFILE_LIFELINE              0x0001
/** Multi Channel Command Encapsulation (5046 Multi Channel Command Class). */
#define MULTI_CHANNEL_CMD_ENCAP           0x0D
/** Octets a Multi Channel Command Encapsulation adds. */
#define MULTI_CHANNEL_HDR_LEN             4
/** The Lifeline group, the only one (5046 clause 7.2.6.3.1). */
#define LIFELINE_GROUP                    1
/** Its name (5046 clause 3.2.8.3.8). */
#define LIFELINE_NAME                     "Lifeline"
/** Grouping Identifier meaning all groups in a Remove. */
#define ALL_GROUPS                        0

/** Lifeline destinations. */
static struct zwave_assoc_dest dests[CONFIG_ZWAVE_APP_LIFELINE_NODES];
/** Entries in @ref dests. */
static size_t ndests;

const struct zwave_assoc_dest *zwave_assoc_lifeline(size_t *n)
{
	*n = ndests;

	return dests;
}

int zwave_assoc_send(const struct zwave_assoc_dest *d, const uint8_t *data, uint8_t len)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];

	/* Root Device to Root Device goes non-encapsulated (5046 Table 3.136). */
	if (!d->ep_dest || d->ep == 0) {
		return zwave_cc_send(d->node, zwave_highest_sec(), data, len);
	}
	if (len > sizeof(buf) - MULTI_CHANNEL_HDR_LEN) {
		return -EINVAL;
	}
	buf[0] = ZWAVE_CC_MULTI_CHANNEL;
	buf[1] = MULTI_CHANNEL_CMD_ENCAP;
	buf[2] = 0; /* Source End Point: the Root Device. */
	buf[3] = d->ep;
	memcpy(&buf[MULTI_CHANNEL_HDR_LEN], data, len);

	return zwave_cc_send(d->node, zwave_highest_sec(), buf, len + MULTI_CHANNEL_HDR_LEN);
}

/** Whether two destinations are the same. */
static bool same(const struct zwave_assoc_dest *a, const struct zwave_assoc_dest *b)
{
	return a->node == b->node && a->ep_dest == b->ep_dest && (!a->ep_dest || a->ep == b->ep);
}

/**
 * @brief Add a destination.
 *
 * @param d The destination.
 * @return Whether it is in the group now: not if its NodeID is invalid or the group is full.
 */
static bool add(struct zwave_assoc_dest d)
{
	for (size_t i = 0; i < ndests; i++) {
		if (same(&dests[i], &d)) {
			return true;
		}
	}
	if (d.node == 0 || d.node > ZWAVE_NODE_ID_MAX || ndests == ARRAY_SIZE(dests)) {
		return false;
	}
	dests[ndests++] = d;

	return true;
}

/**
 * @brief Remove destinations.
 *
 * @param d Destination to remove, or NULL for all of kind @p ep_dest.
 * @param ep_dest Kind removed when @p d is NULL.
 */
static void drop(const struct zwave_assoc_dest *d, bool ep_dest)
{
	size_t kept = 0;

	for (size_t i = 0; i < ndests; i++) {
		bool match = d != NULL ? same(&dests[i], d) : dests[i].ep_dest == ep_dest;

		if (!match) {
			dests[kept++] = dests[i];
		}
	}
	ndests = kept;
}

/**
 * @brief Encode an Association or Multi Channel Association Report.
 *
 * @param cc Command Class.
 * @param buf Output, at least 6 + 3 * CONFIG_ZWAVE_APP_LIFELINE_NODES bytes.
 * @return Its length.
 */
static uint8_t report(uint8_t cc, uint8_t *buf)
{
	uint8_t n = 0;
	bool any_ep = false;

	buf[n++] = cc;
	buf[n++] = ASSOCIATION_REPORT;
	buf[n++] = LIFELINE_GROUP;
	buf[n++] = ARRAY_SIZE(dests);
	buf[n++] = 0; /* Reports to Follow */
	for (size_t i = 0; i < ndests; i++) {
		if (!dests[i].ep_dest) {
			buf[n++] = dests[i].node;
		}
		any_ep |= dests[i].ep_dest;
	}
	if (cc == ZWAVE_CC_MULTI_CHANNEL_ASSOCIATION && any_ep) {
		buf[n++] = MCA_MARKER;
		for (size_t i = 0; i < ndests; i++) {
			if (dests[i].ep_dest) {
				buf[n++] = dests[i].node;
				buf[n++] = dests[i].ep;
			}
		}
	}

	return n;
}

/**
 * @brief Find the Multi Channel Association marker.
 *
 * @param data The command.
 * @param len Its length.
 * @return Index of the marker, or @p len if there is none.
 */
static uint8_t marker(const uint8_t *data, uint8_t len)
{
	for (uint8_t i = 3; i < len; i++) {
		if (data[i] == MCA_MARKER) {
			return i;
		}
	}

	return len;
}

/** Association and Multi Channel Association Set, Get, Remove and Groupings Get. */
static enum zwave_cc_status assoc_handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					 uint8_t len)
{
	bool mca = data[0] == ZWAVE_CC_MULTI_CHANNEL_ASSOCIATION;
	uint8_t end = mca ? marker(data, len) : len;
	uint8_t group = len > 2 ? data[2] : ALL_GROUPS;

	switch (data[1]) {
	case ASSOCIATION_SET: {
		bool all = true;

		if (group != LIFELINE_GROUP) {
			return ZWAVE_CC_FAIL;
		}
		for (uint8_t i = 3; i < end; i++) {
			all &= add((struct zwave_assoc_dest){.node = data[i]});
		}
		for (uint8_t i = end + 1; i + 1 < len; i += 2) {
			all &= add((struct zwave_assoc_dest){
				.node = data[i], .ep = data[i + 1], .ep_dest = true});
		}
		zwave_store_lifeline();
		/* Partly ignored is a failure (5046 clause 4.2.8.5.1). */
		return all ? ZWAVE_CC_SUCCESS : ZWAVE_CC_FAIL;
	}
	case ASSOCIATION_GET: {
		uint8_t buf[6 + 3 * CONFIG_ZWAVE_APP_LIFELINE_NODES];

		/* An unsupported group gets group 1's destinations. */
		zwave_cc_reply(ctx, buf, report(data[0], buf));
		return ZWAVE_CC_SUCCESS;
	}
	case ASSOCIATION_REMOVE: {
		bool nodes = end > 3, eps = end + 1 < len;

		if (group != ALL_GROUPS && group != LIFELINE_GROUP) {
			return ZWAVE_CC_FAIL;
		}
		/* 5046 Tables 3.15 and 3.133: no destinations listed removes them all. */
		if (!nodes && !eps) {
			drop(NULL, false);
			if (mca) {
				drop(NULL, true);
			}
		}
		for (uint8_t i = 3; i < end; i++) {
			drop(&(struct zwave_assoc_dest){.node = data[i]}, false);
		}
		for (uint8_t i = end + 1; i + 1 < len; i += 2) {
			drop(&(struct zwave_assoc_dest){.node = data[i],
							.ep = data[i + 1],
							.ep_dest = true},
			     true);
		}
		zwave_store_lifeline();
		return ZWAVE_CC_SUCCESS;
	}
	case ASSOCIATION_GROUPINGS_GET: {
		const uint8_t rsp[] = {data[0], ASSOCIATION_GROUPINGS_REPORT, LIFELINE_GROUP};

		zwave_cc_reply(ctx, rsp, sizeof(rsp));
		return ZWAVE_CC_SUCCESS;
	}
	case ASSOCIATION_SPECIFIC_GROUP_GET:
		if (!mca) {
			/* Not a multi-button device. */
			const uint8_t rsp[] = {data[0], ASSOCIATION_SPECIFIC_GROUP_REPORT, 0};

			zwave_cc_reply(ctx, rsp, sizeof(rsp));
			return ZWAVE_CC_SUCCESS;
		}
		return ZWAVE_CC_NO_SUPPORT;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

/** Association Group Information: one group, the Lifeline. */
static enum zwave_cc_status agi_handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				       uint8_t len)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	uint8_t n = 0;

	/* Unsupported groups get group 1's information. */
	buf[n++] = ZWAVE_CC_ASSOCIATION_GRP_INFO;
	switch (data[1]) {
	case AGI_NAME_GET:
		buf[n++] = AGI_NAME_REPORT;
		buf[n++] = LIFELINE_GROUP;
		buf[n++] = strlen(LIFELINE_NAME);
		memcpy(&buf[n], LIFELINE_NAME, strlen(LIFELINE_NAME));
		n += strlen(LIFELINE_NAME);
		break;
	case AGI_INFO_GET:
		buf[n++] = AGI_INFO_REPORT;
		/* Same List Mode as asked, Dynamic Info 0, Group Count 1. */
		buf[n++] =
			(len > 2 && (data[2] & AGI_LIST_MODE_GET) ? AGI_LIST_MODE_REPORT : 0) | 1;
		buf[n++] = LIFELINE_GROUP;
		buf[n++] = 0; /* Mode */
		buf[n++] = AGI_PROFILE_LIFELINE >> 8;
		buf[n++] = AGI_PROFILE_LIFELINE & 0xFF;
		buf[n++] = 0; /* Reserved */
		buf[n++] = 0; /* Event Code */
		buf[n++] = 0;
		break;
	case AGI_CMD_LIST_GET: {
		uint8_t *list_len;

		buf[n++] = AGI_CMD_LIST_REPORT;
		buf[n++] = LIFELINE_GROUP;
		list_len = &buf[n++];
		STRUCT_SECTION_FOREACH(zwave_cc, c) {
			for (size_t i = 0; i < ARRAY_SIZE(c->lifeline_cmds); i++) {
				if (c->lifeline_cmds[i] != 0) {
					buf[n++] = c->cc;
					buf[n++] = c->lifeline_cmds[i];
				}
			}
		}
		*list_len = n - (list_len - buf) - 1;
		break;
	}
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
	zwave_cc_reply(ctx, buf, n);

	return ZWAVE_CC_SUCCESS;
}

void zwave_assoc_restore(const struct zwave_assoc_dest *d, size_t n)
{
	ndests = MIN(n, ARRAY_SIZE(dests));
	memcpy(dests, d, ndests * sizeof(*d));
}

static void reset(void)
{
	ndests = 0;
}

ZWAVE_CC_DEFINE(zwave_cc_association, .cc = ZWAVE_CC_ASSOCIATION, .version = 2, .in_nif = true,
		.handle = assoc_handle, .reset = reset);
ZWAVE_CC_DEFINE(zwave_cc_multi_channel_association, .cc = ZWAVE_CC_MULTI_CHANNEL_ASSOCIATION,
		.version = 3, .in_nif = true, .handle = assoc_handle);
ZWAVE_CC_DEFINE(zwave_cc_association_grp_info, .cc = ZWAVE_CC_ASSOCIATION_GRP_INFO, .version = 3,
		.in_nif = true, .handle = agi_handle);
