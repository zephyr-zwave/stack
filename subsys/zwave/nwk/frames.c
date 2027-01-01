/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave network layer frame formats: routing header (5006 clause 4.2.2.1), Explore
 *	  Frame header (5006 clause 4.2.3.1) and Node Information Frame Command (5006 clause
 *	  4.3.2.1).
 */

#include <errno.h>
#include <string.h>
#include <zephyr/sys/util.h>

#include "nwk_internal.h"

/** Routing header octet 1: Failed Hop (5006 Table 4.5). */
#define RH0_FAILED_HOP     GENMASK(7, 4)
/** Routing header octet 1: Routed Speed Modified. */
#define RH0_SPEED_MODIFIED BIT(4)
/** Routing header octet 1: Extended Header. */
#define RH0_EXT            BIT(3)
/** Routing header octet 1: R-Err. */
#define RH0_R_ERR          BIT(2)
/** Routing header octet 1: R-Ack. */
#define RH0_R_ACK          BIT(1)
/** Routing header octet 1: Direction. */
#define RH0_DIRECTION      BIT(0)
/** Routing header octet 2: Repeaters. */
#define RH1_REPEATERS      GENMASK(7, 4)
/** Routing header octet 2: Hops. */
#define RH1_HOPS           GENMASK(3, 0)
/** Extended header octet: Body Length. */
#define EXT_LEN            GENMASK(7, 4)
/** Extended header octet: Type. */
#define EXT_TYPE           GENMASK(3, 0)
/** Octets before the repeater list. */
#define RH_FIXED_LEN       2

/** Explore header octet 1: Version (5006 Table 4.14). */
#define EH0_VERSION   GENMASK(7, 5)
/** Explore header octet 1: Command. */
#define EH0_CMD       GENMASK(4, 0)
/** Explore header octet 2: Stop, Direction and Source Routed. */
#define EH1_FLAGS     GENMASK(2, 0)
/** Offset of Session Tx Random Interval. */
#define EH_INTERVAL   2
/** Offset of TTL and Repeater Count. */
#define EH_TTL        3
/** Explore header octet 4: TTL. */
#define EH3_TTL       GENMASK(7, 4)
/** Explore header octet 4: Repeater Count. */
#define EH3_REPEATERS GENMASK(3, 0)
/** Offset of Repeater 0. */
#define EH_REPEATER   4
/** The only Version (5006 clause 4.2.3.1.1). */
#define EH_VERSION    1

/** Repeater Count Result, in its octet of a Search Result (5006 Table 4.21). */
#define RESULT_REPEATERS GENMASK(3, 0)

/** NIF octet 1: Listening (5006 Table 4.25). */
#define NIF0_LISTENING        BIT(7)
/** NIF octet 1: Routing. */
#define NIF0_ROUTING          BIT(6)
/** NIF octet 1: Supported speed, 9.6 kbit/s (5006 Table 4.27). */
#define NIF0_SPEED_9K6        BIT(3)
/** NIF octet 1: Supported speed, 40 kbit/s. */
#define NIF0_SPEED_40K        BIT(4)
/** NIF octet 1: Protocol version. */
#define NIF0_PROTOCOL_VERSION GENMASK(2, 0)
/** Protocol version a sender advertises (5006 clause 4.3.2.1.2). */
#define NIF_PROTOCOL_VERSION  0x03
/** NIF octet 2: Optional functionality. */
#define NIF1_OPTIONAL         BIT(7)
/** NIF octet 2: an FL node waking up every 1000 ms. */
#define NIF1_SENSOR_1000MS    BIT(6)
/** NIF octet 2: an FL node waking up every 250 ms. */
#define NIF1_SENSOR_250MS     BIT(5)
/** NIF octet 2: Beam capability, to wake FL nodes. */
#define NIF1_BEAM             BIT(4)
/** NIF octet 2: Controller. */
#define NIF1_CONTROLLER       BIT(1)
/** NIF octet 2: Routing End Node. */
#define NIF1_ROUTING_END_NODE BIT(3)
/** NIF octet 2: Specific Device. */
#define NIF1_SPECIFIC_DEVICE  BIT(2)
/** NIF octet 3: Speed Extension, 100 kbit/s (5006 Table 4.28). */
#define NIF2_SPEED_100K       BIT(0)
/** NIF octet 3 in Long Range: Supported Speed, 100 kbit/s (5006 Table 6.5). */
#define LR_NIF2_SPEED_100K    BIT(1)
/** NIF octets before the device classes. */
#define NIF_CAPABILITY_LEN    3
/** NIF octets before the Command Classes of an end node; a controller has one more. */
#define NIF_HDR_LEN           (NIF_CAPABILITY_LEN + 2)

int zwave_nwk_rhdr_decode(const uint8_t *p, uint8_t len, bool ch3, struct zwave_nwk_rhdr *h)
{
	size_t n = RH_FIXED_LEN;

	if (len < RH_FIXED_LEN) {
		return -EBADMSG;
	}

	memset(h, 0, sizeof(*h));
	h->ch3 = ch3;
	h->r_err = (p[0] & RH0_R_ERR) != 0;
	h->r_ack = (p[0] & RH0_R_ACK) != 0;
	h->reply = (p[0] & RH0_DIRECTION) != 0;
	if (h->r_err) {
		h->failed_hop = FIELD_GET(RH0_FAILED_HOP, p[0]);
	} else if (!ch3) {
		h->speed_modified = (p[0] & RH0_SPEED_MODIFIED) != 0;
	}
	h->repeaters = FIELD_GET(RH1_REPEATERS, p[1]);
	h->hops = FIELD_GET(RH1_HOPS, p[1]);
	if (h->repeaters == 0 || h->repeaters > ZWAVE_NWK_MAX_REPEATERS || len < n + h->repeaters) {
		return -EBADMSG;
	}
	memcpy(h->repeater, &p[n], h->repeaters);
	n += h->repeaters;
	if (ch3) {
		if (len < n + 1) {
			return -EBADMSG;
		}
		h->dst_wake_up = p[n++];
	}

	if (p[0] & RH0_EXT) {
		if (len < n + 1) {
			return -EBADMSG;
		}
		h->ext_len = FIELD_GET(EXT_LEN, p[n]);
		h->ext_type = FIELD_GET(EXT_TYPE, p[n]);
		n++;
		if (len < n + h->ext_len) {
			return -EBADMSG;
		}
		h->ext_body = &p[n];
		n += h->ext_len;
	}

	return n;
}

int zwave_nwk_rhdr_encode(const struct zwave_nwk_rhdr *h, uint8_t *buf, size_t size)
{
	size_t e = RH_FIXED_LEN + h->repeaters + (h->ch3 ? 1 : 0);
	size_t n = e + (h->ext_len ? 1 + h->ext_len : 0);

	if (h->repeaters == 0 || h->repeaters > ZWAVE_NWK_MAX_REPEATERS) {
		return -EINVAL;
	}
	if (size < n) {
		return -ENOMEM;
	}

	buf[0] = (h->ext_len ? RH0_EXT : 0) | (h->r_err ? RH0_R_ERR : 0) |
		 (h->r_ack ? RH0_R_ACK : 0) | (h->reply ? RH0_DIRECTION : 0);
	if (h->r_err) {
		buf[0] |= FIELD_PREP(RH0_FAILED_HOP, h->failed_hop);
	} else if (h->speed_modified && !h->ch3) {
		buf[0] |= RH0_SPEED_MODIFIED;
	}
	buf[1] = FIELD_PREP(RH1_REPEATERS, h->repeaters) | FIELD_PREP(RH1_HOPS, h->hops);
	memcpy(&buf[RH_FIXED_LEN], h->repeater, h->repeaters);
	if (h->ch3) {
		buf[e - 1] = h->dst_wake_up;
	}
	if (h->ext_len) {
		buf[e] = FIELD_PREP(EXT_LEN, h->ext_len) | FIELD_PREP(EXT_TYPE, h->ext_type);
		memcpy(&buf[e + 1], h->ext_body, h->ext_len);
	}

	return n;
}

int zwave_nwk_nif_encode(const struct zwave_nwk_node_info *info, bool ch3, uint8_t *buf,
			 size_t size)
{
	bool controller = info->basic != ZWAVE_NWK_BASIC_END_NODE;
	size_t n = DL_PARAM + NIF_HDR_LEN + controller + info->cmd_classes_len;
	uint8_t *p = &buf[DL_PARAM + NIF_CAPABILITY_LEN];

	if (size < n || info->cmd_classes_len > ZWAVE_NWK_MAX_NIF_CCS) {
		return -ENOMEM;
	}

	buf[0] = ZWAVE_CC_PROTOCOL;
	buf[1] = ZWAVE_CMD_NODE_INFO;
	/* Every data rate of the channel configuration is supported; only an always listening node
	 * repeats. */
	buf[2] = (zwave_nwk_always_on(info) ? NIF0_LISTENING | NIF0_ROUTING : 0) |
		 (ch3 ? 0 : NIF0_SPEED_9K6 | NIF0_SPEED_40K) |
		 FIELD_PREP(NIF0_PROTOCOL_VERSION, NIF_PROTOCOL_VERSION);
	buf[3] = NIF1_OPTIONAL | NIF1_BEAM | NIF1_SPECIFIC_DEVICE |
		 (controller ? NIF1_CONTROLLER : NIF1_ROUTING_END_NODE);
	if (info->fl_interval_ms == ZWAVE_MAC_FL_1000MS) {
		buf[3] |= NIF1_SENSOR_1000MS;
	} else if (info->fl_interval_ms == ZWAVE_MAC_FL_250MS) {
		buf[3] |= NIF1_SENSOR_250MS;
	}
	buf[4] = NIF2_SPEED_100K;
	if (controller) {
		*p++ = info->basic;
	}
	*p++ = info->generic;
	*p++ = info->specific;
	memcpy(p, info->cmd_classes, info->cmd_classes_len);

	return n;
}

int zwave_nwk_lr_nif_encode(const struct zwave_nwk_node_info *info, enum zwave_lr_cmd cmd,
			    uint8_t *buf, size_t size)
{
	const bool smart_start =
		cmd == ZWAVE_LR_CMD_SMART_START_PRIME || cmd == ZWAVE_LR_CMD_SMART_START_INCLUDE;
	uint8_t *p = buf;

	/* The list has its length before it. */
	if (size < DL_PARAM + NIF_HDR_LEN + 1 + info->cmd_classes_len ||
	    info->cmd_classes_len > ZWAVE_NWK_MAX_NIF_CCS) {
		return -ENOMEM;
	}

	*p++ = ZWAVE_CC_LONG_RANGE;
	*p++ = cmd;
	*p++ = zwave_nwk_always_on(info) ? NIF0_LISTENING : 0;
	*p++ = (info->fl_interval_ms == ZWAVE_MAC_FL_1000MS ? NIF1_SENSOR_1000MS : 0) |
	       (smart_start ? NIF1_BEAM : 0) |
	       (info->basic != ZWAVE_NWK_BASIC_END_NODE ? NIF1_CONTROLLER : 0);
	/* Not in Tables 6.10 and 6.11, but in what they refer to, and Silicon Labs' nodes send it.
	 */
	*p++ = LR_NIF2_SPEED_100K;
	*p++ = info->generic;
	*p++ = info->specific;
	*p++ = info->cmd_classes_len;
	memcpy(p, info->cmd_classes, info->cmd_classes_len);

	return p + info->cmd_classes_len - buf;
}

int zwave_nwk_nif_decode(const uint8_t *p, uint8_t len, struct zwave_ctl_nif *nif)
{
	const uint8_t *end = &p[len];
	size_t classes;

	memset(nif, 0, sizeof(*nif));
	if (len < DL_PARAM + NIF_CAPABILITY_LEN) {
		return -EBADMSG;
	}
	p += DL_PARAM;
	memcpy(nif->node.capability, p, NIF_CAPABILITY_LEN);
	p += NIF_CAPABILITY_LEN;
	classes = 1 + ((nif->node.capability[1] & NIF1_CONTROLLER) != 0) +
		  ((nif->node.capability[1] & NIF1_SPECIFIC_DEVICE) != 0);
	if (end - p < classes) {
		return -EBADMSG;
	}
	if (nif->node.capability[1] & NIF1_CONTROLLER) {
		nif->node.basic = *p++;
	}
	nif->node.generic = *p++;
	if (nif->node.capability[1] & NIF1_SPECIFIC_DEVICE) {
		nif->node.specific = *p++;
	}
	nif->cmd_classes = p;
	nif->cmd_classes_len = end - p;

	return 0;
}

int zwave_nwk_lr_nif_decode(const uint8_t *p, uint8_t len, struct zwave_ctl_nif *nif)
{
	const uint8_t classes_at = DL_PARAM + NIF_HDR_LEN + 1;

	memset(nif, 0, sizeof(*nif));
	/* The list has its length before it. */
	if (len < classes_at || p[classes_at - 1] > len - classes_at) {
		return -EBADMSG;
	}
	memcpy(nif->node.capability, &p[DL_PARAM], NIF_CAPABILITY_LEN);
	nif->node.basic = ZWAVE_NWK_BASIC_END_NODE;
	nif->node.generic = p[DL_PARAM + NIF_CAPABILITY_LEN];
	nif->node.specific = p[DL_PARAM + NIF_CAPABILITY_LEN + 1];
	nif->cmd_classes = &p[classes_at];
	nif->cmd_classes_len = p[classes_at - 1];

	return 0;
}

bool zwave_ctl_node_listening(const struct zwave_ctl_node *node)
{
	return (node->capability[0] & NIF0_LISTENING) != 0;
}

uint16_t zwave_ctl_node_fl_interval_ms(const struct zwave_ctl_node *node)
{
	if (node->capability[1] & NIF1_SENSOR_1000MS) {
		return ZWAVE_MAC_FL_1000MS;
	}

	return (node->capability[1] & NIF1_SENSOR_250MS) != 0 ? ZWAVE_MAC_FL_250MS : 0;
}

bool zwave_ctl_node_beams(const struct zwave_ctl_node *node)
{
	return (node->capability[1] & NIF1_BEAM) != 0;
}

bool zwave_ctl_node_repeats(const struct zwave_ctl_node *node)
{
	return (node->capability[0] & NIF0_LISTENING) != 0 &&
	       (node->capability[0] & NIF0_ROUTING) != 0;
}

int zwave_nwk_ehdr_decode(const uint8_t *p, uint8_t len, struct zwave_nwk_ehdr *h)
{
	uint8_t flags;

	if (len < ZWAVE_NWK_EHDR_LEN || FIELD_GET(EH0_VERSION, p[0]) != EH_VERSION) {
		return -EBADMSG;
	}
	flags = FIELD_GET(EH1_FLAGS, p[1]);
	h->cmd = FIELD_GET(EH0_CMD, p[0]);
	h->result = h->cmd == ZWAVE_NWK_EXPLORE_RESULT;
	h->interval_ms = p[EH_INTERVAL];
	h->ttl = FIELD_GET(EH3_TTL, p[EH_TTL]);
	h->repeaters = FIELD_GET(EH3_REPEATERS, p[EH_TTL]);
	memcpy(h->repeater, &p[EH_REPEATER], sizeof(h->repeater));
	if (h->repeaters > ZWAVE_NWK_MAX_REPEATERS || flags != (h->result ? EH1_FLAGS : 0)) {
		return -EBADMSG;
	}

	switch (h->cmd) {
	case ZWAVE_NWK_EXPLORE_NORMAL:
		return 0;
	case ZWAVE_NWK_EXPLORE_INCLUSION:
		return len >= ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_EHDR_HOME_LEN ? 0 : -EBADMSG;
	case ZWAVE_NWK_EXPLORE_RESULT:
		return len >= ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_RESULT_LEN &&
				       (p[ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_RESULT_COUNT] &
					EH3_REPEATERS) <= ZWAVE_NWK_MAX_REPEATERS
			       ? 0
			       : -EBADMSG;
	default:
		return -EBADMSG;
	}
}

void zwave_nwk_ehdr_encode(const struct zwave_nwk_ehdr *h, uint8_t buf[ZWAVE_NWK_EHDR_LEN])
{
	buf[0] = FIELD_PREP(EH0_VERSION, EH_VERSION) | FIELD_PREP(EH0_CMD, h->cmd);
	buf[1] = h->result ? EH1_FLAGS : 0;
	buf[EH_INTERVAL] = h->interval_ms;
	buf[EH_TTL] = FIELD_PREP(EH3_TTL, h->ttl) | FIELD_PREP(EH3_REPEATERS, h->repeaters);
	memcpy(&buf[EH_REPEATER], h->repeater, sizeof(h->repeater));
}

uint8_t zwave_nwk_transmitter(const struct zwave_mac_frame *f)
{
	struct zwave_nwk_rhdr r;
	struct zwave_nwk_ehdr e;
	uint8_t passed;

	if (f->routed && zwave_nwk_rhdr_decode(f->payload, f->payload_len, f->ch3, &r) >= 0) {
		if (!r.reply) {
			return r.hops == 0 || r.hops > r.repeaters ? f->src
								   : r.repeater[r.hops - 1];
		}
		/* Hops counts down in a reply, and wraps when it is back at the source. */
		passed = r.hops == ZWAVE_NWK_HOPS_AT_SOURCE ? 0 : r.hops + 1;
		return passed >= r.repeaters ? f->src : r.repeater[passed];
	}
	if (f->header_type == ZWAVE_MAC_HDR_EXPLORE &&
	    zwave_nwk_ehdr_decode(f->payload, f->payload_len, &e) == 0) {
		if (!e.result) {
			return e.repeaters == 0 ? f->src : e.repeater[e.repeaters - 1];
		}
		passed = f->payload[ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_RESULT_COUNT] & RESULT_REPEATERS;
		return e.repeaters >= MIN(passed, ZWAVE_NWK_MAX_REPEATERS)
			       ? f->src
			       : e.repeater[e.repeaters];
	}

	return f->src;
}
