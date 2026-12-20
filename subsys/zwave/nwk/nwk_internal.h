/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Definitions shared by the Z-Wave network layer sources and its tests.
 */

#ifndef ZEPHYR_SUBSYS_ZWAVE_NWK_NWK_INTERNAL_H_
#define ZEPHYR_SUBSYS_ZWAVE_NWK_NWK_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/zwave/nwk.h>

/** No Operation Command Class (5006 Table 4.22). */
#define ZWAVE_CC_NO_OPERATION 0x00
/** Z-Wave Protocol Command Class (5006 Table 4.22). */
#define ZWAVE_CC_PROTOCOL     0x01
/** Command Classes below this one belong to the network layer (5006 clause 4.3). */
#define ZWAVE_CC_FIRST_APP    0x20

/** Z-Wave Protocol Command Class commands (5006 Table 4.24). */
enum zwave_protocol_cmd {
	/** Node Information Frame. */
	ZWAVE_CMD_NODE_INFO = 0x01,
	/** Request Node Information Frame. */
	ZWAVE_CMD_REQUEST_NODE_INFO = 0x02,
	/** Assign IDs. */
	ZWAVE_CMD_ASSIGN_ID = 0x03,
	/** Find Nodes in Range. */
	ZWAVE_CMD_FIND_NODES_IN_RANGE = 0x04,
	/** Get Nodes in Range. */
	ZWAVE_CMD_GET_NODES_IN_RANGE = 0x05,
	/** Range Info. */
	ZWAVE_CMD_NODE_RANGE_INFO = 0x06,
	/** Command Complete. */
	ZWAVE_CMD_COMMAND_COMPLETE = 0x07,
	/** Transfer Presentation. */
	ZWAVE_CMD_TRANSFER_PRESENTATION = 0x08,
	/** Assign Return Route. */
	ZWAVE_CMD_ASSIGN_RETURN_ROUTE = 0x0C,
	/** Lost. */
	ZWAVE_CMD_LOST = 0x16,
	/** Accept Lost. */
	ZWAVE_CMD_ACCEPT_LOST = 0x17,
	/** NOP Power. */
	ZWAVE_CMD_NOP_POWER = 0x18,
	/** Set NWI Mode. */
	ZWAVE_CMD_SET_NWI_MODE = 0x22,
	/** Exclude Request. */
	ZWAVE_CMD_EXCLUDE_REQUEST = 0x23,
	/** SmartStart Included Node Information (5006 clause 4.3.2.33). */
	ZWAVE_CMD_INCLUDED_NODE_INFO = 0x26,
	/** SmartStart Prime (5006 clause 4.3.2.34). */
	ZWAVE_CMD_SMART_START_PRIME = 0x27,
	/** SmartStart Inclusion Request (5006 clause 4.3.2.35). */
	ZWAVE_CMD_SMART_START_INCLUDE = 0x28,
};

/** A routing header (5006 Table 4.5, channel configurations 1 and 2). */
struct zwave_nwk_rhdr {
	/** Routed Speed Modified (R-Err 0). */
	bool speed_modified;
	/** Failed Hop (R-Err 1). */
	uint8_t failed_hop;
	/** R-Err. */
	bool r_err;
	/** R-Ack. */
	bool r_ack;
	/** Direction: false outgoing, true reply. */
	bool reply;
	/** Number of repeaters, 1..4. */
	uint8_t repeaters;
	/** Hops: index of the next repeater, or 0x0F back at the source. */
	uint8_t hops;
	/** Repeater NodeIDs. */
	uint8_t repeater[ZWAVE_NWK_MAX_REPEATERS];
	/** Extended Header Type, when @ref ext_len is not 0. */
	uint8_t ext_type;
	/** Extended Header Body Length; 0 when there is no extended header. */
	uint8_t ext_len;
	/** Extended Header Body. */
	const uint8_t *ext_body;
};

/** Hops value of a reply that is back at the source (5006 clause 4.2.2.1.7). */
#define ZWAVE_NWK_HOPS_AT_SOURCE 0x0F

/**
 * @brief Decode a routing header at the start of a routed MPDU's payload.
 *
 * @param p The payload.
 * @param len Its length.
 * @param h Filled in; @c ext_body points into @p p.
 * @return Length of the header, or -EBADMSG.
 */
int zwave_nwk_rhdr_decode(const uint8_t *p, uint8_t len, struct zwave_nwk_rhdr *h);

/**
 * @brief Encode a routing header.
 *
 * @param h The header.
 * @param buf Output.
 * @param size Size of @p buf.
 * @return Its length, or -EINVAL for a bad repeater count, -ENOMEM if @p size is too small.
 */
int zwave_nwk_rhdr_encode(const struct zwave_nwk_rhdr *h, uint8_t *buf, size_t size);

/**
 * @brief Encode a Node Information Frame Command (5006 clause 4.3.2.1).
 *
 * @param info What the node advertises.
 * @param buf Output.
 * @param size Size of @p buf.
 * @return Its length, or -ENOMEM.
 */
int zwave_nwk_nif_encode(const struct zwave_nwk_node_info *info, uint8_t *buf, size_t size);

#endif /* ZEPHYR_SUBSYS_ZWAVE_NWK_NWK_INTERNAL_H_ */
