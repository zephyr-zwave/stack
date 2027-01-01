/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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
#include <zephyr/sys/util.h>
#include <zephyr/zwave/controller.h>
#include <zephyr/zwave/nwk.h>

#include "../mac/mac_internal.h"

/** No Operation Command Class (5006 Table 4.22). */
#define ZWAVE_CC_NO_OPERATION 0x00
/** Z-Wave Protocol Command Class (5006 Table 4.22). */
#define ZWAVE_CC_PROTOCOL     0x01
/** Z-Wave Long Range Command Class (5006 clause 6.3). */
#define ZWAVE_CC_LONG_RANGE   0x04
/** Command Classes below this one belong to the network layer (5006 clause 4.3). */
#define ZWAVE_CC_FIRST_APP    0x20

/** Lowest random HomeID (aNwkRandomHomeID, 5006 Table 4.74); the top two bits set. */
#define RANDOM_HOME_ID_BASE 0xC0000000U

/** Transfer Presentation Option: trying to exclude a node (5006 Table 4.39). */
#define TP_OPT_EXCLUDE BIT(1)
/** Transfer Presentation Option: trying to include a node. */
#define TP_OPT_INCLUDE BIT(2)

/** Offset of the Command Class in a DLPDU (5006 Figure 4.1). */
#define DL_CC    0
/** Offset of the Command. */
#define DL_CMD   1
/** Offset of the first payload byte. */
#define DL_PARAM 2

/** Transfer Presentation Option: Network Wide Inclusion, always set by a sender. */
#define TP_OPT_NWI BIT(0)

/** Length of an Assign IDs Command (5006 Table 4.31). */
#define ASSIGN_ID_LEN  7
/** Offset of the NodeID in Assign IDs. */
#define ASSIGN_ID_NODE 2
/** Offset of the HomeID in Assign IDs. */
#define ASSIGN_ID_HOME 3

/** Find Nodes in Range: Speed Present (5006 Table 4.32). */
#define FIND_SPEED_PRESENT BIT(7)
/** Find Nodes in Range: Bitmask Length. */
#define FIND_MASK_LEN      GENMASK(4, 0)
/** Find Nodes in Range: Data rate (5006 Table 4.34). */
#define FIND_DATA_RATE     GENMASK(2, 0)
/** Find Nodes in Range: bytes after the bitmask, Wake Up Time and Data rate. */
#define FIND_OPT_LEN       2
/** Wake Up Time of an AL node (5006 Table 4.33). */
#define WAKE_UP_NONE       0x00
/** Wake Up Time of a 1000 ms FL node. */
#define WAKE_UP_1000MS     0x01
/** Wake Up Time of a 250 ms FL node. */
#define WAKE_UP_250MS      0x02

/** Length of an Assign Return Route Command (5006 Table 4.44). */
#define ARR_LEN            9
/** Offset of the destination NodeID in Assign Return Route. */
#define ARR_DST            2
/** Offset of Route Number and Number of Hops. */
#define ARR_ROUTE          3
/** Assign Return Route: Route Number. */
#define ARR_ROUTE_NUMBER   GENMASK(6, 4)
/** Assign Return Route: Number of Hops. */
#define ARR_HOPS           GENMASK(3, 0)
/** Offset of Repeater 0. */
#define ARR_REPEATERS      4
/** Offset of the destination's speed and Wake Up Time. */
#define ARR_DST_INFO       8
/** Assign Return Route: destination speed, coded as @ref FIND_DATA_RATE. */
#define ARR_DST_SPEED      GENMASK(5, 3)
/** Assign Return Route: destination Wake Up; 1 is 250 ms and 2 is 1000 ms here. */
#define ARR_DST_WAKE_UP    GENMASK(2, 1)
/** @ref ARR_DST_WAKE_UP of a 250 ms FL node. */
#define ARR_WAKE_UP_250MS  1
/** @ref ARR_DST_WAKE_UP of a 1000 ms FL node. */
#define ARR_WAKE_UP_1000MS 2

/** Length of an Assign Return Route Priority Command (5006 clause 4.3.2.31.1). */
#define ARP_LEN   4
/** Offset of Route Number in Assign Return Route Priority. */
#define ARP_ROUTE 3

/** Length of a Set NWI Mode Command (5006 Table 4.66). */
#define NWI_LEN                 4
/** Offset of Mode in Set NWI Mode. */
#define NWI_MODE                2
/** Offset of Timeout in Set NWI Mode, in minutes. */
#define NWI_TIMEOUT             3
/** Set NWI Mode: disable. */
#define NWI_MODE_OFF            0x00
/** Set NWI Mode: enable. */
#define NWI_MODE_ON             0x01
/** nwkNWIModeDefaultTimeout, in minutes; Timeout 0 asks for it. */
#define NWI_DEFAULT_TIMEOUT_MIN 5

/** Data rate used before a node's own is known: R2, or the only one of channel configuration 3. */
static inline enum zwave_radio_rate zwave_nwk_default_rate(const struct zwave_nwk *nwk)
{
	return zwave_mac_ch3(&nwk->mac) ? ZWAVE_RADIO_RATE_R3 : ZWAVE_RADIO_RATE_R2;
}

/** Whether the node is on the channels of Long Range: in such a network, or asking to join one. */
static inline bool zwave_nwk_on_lr(const struct zwave_nwk *nwk)
{
	return IS_ENABLED(CONFIG_ZWAVE_NWK_LR) && zwave_mac_region_lr(nwk->mac.region);
}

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
	/** Transfer Node Information. */
	ZWAVE_CMD_TRANSFER_NODE_INFO = 0x09,
	/** Transfer Range Information. */
	ZWAVE_CMD_TRANSFER_RANGE_INFO = 0x0A,
	/** Transfer End. */
	ZWAVE_CMD_TRANSFER_END = 0x0B,
	/** Assign Return Route. */
	ZWAVE_CMD_ASSIGN_RETURN_ROUTE = 0x0C,
	/** New Node Registered. */
	ZWAVE_CMD_NEW_NODE_REGISTERED = 0x0D,
	/** New Range Registered. */
	ZWAVE_CMD_NEW_RANGE_REGISTERED = 0x0E,
	/** Transfer New Primary Controller Complete. */
	ZWAVE_CMD_TRANSFER_NEW_PRIMARY = 0x0F,
	/** Automatic Controller Update Start. */
	ZWAVE_CMD_UPDATE_START = 0x10,
	/** SUC Node ID. */
	ZWAVE_CMD_SUC_NODE_ID = 0x11,
	/** Set SUC. */
	ZWAVE_CMD_SET_SUC = 0x12,
	/** Set SUC ACK. */
	ZWAVE_CMD_SET_SUC_ACK = 0x13,
	/** Assign SUC Return Route. */
	ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE = 0x14,
	/** Static Route Request. */
	ZWAVE_CMD_STATIC_ROUTE_REQUEST = 0x15,
	/** Lost. */
	ZWAVE_CMD_LOST = 0x16,
	/** Accept Lost. */
	ZWAVE_CMD_ACCEPT_LOST = 0x17,
	/** NOP Power. */
	ZWAVE_CMD_NOP_POWER = 0x18,
	/** Reserve Node IDs. */
	ZWAVE_CMD_RESERVE_NODE_IDS = 0x19,
	/** Reserved IDs. */
	ZWAVE_CMD_RESERVED_IDS = 0x1A,
	/** Nodes Exist. */
	ZWAVE_CMD_NODES_EXIST = 0x1F,
	/** Nodes Exist Reply. */
	ZWAVE_CMD_NODES_EXIST_REPLY = 0x20,
	/** Set NWI Mode. */
	ZWAVE_CMD_SET_NWI_MODE = 0x22,
	/** Exclude Request. */
	ZWAVE_CMD_EXCLUDE_REQUEST = 0x23,
	/** Assign Return Route Priority. */
	ZWAVE_CMD_ASSIGN_RETURN_ROUTE_PRIORITY = 0x24,
	/** Assign SUC Return Route Priority. */
	ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE_PRIORITY = 0x25,
	/** SmartStart Included Node Information (5006 clause 4.3.2.33). */
	ZWAVE_CMD_INCLUDED_NODE_INFO = 0x26,
	/** SmartStart Prime (5006 clause 4.3.2.34). */
	ZWAVE_CMD_SMART_START_PRIME = 0x27,
	/** SmartStart Inclusion Request (5006 clause 4.3.2.35). */
	ZWAVE_CMD_SMART_START_INCLUDE = 0x28,
};

/** Destination Wake Up of an FL node: fragmented beam (5006 clause 4.2.2.1.12). */
#define ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED 0x02

/** A routing header (5006 Tables 4.5 and 4.6). */
struct zwave_nwk_rhdr {
	/** The header has the format of channel configuration 3. */
	bool ch3;
	/** Destination Wake Up, in channel configuration 3 only; 0 for an AL node. */
	uint8_t dst_wake_up;
	/** Routed Speed Modified (R-Err 0); not in channel configuration 3. */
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
 * @param ch3 Whether the MPDU has the format of channel configuration 3.
 * @param h Filled in; @c ext_body points into @p p.
 * @return Length of the header, or -EBADMSG.
 */
int zwave_nwk_rhdr_decode(const uint8_t *p, uint8_t len, bool ch3, struct zwave_nwk_rhdr *h);

/**
 * @brief Encode a routing header.
 *
 * @param h The header.
 * @param buf Output.
 * @param size Size of @p buf.
 * @return Its length, or -EINVAL for a bad repeater count, -ENOMEM if @p size is too small.
 */
int zwave_nwk_rhdr_encode(const struct zwave_nwk_rhdr *h, uint8_t *buf, size_t size);

/** General Explore Frame header length (5006 Table 4.14). */
#define ZWAVE_NWK_EHDR_LEN      8
/** Inclusion Request Explore Frame: the Network HomeID after the header (5006 Table 4.19). */
#define ZWAVE_NWK_EHDR_HOME_LEN 4
/** Search Result Explore Frame: what follows the header (5006 Table 4.21). */
#define ZWAVE_NWK_RESULT_LEN    7

/** Offsets in what follows the header of a Search Result. */
enum zwave_nwk_result_offset {
	/** NodeID that sent the Normal Explore Frame. */
	ZWAVE_NWK_RESULT_NODE,
	/** Frame Handle: the MAC sequence number of that frame. */
	ZWAVE_NWK_RESULT_HANDLE,
	/** TTL Result and Repeater Count Result. */
	ZWAVE_NWK_RESULT_COUNT,
	/** Repeater 0 Result. */
	ZWAVE_NWK_RESULT_REPEATERS,
};

/** Explore Frame commands (5006 Table 4.15). */
enum zwave_nwk_explore_cmd {
	/** Normal Explore Frame. */
	ZWAVE_NWK_EXPLORE_NORMAL = 0x00,
	/** Inclusion Request Explore Frame. */
	ZWAVE_NWK_EXPLORE_INCLUSION = 0x01,
	/** Search Result Explore Frame. */
	ZWAVE_NWK_EXPLORE_RESULT = 0x02,
};

/** TTL of a new Explore Frame (5006 clause 4.2.3.1.7). */
#define ZWAVE_NWK_EXPLORE_TTL 4

/** General Explore Frame header (5006 Table 4.14). */
struct zwave_nwk_ehdr {
	/** Command. */
	enum zwave_nwk_explore_cmd cmd;
	/** Direction, Source Routed and Stop, which only a Search Result sets, and it sets all. */
	bool result;
	/** Session Tx Random Interval, in ms. */
	uint8_t interval_ms;
	/** TTL. */
	uint8_t ttl;
	/** Repeater Count: the repeaters passed, or in a Search Result those still to pass. */
	uint8_t repeaters;
	/** Repeater NodeIDs. */
	uint8_t repeater[ZWAVE_NWK_MAX_REPEATERS];
};

/**
 * @brief Decode the header at the start of an Explore MPDU's payload.
 *
 * @param p The payload.
 * @param len Its length.
 * @param h Filled in.
 * @retval 0 Done; what must follow the header of its Command is there as well.
 * @retval -EBADMSG Too short, an unknown Version or Command, flags that do not fit the Command, or
 *		    too many repeaters.
 */
int zwave_nwk_ehdr_decode(const uint8_t *p, uint8_t len, struct zwave_nwk_ehdr *h);

/**
 * @brief Encode an Explore Frame header.
 *
 * @param h The header.
 * @param buf Output.
 */
void zwave_nwk_ehdr_encode(const struct zwave_nwk_ehdr *h, uint8_t buf[ZWAVE_NWK_EHDR_LEN]);

/**
 * @brief Encode a Node Information Frame Command (5006 clause 4.3.2.1).
 *
 * @param info What the node advertises.
 * @param ch3 Whether the frequency plan has channel configuration 3: 100 kbit/s only.
 * @param buf Output.
 * @param size Size of @p buf.
 * @return Its length, or -ENOMEM.
 */
int zwave_nwk_nif_encode(const struct zwave_nwk_node_info *info, bool ch3, uint8_t *buf,
			 size_t size);

/** Z-Wave Long Range Command Class commands (5006 clause 6.3.1). */
enum zwave_lr_cmd {
	/** Node Information Frame. */
	ZWAVE_LR_CMD_NO_OPERATION = 0x00,
	/** Node Information Frame. */
	ZWAVE_LR_CMD_NODE_INFO = 0x01,
	/** Request Node Information Frame. */
	ZWAVE_LR_CMD_REQUEST_NODE_INFO = 0x02,
	/** Assign IDs. */
	ZWAVE_LR_CMD_ASSIGN_ID = 0x03,
	/** Exclude Request. */
	ZWAVE_LR_CMD_EXCLUDE_REQUEST = 0x23,
	/** SmartStart Included Node Information. */
	ZWAVE_LR_CMD_INCLUDED_NODE_INFO = 0x26,
	/** SmartStart Prime. */
	ZWAVE_LR_CMD_SMART_START_PRIME = 0x27,
	/** SmartStart Inclusion Request. */
	ZWAVE_LR_CMD_SMART_START_INCLUDE = 0x28,
	/** Exclude Request Confirmation. */
	ZWAVE_LR_CMD_EXCLUDE_CONFIRM = 0x29,
	/** Non Secure Inclusion Step Complete. */
	ZWAVE_LR_CMD_INCLUSION_STEP_COMPLETE = 0x2A,
};

/**
 * @brief Encode what a node advertises, for Long Range.
 *
 * @param info What the node advertises.
 * @param cmd Node Information Frame, Exclude Request, SmartStart Prime or Inclusion Request (5006
 *	      clauses 6.3.1.2, 6.3.1.5, 6.3.1.7 and 6.3.1.8).
 * @param buf Output.
 * @param size Size of @p buf.
 * @return Its length, or -ENOMEM.
 */
int zwave_nwk_lr_nif_encode(const struct zwave_nwk_node_info *info, enum zwave_lr_cmd cmd,
			    uint8_t *buf, size_t size);

/**
 * @brief Decode a Node Information Frame Command.
 *
 * @param p The DLPDU, from its Command Class.
 * @param len Its length.
 * @param nif Filled in; @c cmd_classes points into @p p.
 * @retval 0 Done.
 * @retval -EBADMSG Too short.
 */
int zwave_nwk_nif_decode(const uint8_t *p, uint8_t len, struct zwave_ctl_nif *nif);

/** The same for what @ref zwave_nwk_lr_nif_encode encodes. */
int zwave_nwk_lr_nif_decode(const uint8_t *p, uint8_t len, struct zwave_ctl_nif *nif);

/** Offset of the HomeID in Assign IDs and Exclude Request Confirmation of Long Range. */
#define LR_IDS_HOME (DL_PARAM + sizeof(uint16_t))
/** Length of those (5006 clauses 6.3.1.4 and 6.3.1.9). */
#define LR_IDS_LEN  (LR_IDS_HOME + sizeof(uint32_t))

/** A random HomeID (aNwkRandomHomeID, 5006 Table 4.74). */
uint32_t zwave_nwk_random_home_id(void);

/**
 * @brief Send a direct-range frame.
 *
 * @param nwk The network layer.
 * @param home_id HomeID to send on, or 0 for this node's.
 * @param ack_home_id Another HomeID the MAC ACK may come on, or 0.
 * @param dst Destination NodeID.
 * @param data Payload.
 * @param len Its length.
 * @param ack Whether to ask for a MAC ACK; ignored for broadcast.
 * @param rate Data rate.
 * @param wake_up_ms Wake Up Interval of an FL destination to wake with a beam, or 0.
 * @return The result of @ref zwave_mac_send.
 */
int zwave_nwk_send_direct(struct zwave_nwk *nwk, uint32_t home_id, uint32_t ack_home_id,
			  uint16_t dst, const uint8_t *data, uint8_t len, bool ack,
			  enum zwave_radio_rate rate, uint16_t wake_up_ms);

/**
 * @brief Send a DLPDU over a route, once.
 *
 * @param nwk The network layer.
 * @param home_id HomeID to send on, or 0 for this node's; a joining node answers on this node's.
 * @param dst Destination NodeID.
 * @param route The route; not direct.
 * @param data The DLPDU.
 * @param len Its length.
 * @retval 0 Delivered.
 * @retval -ETIMEDOUT Not delivered.
 * @return Another error of @ref zwave_mac_send.
 */
int zwave_nwk_send_via(struct zwave_nwk *nwk, uint32_t home_id, uint8_t dst,
		       const struct zwave_nwk_route *route, const uint8_t *data, uint8_t len);

/**
 * @brief Send a frame to HomeID 0 and NodeID 0, where a controller that just left listens (5006
 *	  clause 4.5.5.1).
 *
 * @param nwk The network layer.
 * @param data The DLPDU.
 * @param len Its length.
 * @param rate Data rate.
 * @return The result of @ref zwave_mac_send.
 */
int zwave_nwk_send_no_home(struct zwave_nwk *nwk, const uint8_t *data, uint8_t len,
			   enum zwave_radio_rate rate);

/** Send the Node Information Frame Command to @p dst in direct range (5006 clause 4.3.2.1). */
int zwave_nwk_send_nif(struct zwave_nwk *nwk, uint8_t dst, enum zwave_radio_rate rate);

/** Whether Network Layer Security covers a network command (5046 clause 4.2.7.5). */
bool zwave_nwk_nls_covered(uint8_t cmd);

/** Tell the application of a NOP or a Request Node Information for this node. */
static inline void zwave_nwk_heard(struct zwave_nwk *nwk)
{
	if (nwk->cb->heard != NULL) {
		nwk->cb->heard(nwk);
	}
}

/** Tell the network to turn NWI mode on for @p minutes, or off with 0 (5006 clause 4.3.2.29). */
int zwave_nwk_send_nwi_mode(struct zwave_nwk *nwk, uint8_t minutes);

/** Send a Command Complete Command with the next sequence number (5006 clause 4.3.2.7). */
void zwave_nwk_send_complete(struct zwave_nwk *nwk, uint8_t dst);

/** Take a new HomeID and NodeID. */
void zwave_nwk_set_address(struct zwave_nwk *nwk, uint32_t home_id, uint16_t node_id);

/** Leave the network: NodeID 0, a random HomeID, no routes (5006 clause 4.5.5.1). */
void zwave_nwk_leave(struct zwave_nwk *nwk);

/** Leave learn mode and report @p event, if not negative; a node that took Assign IDs is included.
 */
void zwave_nwk_learn_end(struct zwave_nwk *nwk, int event);

/** Answer a network command: S2 encrypted if it came so (5046 clause 4.2.7), else in the clear. */
int zwave_nwk_reply(struct zwave_nwk *nwk, uint16_t dst, const uint8_t *data, uint8_t len);

/**
 * @brief Handle a command of Long Range for a controller.
 *
 * @param ctl The controller.
 * @param f The MPDU it came in; for the sender and the addressing.
 * @param p The command, from its Command Class.
 * @param len Its length.
 */
void zwave_ctl_lr_rx(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		     uint8_t len);

/** Whether the node can ask for a Long Range network too. */
bool zwave_nwk_lr_able(const struct zwave_nwk *nwk);

/** Go to the channels of Long Range or of classic Z-Wave, if not there already. */
void zwave_nwk_use_lr(struct zwave_nwk *nwk, bool lr);

/**
 * @brief Broadcast a SmartStart Prime or Inclusion Request in Long Range (5006 clauses 6.3.1.7 and
 *	  6.3.1.8); @ref zwave_nwk_use_lr first.
 *
 * @param nwk The network layer.
 * @param include Whether it is the Inclusion Request.
 * @return The result of @ref zwave_mac_send.
 */
int zwave_nwk_lr_smart_start(struct zwave_nwk *nwk, bool include);

/** Tell a controller that this node is in a Long Range network already (5006 clause 6.3.1.6). */
int zwave_nwk_lr_included_info(struct zwave_nwk *nwk);

/** Ask to be excluded from a Long Range network (5006 clause 6.3.1.5). */
int zwave_nwk_lr_exclude_request(struct zwave_nwk *nwk);

/**
 * @brief Whether a frame that is not on this node's HomeID confirms its exclusion (5006 clause
 *	  6.5.5.2).
 */
bool zwave_nwk_lr_is_exclusion(const struct zwave_nwk *nwk, const struct zwave_mac_frame *f);

/**
 * @brief Handle a command for the network layer that came in Long Range.
 *
 * @param nwk The network layer.
 * @param f The MPDU it came in; for the sender and the addressing.
 * @param p The command, from its Command Class.
 * @param len Its length.
 */
void zwave_nwk_lr_rx(struct zwave_nwk *nwk, const struct zwave_mac_frame *f, const uint8_t *p,
		     uint8_t len);

/**
 * @brief Remember the route that last worked to @p dst (5006 clause 4.5.1.3), or forget it.
 *
 * @param nwk The network layer.
 * @param dst NodeID.
 * @param route The route, or NULL if direct range works or the route does not.
 */
void zwave_nwk_set_last_route(struct zwave_nwk *nwk, uint8_t dst,
			      const struct zwave_nwk_route *route);

/** @ref zwave_nwk_learn_mode, for a controller too, which gets @ref zwave_ctl_learned. */
int zwave_nwk_learn(struct zwave_nwk *nwk, bool on);

/**
 * @brief Hear every HomeID in learn mode, except a SmartStart one, to repeat for others in NWI
 *	  mode and when a controller wants to; call after any of that changed.
 */
void zwave_nwk_update_promiscuous(struct zwave_nwk *nwk);

/** Whether a node can wake FL nodes with a beam (5006 clause 4.3.2.1). */
bool zwave_ctl_node_beams(const struct zwave_ctl_node *node);

/** Whether a node repeats routed frames: listening and routing (5006 Table 4.25). */
bool zwave_ctl_node_repeats(const struct zwave_ctl_node *node);

/** Whether a controller adds or removes nodes or waits for SmartStart ones, on any HomeID. */
bool zwave_ctl_hears_all(const struct zwave_ctl *ctl);

/** Tell a controller how its learn mode ended. */
void zwave_ctl_learned(struct zwave_ctl *ctl, enum zwave_nwk_event event);

/**
 * @brief Whether a controller takes a frame from outside its network: a Node Information Frame,
 *	  while it adds or removes nodes.
 *
 * @param ctl The controller.
 * @param f The frame.
 */
bool zwave_ctl_wants(struct zwave_ctl *ctl, const struct zwave_mac_frame *f);

/**
 * @brief Give a controller a Z-Wave Protocol command, in the network layer's thread.
 *
 * @param ctl The controller.
 * @param f The MPDU it came in.
 * @param p The DLPDU.
 * @param len Its length, at least 2.
 */
void zwave_ctl_rx(struct zwave_ctl *ctl, const struct zwave_mac_frame *f, const uint8_t *p,
		  uint8_t len);

#endif /* ZEPHYR_SUBSYS_ZWAVE_NWK_NWK_INTERNAL_H_ */
