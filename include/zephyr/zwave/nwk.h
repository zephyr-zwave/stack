/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave network layer, end node role; zephyr/zwave/controller.h adds the controller's.
 *
 * The classic Z-Wave network layer of the Z-Wave and Z-Wave Long Range Network Layer
 * Specification (5006), chapter 4, for an always listening (AL) or frequently listening (FL)
 * end node: classic and network wide inclusion and exclusion in learn mode, neighbour discovery,
 * Node Information, return routes, repeating Routed and Explore NPDUs (AL only) and sending
 * application frames directly, over return routes or in an Explore Frame that finds a new route.
 *
 * With CONFIG_ZWAVE_NWK_LR an end node can join a Z-Wave Long Range network instead (chapter 6):
 * by SmartStart only, with a NodeID from @ref ZWAVE_NODE_ID_LR_MIN and in direct range of the
 * controller, the only node it talks to. The rest of the interface is the same.
 */

#ifndef ZEPHYR_INCLUDE_ZWAVE_NWK_H_
#define ZEPHYR_INCLUDE_ZWAVE_NWK_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/zwave/mac.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Z-Wave network layer
 * @defgroup zwave_nwk Z-Wave NWK
 * @ingroup connectivity
 * @{
 */

/** Version of this protocol stack, advertised as Z-Wave Protocol Version. */
#define ZWAVE_PROTOCOL_VERSION     0
/** Sub version of this protocol stack. */
#define ZWAVE_PROTOCOL_SUB_VERSION 1

/** Bytes of a NodeID bitmask covering NodeIDs 1..232 (5006 Table 4.32). */
#define ZWAVE_NWK_NODE_MASK_SIZE 29

/** Most repeaters in a route (5006 clause 4.2.2.1.6). */
#define ZWAVE_NWK_MAX_REPEATERS 4

/** Longest Command Class list in a Node Information Frame (5006 clause 4.3.2.1.1). */
#define ZWAVE_NWK_MAX_NIF_CCS 35

/** An end node, which has no Basic Device Type. */
#define ZWAVE_NWK_BASIC_END_NODE            0x00
/** Basic Device Type of a portable controller. */
#define ZWAVE_NWK_BASIC_PORTABLE_CONTROLLER 0x01
/** Basic Device Type of a static controller. */
#define ZWAVE_NWK_BASIC_STATIC_CONTROLLER   0x02

/** What this node advertises in its Node Information Frame (5006 clause 4.3.2.1). */
struct zwave_nwk_node_info {
	/**
	 * Basic Device Type of a controller (5006 clause 4.3.2.1.2), or
	 * @ref ZWAVE_NWK_BASIC_END_NODE.
	 */
	uint8_t basic;
	/** Generic Device Class. */
	uint8_t generic;
	/** Specific Device Class. */
	uint8_t specific;
	/** Non-secure Command Classes, 0x21 and up, one or two bytes each. */
	const uint8_t *cmd_classes;
	/** Length of @ref cmd_classes, at most @ref ZWAVE_NWK_MAX_NIF_CCS. */
	uint8_t cmd_classes_len;
	/**
	 * Wake Up Interval of an FL node, @ref ZWAVE_MAC_FL_250MS or @ref ZWAVE_MAC_FL_1000MS;
	 * 0 for an AL node.
	 */
	uint16_t fl_interval_ms;
	/**
	 * Whether it sleeps with its radio off, which no beam wakes: a Reporting Sleeping End
	 * Node (5046 clause 8.4.7). @ref fl_interval_ms is then 0.
	 */
	bool sleeping;
};

/** Network events. */
enum zwave_nwk_event {
	/** Inclusion completed: the node has its HomeID and NodeID. */
	ZWAVE_NWK_EVT_INCLUDED,
	/** Exclusion completed: the node has NodeID 0 and a random HomeID. */
	ZWAVE_NWK_EVT_EXCLUDED,
	/** Learn mode ended without inclusion or exclusion. */
	ZWAVE_NWK_EVT_LEARN_TIMEOUT,
	/** A controller assigned a return route; see @ref zwave_nwk_get_routes. */
	ZWAVE_NWK_EVT_ROUTES_CHANGED,
};

/** An application frame received (NLDE data indication). */
struct zwave_nwk_rx {
	/** Source NodeID. */
	uint16_t src;
	/** Whether it was broadcast or multicast rather than singlecast. */
	bool group;
	/** Whether it was multicast. */
	bool multicast;
	/** Whether it came in an Explore Frame. */
	bool explore;
	/** Whether it was sent at low power. */
	bool low_power;
	/** The DLPDU: Command Class, Command and payload. */
	const uint8_t *data;
	/** Length of @ref data. */
	uint8_t len;
	/** Signal strength of the last hop, in dBm. */
	int8_t rssi_dbm;
};

/** @cond INTERNAL_HIDDEN */
/** A received frame queued for the network layer's thread. */
struct zwave_nwk_rx_item {
	struct zwave_mac_frame f;
	bool secure;
	uint8_t payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
};
/** @endcond */

struct zwave_nwk;
struct zwave_ctl;

/** @cond INTERNAL_HIDDEN */
/** Explore Frames remembered to tell a copy from a new one. */
#define ZWAVE_NWK_EXPLORE_SEEN 4

/** An Explore Frame seen before. */
struct zwave_nwk_explore_id {
	uint32_t home_id;
	uint8_t src;
	uint8_t seq;
	int64_t time;
};

/** An Explore Frame that waits to be repeated. */
struct zwave_nwk_explore_repeat {
	struct zwave_nwk *nwk;
	struct k_work_delayable work;
	struct zwave_nwk_rx_item item;
};
/** @endcond */

/** Callbacks into the application, called in the network layer's thread. */
struct zwave_nwk_cb {
	/** An application frame (Command Class 0x20 and up) arrived. */
	void (*rx)(struct zwave_nwk *nwk, const struct zwave_nwk_rx *rx);
	/** A network event happened; HomeID and NodeID are already updated. */
	void (*event)(struct zwave_nwk *nwk, enum zwave_nwk_event event);
	/**
	 * Send a network command S2 encrypted at the highest granted class: the answer to one
	 * that came that way (Network Layer Security, 5046 clause 4.2.7), or on a controller any
	 * that it covers to a node with @ref zwave_ctl_nls. It must not wait for something that
	 * comes in this thread or through zwave_nwk_send(). Optional.
	 */
	int (*secure_send)(struct zwave_nwk *nwk, uint16_t dst, const uint8_t *data, uint8_t len);
	/**
	 * A NOP or a Request Node Information for this node arrived, which the network layer
	 * answers itself: they keep a Wake Up period going (5046 clause 8.2.8.2). Optional.
	 */
	void (*heard)(struct zwave_nwk *nwk);
};

/** A controller assigned this return route; it may be direct range. */
#define ZWAVE_NWK_ROUTE_DEFINED  BIT(0)
/** The priority route: always tried first (5006 clause 4.5.1.2). */
#define ZWAVE_NWK_ROUTE_PRIORITY BIT(1)
/** The destination is the SUC (5006 clause 4.5.9.5). */
#define ZWAVE_NWK_ROUTE_SUC      BIT(2)
/** Mask of the data rate to use, an @ref zwave_radio_rate plus 1, or 0 for what is known. */
#define ZWAVE_NWK_ROUTE_RATE     GENMASK(5, 4)

/** A return route (5006 clause 4.3.2.12). */
struct zwave_nwk_route {
	/** Number of repeaters; 0 means direct range. */
	uint8_t hops;
	/** Repeater NodeIDs. */
	uint8_t repeaters[ZWAVE_NWK_MAX_REPEATERS];
	/** ZWAVE_NWK_ROUTE_* flags; all but the data rate are for return routes. */
	uint8_t flags;
	/**
	 * Wake Up Interval of an FL destination, @ref ZWAVE_MAC_FL_250MS or
	 * @ref ZWAVE_MAC_FL_1000MS, or 0. Of the destination, so the same in all its routes.
	 */
	uint16_t wake_up_ms;
};

/**
 * @brief The route that last worked towards a node.
 *
 * @param nwk The network layer.
 * @param dst NodeID.
 * @param route Filled in; 0 hops for direct range.
 * @return Whether there is one.
 */
bool zwave_nwk_last_route(struct zwave_nwk *nwk, uint16_t dst, struct zwave_nwk_route *route);

/** How a frame was sent, last. */
enum zwave_nwk_scheme {
	/** Not at all. */
	ZWAVE_NWK_SCHEME_NONE,
	/** Directly. */
	ZWAVE_NWK_SCHEME_DIRECT,
	/** Over the priority route. */
	ZWAVE_NWK_SCHEME_PRIORITY,
	/** Over the route that last worked. */
	ZWAVE_NWK_SCHEME_LAST,
	/** Over a calculated route, or a return route. */
	ZWAVE_NWK_SCHEME_CALCULATED,
	/** In an Explore Frame. */
	ZWAVE_NWK_SCHEME_EXPLORE,
};

/** What became of a frame that was sent. */
struct zwave_nwk_tx_report {
	/** How it was sent, last. */
	enum zwave_nwk_scheme scheme;
	/** The route it took, with its data rate; the one it found if it was an Explore Frame. */
	struct zwave_nwk_route route;
	/** Routes tried, direct range and Explore Frames included. */
	uint8_t attempts;
	/** Channels and power, and the ACK of the first repeater or of the destination. */
	struct zwave_mac_tx_info mac;
	/** Signal strength each repeater measured of the ACK, or @ref ZWAVE_MAC_DBM_UNKNOWN. */
	int8_t repeater_rssi_dbm[ZWAVE_NWK_MAX_REPEATERS];
	/** The last route failed after this node, or 0 if it did not or it is not known... */
	uint8_t failed_after;
	/** ...and before this one. */
	uint8_t failed_before;
};

/** A frame to send with @ref zwave_nwk_send_tx. */
struct zwave_nwk_tx {
	/**
	 * Destination NodeID, @ref ZWAVE_NODE_ID_BROADCAST or, on a controller with Long Range,
	 * @ref ZWAVE_NODE_ID_LR_BROADCAST. Ignored for multicast.
	 */
	uint16_t dst;
	/** Multicast: the destinations, @ref ZWAVE_NWK_NODE_MASK_SIZE bytes; otherwise NULL. */
	const uint8_t *mcast_mask;
	/** The DLPDU. */
	const uint8_t *data;
	/** Length of @ref data. */
	uint8_t len;
	/** Ask for an ACK. Without one the frame is sent directly, once. */
	bool ack;
	/** Try routes if direct range fails. */
	bool route;
	/** Try an Explore Frame if all else fails. */
	bool explore;
	/** Set by another thread to give up before the next attempt; may be NULL. */
	const atomic_t *cancel;
	/** Filled in at the end; may be NULL. */
	struct zwave_nwk_tx_report *report;
};

/** The return routes of a node, to keep across reboots. */
struct zwave_nwk_routes {
	/** Destination NodeID of each set of routes; 0 for none. */
	uint8_t dst[CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS];
	/** Routes to each destination, by Route Number. */
	struct zwave_nwk_route route[CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS]
				    [CONFIG_ZWAVE_NWK_RETURN_ROUTES];
};

/** Network layer state; owned by the caller, all fields private. */
struct zwave_nwk {
	/** @cond INTERNAL_HIDDEN */
	struct zwave_mac mac;
	const struct zwave_nwk_node_info *info;
	const struct zwave_nwk_cb *cb;
	struct zwave_ctl *ctl;
	uint32_t home_id;
	uint16_t node_id;
	bool keep_awake;
	bool learning;
	bool learn_included;
	bool learn_update;
	bool smart_start;
	uint8_t smart_start_step;
	bool smart_start_lr_asked;
	uint8_t smart_start_requests;
	uint32_t nwi_home_id;
	uint32_t auth_home_id;
	struct k_work_delayable smart_start_work;
	bool nls;
	bool rx_secure;
	struct k_work_delayable learn_timeout;
	struct k_work_delayable learn_wide_work;
	bool nwi;
	struct k_work_delayable nwi_timeout;
	struct zwave_nwk_explore_id explore_seen[ZWAVE_NWK_EXPLORE_SEEN];
	uint8_t explore_seen_next;
	struct zwave_nwk_explore_repeat explore_repeat[CONFIG_ZWAVE_NWK_EXPLORE_REPEATS];
	atomic_t explore_wanted;
	uint8_t explore_seq;
	struct zwave_nwk_route explore_route;
	struct zwave_nwk_route rx_route;
	uint8_t mac_seq;
	uint8_t complete_seq;
	uint8_t range_mask[ZWAVE_NWK_NODE_MASK_SIZE];
	uint8_t route_dst[CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS];
	struct zwave_nwk_route routes[CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS]
				     [CONFIG_ZWAVE_NWK_RETURN_ROUTES];
	uint8_t last_route_dst[CONFIG_ZWAVE_NWK_LAST_ROUTES];
	struct zwave_nwk_route last_route[CONFIG_ZWAVE_NWK_LAST_ROUTES];
	uint8_t last_route_next;
	bool last_route_locked;
	uint8_t max_calculated;
	uint8_t last_rate[ZWAVE_NODE_ID_MAX + 1];
	struct k_mutex lock;
	struct k_msgq rxq;
	struct zwave_nwk_rx_item rxq_buf[CONFIG_ZWAVE_NWK_RX_QUEUE_SIZE];
	struct k_work rx_work;
	struct k_sem routed_ack_sem;
	uint8_t routed_ack_from;
	atomic_t routed_ack_wanted;
	bool routed_error;
	uint8_t routed_failed_hop;
	uint8_t routed_channel;
	int8_t routed_rssi_dbm;
	int8_t routed_repeater_rssi_dbm[ZWAVE_NWK_MAX_REPEATERS];
	struct k_mutex routed_lock;
	struct k_mutex hop_lock;
	struct {
		uint32_t home_id;
		uint8_t src;
		uint8_t dst;
		uint8_t seq;
		uint8_t hops;
		bool reply;
	} hop;
	atomic_t hop_wanted;
	uint8_t routed_src;
	uint8_t routed_seq;
	bool routed_reply;
	int64_t routed_time;
	int64_t reply_until;
	/* From here on, zwave_nwk_init() keeps what is there. */
	struct k_work_q workq;
	bool workq_started;
	K_KERNEL_STACK_MEMBER(workq_stack, CONFIG_ZWAVE_NWK_THREAD_STACK_SIZE);
	/** @endcond */
};

/**
 * @brief Set up the network layer on a radio, receiver off.
 *
 * @param nwk State to initialize; zeroed before the first call, as a static one is. It has a
 *	      thread of its own, which later calls keep.
 * @param radio The radio.
 * @param info What to advertise; must stay valid.
 * @param cb Application callbacks; must stay valid.
 * @return 0, or an error of @ref zwave_mac_init.
 */
int zwave_nwk_init(struct zwave_nwk *nwk, const struct device *radio,
		   const struct zwave_nwk_node_info *info, const struct zwave_nwk_cb *cb);

/**
 * @brief Start with a stored HomeID and NodeID, or as a new node.
 *
 * @param nwk The network layer.
 * @param home_id Stored HomeID, or 0 for a node in no network, which picks a random
 *		  HomeID (aNwkRandomHomeID, 5006 Table 4.74).
 * @param node_id Stored NodeID, or 0.
 * @return 0, or an error of @ref zwave_mac_start.
 */
int zwave_nwk_start(struct zwave_nwk *nwk, uint32_t home_id, uint16_t node_id);

/**
 * @brief Enter or leave learn mode (5006 clauses 4.5.4.1, 4.5.4.2, 4.5.5.1 and 4.5.5.3).
 *
 * A node in no network asks to be included, a node in a network to be excluded. The node
 * broadcasts its Node Information Frame and answers Transfer Presentation Commands with the
 * matching intent. When direct range gets it nowhere it also asks through the repeaters: network
 * wide, in Explore Frames. Learn mode ends on inclusion or exclusion, or after
 * CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS. A node that has its NodeID by then, or when learn mode is
 * ended or entered again, reports @ref ZWAVE_NWK_EVT_INCLUDED.
 *
 * It asks for a classic network only. A node of a Long Range network asks its controller, in
 * direct range, to be excluded (5006 clause 6.5.5).
 *
 * @param nwk The network layer; started.
 * @param on Whether to enter learn mode.
 * @return 0, -ENOTSUP on a controller, or the error of sending the Node Information Frame.
 */
int zwave_nwk_learn_mode(struct zwave_nwk *nwk, bool on);

/**
 * @brief Enter SmartStart Learn Mode (5006 clause 4.5.4.3).
 *
 * A node in no network sends SmartStart Prime and Inclusion Request Commands, in Inclusion
 * Request Explore Frames on @p nwi_home_id, on the backoff schedule of 5006 Table 4.75, and
 * accepts an Assign IDs Command on @p auth_home_id until included, until classic learn mode is
 * entered or until @ref zwave_nwk_smart_start_stop. A node in a network sends one SmartStart
 * Included Node Information Command instead.
 *
 * With CONFIG_ZWAVE_NWK_LR each request goes out on the channels of Long Range too, on both of
 * them, and the network that answers is the one the node joins (5006 clause 6.5.8).
 *
 * @param nwk The network layer; started.
 * @param nwi_home_id NWI HomeID, from the DSK (5006 Figure 4.11).
 * @param auth_home_id Auth HomeID, from the DSK (5006 Figure 4.12).
 * @return 0, or the error of sending.
 */
int zwave_nwk_smart_start(struct zwave_nwk *nwk, uint32_t nwi_home_id, uint32_t auth_home_id);

/**
 * @brief Leave SmartStart Learn Mode.
 *
 * @param nwk The network layer.
 */
void zwave_nwk_smart_start_stop(struct zwave_nwk *nwk);

/**
 * @brief Send an application frame to a node and wait for its acknowledgement.
 *
 * Tries the route that last worked, direct range, then the return routes assigned for @p dst,
 * or on a controller the routes it calculates, and at last an Explore Frame, which finds a new
 * route if there is one (5006 clause 4.5.1.3). An FL destination is woken
 * with a beam when it does not answer: one that this node knows as such, as a controller or from
 * an Assign Return Route Command. That takes up to seconds.
 *
 * @param nwk The network layer; started and included.
 * @param dst Destination NodeID, or @ref ZWAVE_NODE_ID_BROADCAST (sent once, unacknowledged).
 * @param data The DLPDU.
 * @param len Its length.
 * @retval 0 Delivered.
 * @retval -ETIMEDOUT No route delivered it.
 * @retval -ENOTCONN The node is in no network.
 * @retval -EINVAL Bad destination or length.
 */
int zwave_nwk_send(struct zwave_nwk *nwk, uint16_t dst, const uint8_t *data, uint8_t len);

/**
 * @brief Send an application frame, with a choice of how; @ref zwave_nwk_send uses all there is.
 *
 * @param nwk The network layer; started and included.
 * @param tx What to send, and how.
 * @retval 0 Delivered, or sent if no ACK was asked for.
 * @retval -ECANCELED Given up as @c cancel asked.
 * @retval other As @ref zwave_nwk_send.
 */
int zwave_nwk_send_tx(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx);

/**
 * @brief Send this node's Node Information Frame directly, without an ACK.
 *
 * @param nwk The network layer; started.
 * @param dst Destination NodeID, or @ref ZWAVE_NODE_ID_BROADCAST.
 * @return The result of @ref zwave_mac_send.
 */
int zwave_nwk_send_node_info(struct zwave_nwk *nwk, uint16_t dst);

/**
 * @brief Keep the last working routes as they are, or let them change with each frame again.
 *
 * @param nwk The network layer.
 * @param locked Whether to keep them. One that fails is forgotten nonetheless.
 */
void zwave_nwk_lock_last_routes(struct zwave_nwk *nwk, bool locked);

/**
 * @brief Limit the calculated routes a controller tries before an Explore Frame.
 *
 * @param nwk The network layer.
 * @param max The most of them.
 */
void zwave_nwk_set_max_calculated(struct zwave_nwk *nwk, uint8_t max);

/**
 * @brief Send a No Operation frame to a node in direct range at reduced power.
 *
 * @param nwk The network layer; started and included.
 * @param dst Destination NodeID.
 * @param damping_db How many dB below the usual power to send.
 * @param slow Send at 9.6 kbit/s, where the frequency plan has it.
 * @retval 0 Acknowledged.
 * @retval -EINVAL Not the NodeID of a single node.
 * @retval other The result of @ref zwave_mac_send.
 */
int zwave_nwk_send_test(struct zwave_nwk *nwk, uint16_t dst, uint8_t damping_db, bool slow);

/**
 * @brief HomeID of the node.
 *
 * @param nwk The network layer.
 * @return The HomeID.
 */
uint32_t zwave_nwk_home_id(const struct zwave_nwk *nwk);

/**
 * @brief NodeID of the node; 0 when in no network.
 *
 * @param nwk The network layer.
 * @return The NodeID.
 */
uint16_t zwave_nwk_node_id(const struct zwave_nwk *nwk);

/**
 * @brief Return route @p index to @p dst, as assigned by a controller.
 *
 * @param nwk The network layer.
 * @param dst Destination NodeID.
 * @param index Route Number.
 * @return The route, or NULL if none is assigned.
 */
const struct zwave_nwk_route *zwave_nwk_return_route(const struct zwave_nwk *nwk, uint8_t dst,
						     uint8_t index);

/**
 * @brief Copy the return routes out, to store them.
 *
 * @param nwk The network layer.
 * @param routes Filled with the routes.
 */
void zwave_nwk_get_routes(struct zwave_nwk *nwk, struct zwave_nwk_routes *routes);

/**
 * @brief Restore stored return routes; call before @ref zwave_nwk_start.
 *
 * @param nwk The network layer.
 * @param routes The routes.
 */
void zwave_nwk_set_routes(struct zwave_nwk *nwk, const struct zwave_nwk_routes *routes);

/**
 * @brief Change the frequency plan, also of a network layer that is started.
 *
 * @param nwk The network layer.
 * @param region The plan.
 * @return 0, or an error of the MAC, which then goes on with the old plan.
 */
int zwave_nwk_change_region(struct zwave_nwk *nwk, enum zwave_radio_region region);

/**
 * @brief Keep a node that sleeps awake, e.g. while it waits for a slow peer. It sleeps by
 *	  itself otherwise, except in learn mode; an FL node also not in no network. Does nothing
 *	  on an AL node.
 *
 * @param nwk The network layer.
 * @param on Whether to keep it awake.
 */
void zwave_nwk_keep_awake(struct zwave_nwk *nwk, bool on);

/**
 * @brief The SUC, as the node knows it from its return routes (5006 clause 4.5.9.5).
 *
 * @param nwk The network layer.
 * @return Its NodeID, or 0 if it knows none.
 */
uint8_t zwave_nwk_suc_id(struct zwave_nwk *nwk);

/**
 * @brief Whether a node is always on: it listens, and repeats for others.
 *
 * @param info The node.
 * @return Whether it is neither an FL node nor a sleeping one.
 */
static inline bool zwave_nwk_always_on(const struct zwave_nwk_node_info *info)
{
	return info->fl_interval_ms == 0 && !info->sleeping;
}

/**
 * @brief Enable or disable Network Layer Security (5046 clause 4.2.7): when enabled, the network
 *	  commands it covers are accepted only through @ref zwave_nwk_secure_rx.
 *
 * @param nwk The network layer.
 * @param on Whether NLS is enabled.
 */
void zwave_nwk_set_nls(struct zwave_nwk *nwk, bool on);

/**
 * @brief Handle a network command (Z-Wave Protocol Command Class) that came S2 encrypted at
 *	  the highest granted class; answers go back through the secure_send callback.
 *
 * Call it in the network layer's thread, as the rx callback is.
 *
 * @param nwk The network layer.
 * @param src Sender.
 * @param data The command.
 * @param len Its length.
 */
void zwave_nwk_secure_rx(struct zwave_nwk *nwk, uint16_t src, const uint8_t *data, uint8_t len);

/**
 * @brief The same from any thread: the network layer's handles it later.
 *
 * @param nwk The network layer.
 * @param src Sender.
 * @param data The command; copied.
 * @param len Its length.
 * @retval 0 Queued.
 * @retval -EINVAL Bad NodeID or length.
 * @retval -ENOMEM The queue is full.
 */
int zwave_nwk_secure_rx_queue(struct zwave_nwk *nwk, uint16_t src, const uint8_t *data,
			      uint8_t len);

/**
 * @brief In learn mode, ask through the repeaters now rather than after the time direct range is
 *	  given (5006 clauses 4.5.4.2 and 4.5.5.3).
 *
 * @param nwk The network layer; started.
 * @retval 0 Done.
 * @retval -EALREADY Not in classic learn mode.
 */
int zwave_nwk_learn_wide(struct zwave_nwk *nwk);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ZWAVE_NWK_H_ */
