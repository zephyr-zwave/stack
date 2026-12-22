/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave network layer, primary controller role.
 */

#ifndef ZEPHYR_INCLUDE_ZWAVE_CONTROLLER_H_
#define ZEPHYR_INCLUDE_ZWAVE_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/zwave/nwk.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup zwave_ctl Z-Wave primary controller
 * @ingroup zwave_nwk
 * @brief Forms a network, adds and removes nodes and keeps the node list in settings.
 * @{
 */

/** NodeID of the controller in the network it forms. */
#define ZWAVE_CTL_NODE_ID 1

/** What the controller knows of a node; stored in settings as it is. */
struct zwave_ctl_node {
	/** Capability octets of its Node Information Frame (5006 Table 4.25). */
	uint8_t capability[3];
	/** Basic Device Type, or @ref ZWAVE_NWK_BASIC_END_NODE. */
	uint8_t basic;
	/** Generic Device Class. */
	uint8_t generic;
	/** Specific Device Class, 0 if none. */
	uint8_t specific;
	/**
	 * Nodes in its direct range, as it found them when it was asked: bit 0 of the first octet
	 * is NodeID 1. See @ref zwave_ctl_neighbours for what the others found.
	 */
	uint8_t neighbours[ZWAVE_NWK_NODE_MASK_SIZE];
};

/** A received Node Information Frame. */
struct zwave_ctl_nif {
	/** What it says of the node; @c neighbours is not set. */
	struct zwave_ctl_node node;
	/** Command Classes. */
	const uint8_t *cmd_classes;
	/** Length of @ref cmd_classes. */
	uint8_t cmd_classes_len;
};

/** Controller events. */
enum zwave_ctl_event {
	/**
	 * A node asks to be added or removed, and the steps begin. NodeID 0 for one that is not
	 * in this network.
	 */
	ZWAVE_CTL_EVT_NODE_FOUND,
	/** The node is in the network and in the node list. The mode has ended. */
	ZWAVE_CTL_EVT_NODE_ADDED,
	/**
	 * The node left the network and the node list; NodeID 0 for one that left another
	 * network. The mode has ended.
	 */
	ZWAVE_CTL_EVT_NODE_REMOVED,
	/** A node did not complete the steps. The mode goes on. */
	ZWAVE_CTL_EVT_NODE_FAILED,
	/** The end of @ref zwave_ctl_update_neighbours. */
	ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED,
	/** The same, but the node did not answer. */
	ZWAVE_CTL_EVT_NEIGHBOURS_FAILED,
};

struct zwave_ctl;

/** Callbacks of a controller, called in the network layer's thread. */
struct zwave_ctl_cb {
	/** Adding or removing a node made progress. */
	void (*event)(struct zwave_ctl *ctl, enum zwave_ctl_event event, uint8_t node_id);
	/**
	 * A node sent its Node Information Frame. A node being added is reported here, with its
	 * new NodeID, before @ref ZWAVE_CTL_EVT_NODE_ADDED, and a removed one, with the NodeID
	 * of the event, before @ref ZWAVE_CTL_EVT_NODE_REMOVED. Optional.
	 */
	void (*node_info)(struct zwave_ctl *ctl, uint8_t node_id, const struct zwave_ctl_nif *nif);
};

/** Controller state; owned by the caller, all fields private. */
struct zwave_ctl {
	/** @cond INTERNAL_HIDDEN */
	struct zwave_nwk *nwk;
	const struct zwave_ctl_cb *cb;
	struct k_mutex lock;
	struct k_work_delayable work;
	uint8_t mode;
	uint8_t step;
	uint8_t node_id;
	bool fl_round;
	enum zwave_radio_rate rate;
	int load_err;
	struct {
		uint32_t home_id;
		uint8_t last_id;
	} __packed home;
	struct zwave_ctl_node nodes[ZWAVE_NODE_ID_MAX];
	/** @endcond */
};

/**
 * @brief Set up a network layer instance as a controller, receiver off.
 *
 * Only one instance per image, for the node list has one place in settings.
 *
 * @param ctl State to initialize.
 * @param nwk Network layer to use; not initialized yet.
 * @param radio The radio.
 * @param info What to advertise, with a controller's @c basic; must stay valid.
 * @param nwk_cb Network layer callbacks; must stay valid.
 * @param cb Controller callbacks; must stay valid.
 * @retval 0 Done.
 * @retval -EINVAL @p info is not a controller's.
 * @return Another error of @ref zwave_nwk_init.
 */
int zwave_ctl_init(struct zwave_ctl *ctl, struct zwave_nwk *nwk, const struct device *radio,
		   const struct zwave_nwk_node_info *info, const struct zwave_nwk_cb *nwk_cb,
		   const struct zwave_ctl_cb *cb);

/**
 * @brief Load the network from settings, or form a new one (5006 clause 4.5.3), and start.
 *
 * A stored network that cannot be read is an error, not a reason for a new one.
 *
 * @param ctl The controller.
 * @return 0, or an error of settings or of @ref zwave_nwk_start.
 */
int zwave_ctl_start(struct zwave_ctl *ctl);

/**
 * @brief Forget the network and form a new one, which the nodes of the old one are not told.
 *
 * @param ctl The controller; started.
 * @retval 0 Done.
 * @retval -EBUSY A node is being added or removed right now.
 * @return Another error of settings or of @ref zwave_nwk_start.
 */
int zwave_ctl_reset(struct zwave_ctl *ctl);

/**
 * @brief Start or stop adding a node (classic inclusion, 5006 clause 4.5.4.1).
 *
 * Ends by itself when a node was added.
 *
 * @param ctl The controller; started.
 * @param on Whether to.
 * @retval 0 Done.
 * @retval -EBUSY A node is being added or removed right now.
 */
int zwave_ctl_add_node(struct zwave_ctl *ctl, bool on);

/**
 * @brief Start or stop removing a node, of this or another network (classic exclusion, 5006
 *	  clause 4.5.5.1).
 *
 * Ends by itself when a node was removed.
 *
 * @param ctl The controller; started.
 * @param on Whether to.
 * @retval 0 Done.
 * @retval -EBUSY A node is being added or removed right now.
 */
int zwave_ctl_remove_node(struct zwave_ctl *ctl, bool on);

/**
 * @brief Drop a node that no longer answers from the node list (5006 clause 4.5.6.1).
 *
 * Blocks while it tries to reach the node, an FL one with beams. A node that does not listen is
 * not tried.
 *
 * @param ctl The controller; started.
 * @param node_id Its NodeID.
 * @retval 0 Dropped.
 * @retval -ENOENT No such node.
 * @retval -EBUSY The node answered, or a node is being added or removed.
 * @return Another error of @ref zwave_nwk_send.
 */
int zwave_ctl_remove_failed(struct zwave_ctl *ctl, uint8_t node_id);

/**
 * @brief Ask a node of the network anew which nodes it reaches (5006 clause 4.3.2.4).
 *
 * Ends with @ref ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED or @ref ZWAVE_CTL_EVT_NEIGHBOURS_FAILED.
 *
 * @param ctl The controller; started.
 * @param node_id NodeID of the node.
 * @retval 0 Started.
 * @retval -ENOENT No such node, or the controller itself.
 * @retval -EBUSY The controller adds or removes nodes, or does this already.
 */
int zwave_ctl_update_neighbours(struct zwave_ctl *ctl, uint8_t node_id);

/**
 * @brief The nodes in direct range of a node, as it or they found.
 *
 * @param ctl The controller.
 * @param node_id NodeID of the node; the controller's own included.
 * @param repeaters_only Leave out the nodes that do not repeat.
 * @param mask Filled in: bit 0 of the first octet is NodeID 1. All 0 for an unknown node.
 */
void zwave_ctl_neighbours(struct zwave_ctl *ctl, uint8_t node_id, bool repeaters_only,
			  uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE]);

/**
 * @brief Calculate return routes from a node to another and give them to it (5006 clause
 *	  4.3.2.12), in place of those it had to that destination.
 *
 * Blocks while it sends them.
 *
 * @param ctl The controller; started.
 * @param node_id The node that gets the routes.
 * @param dst Their destination, e.g. @ref ZWAVE_CTL_NODE_ID.
 * @retval 0 The node has them.
 * @retval -ENOENT One of them is not in the network, or @p node_id is the controller.
 * @return An error of @ref zwave_nwk_send.
 */
int zwave_ctl_assign_return_routes(struct zwave_ctl *ctl, uint8_t node_id, uint8_t dst);

/**
 * @brief Make a node forget its return routes to the controller, except direct range.
 *
 * @param ctl The controller; started.
 * @param node_id The node.
 * @return See @ref zwave_ctl_assign_return_routes.
 */
int zwave_ctl_delete_return_routes(struct zwave_ctl *ctl, uint8_t node_id);

/**
 * @brief Look up a node.
 *
 * @param ctl The controller.
 * @param node_id Its NodeID; the controller's own included.
 * @param node Filled in, unless NULL.
 * @retval 0 Found.
 * @retval -ENOENT No such node.
 */
int zwave_ctl_node(struct zwave_ctl *ctl, uint8_t node_id, struct zwave_ctl_node *node);

/**
 * @brief Whether a node always listens.
 *
 * @param node The node.
 */
bool zwave_ctl_node_listening(const struct zwave_ctl_node *node);

/**
 * @brief Wake Up Interval of an FL node.
 *
 * @param node The node.
 * @return @ref ZWAVE_MAC_FL_250MS, @ref ZWAVE_MAC_FL_1000MS, or 0 for a node of another kind.
 */
uint16_t zwave_ctl_node_fl_interval_ms(const struct zwave_ctl_node *node);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ZWAVE_CONTROLLER_H_ */
