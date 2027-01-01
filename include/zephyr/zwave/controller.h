/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave network layer, controller role.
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
 * @defgroup zwave_ctl Z-Wave controller
 * @ingroup zwave_nwk
 * @brief Forms or joins a network, adds and removes nodes and keeps the node list in settings.
 *
 * A controller that forms a network is its primary controller and, if it is a static one, its SUC
 * with the NodeID server: the SIS. One that joins a network is a secondary controller there; if
 * the network has a SIS it can add and remove nodes too, as an inclusion controller (5006 clause
 * 4.5.7).
 *
 * On a frequency plan with a channel of Long Range (ZWAVE_RADIO_REGION_US_LR_A and the like), the
 * primary controller runs a Long Range network too, on the same HomeID (5006 chapter 6): nodes
 * with a NodeID from @ref ZWAVE_NODE_ID_LR_MIN that SmartStart adds, without neighbours or routes.
 * The functions about those answer -ENOENT for them.
 *
 * shortcut: other controllers are not told of the Long Range nodes, and Network Layer Security is
 * for classic nodes; needed for a network with two controllers, or once such nodes ask for it.
 * @{
 */

/** NodeID of a controller in the network it forms. */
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
	/** The end of @ref zwave_ctl_shift_primary: the node is the primary controller now. */
	ZWAVE_CTL_EVT_PRIMARY_SHIFTED,
	/** The end of @ref zwave_ctl_request_update: the node list is that of the SUC, the node. */
	ZWAVE_CTL_EVT_UPDATED,
	/** The same, but the SUC did not answer, was busy or stopped. */
	ZWAVE_CTL_EVT_UPDATE_FAILED,
	/** The node is the SUC now, or with 0 there is none; also the end of @ref
	 * zwave_ctl_set_suc. */
	ZWAVE_CTL_EVT_SUC_CHANGED,
	/** The node did not take the SUC role. */
	ZWAVE_CTL_EVT_SUC_REFUSED,
	/**
	 * The end of learn mode: this controller has the NodeID of the event in the network that
	 * is told by @ref zwave_nwk_home_id, or got the node list of the one it was in.
	 */
	ZWAVE_CTL_EVT_LEARN_DONE,
	/** This controller left the network and formed one of its own. */
	ZWAVE_CTL_EVT_LEFT,
	/** Learn mode ended without either. */
	ZWAVE_CTL_EVT_LEARN_FAILED,
};

/** How far to look for a node to add or remove. */
enum zwave_ctl_scope {
	/** Not at all: stop. */
	ZWAVE_CTL_OFF,
	/** In direct range: classic inclusion and exclusion. */
	ZWAVE_CTL_DIRECT,
	/** Through repeaters too: Network Wide Inclusion and Exclusion. */
	ZWAVE_CTL_WIDE,
};

/** What learn mode of a controller is for. */
enum zwave_ctl_learn {
	/** Nothing: stop. */
	ZWAVE_CTL_LEARN_OFF,
	/**
	 * Join another network, for a controller alone in its own. For a secondary controller:
	 * get the node list, and maybe the primary role, from the primary controller.
	 */
	ZWAVE_CTL_LEARN_JOIN,
	/** Leave the network. */
	ZWAVE_CTL_LEARN_LEAVE,
};

/** The roles in the network (5006 clause 4.5.7). */
struct zwave_ctl_role {
	/** NodeID of the SUC, or 0. */
	uint8_t suc_id;
	/** The SUC gives out NodeIDs: it is a SIS. */
	bool sis;
	/** This controller gives out NodeIDs: as the SIS, or without one as the primary controller.
	 */
	bool primary;
	/** This controller formed the network. */
	bool formed;
};

struct zwave_ctl;

/** Callbacks of a controller, called in the network layer's thread. */
struct zwave_ctl_cb {
	/** Adding or removing a node made progress. */
	void (*event)(struct zwave_ctl *ctl, enum zwave_ctl_event event, uint16_t node_id);
	/**
	 * A node sent its Node Information Frame. A node being added is reported here, with its
	 * new NodeID, before @ref ZWAVE_CTL_EVT_NODE_ADDED, and a removed one, with the NodeID
	 * of the event, before @ref ZWAVE_CTL_EVT_NODE_REMOVED. Optional.
	 */
	void (*node_info)(struct zwave_ctl *ctl, uint16_t node_id, const struct zwave_ctl_nif *nif);
	/**
	 * A node waits to be added by SmartStart on this NWI HomeID, which its DSK tells (5006
	 * Figure 4.11); see @ref zwave_ctl_smart_start_add. Without @p nif, the node is in a
	 * network already. @p lr tells that it asked in Long Range. Optional.
	 */
	void (*smart_start)(struct zwave_ctl *ctl, uint32_t nwi_home_id,
			    const struct zwave_ctl_nif *nif, bool lr);
	/**
	 * Another controller added or changed a node or, without @p nif, removed one: told by it
	 * to the SUC, or by the SUC or primary controller to this one. Optional.
	 */
	void (*registered)(struct zwave_ctl *ctl, uint16_t node_id,
			   const struct zwave_ctl_nif *nif);
};

/** Controller state; owned by the caller, all fields private. */
struct zwave_ctl {
	/** @cond INTERNAL_HIDDEN */
	struct zwave_nwk *nwk;
	const struct zwave_ctl_cb *cb;
	struct k_mutex lock;
	struct k_work_delayable work;
	k_timepoint_t due;
	struct k_work_delayable nwi_work;
	uint8_t mode;
	uint8_t step;
	uint8_t node_id;
	bool fl_round;
	bool wide;
	bool shift;
	bool nwi_on;
	bool smart_start;
	bool joined;
	uint32_t nwi_home_id;
	uint32_t auth_home_id;
	uint8_t reserved_id;
	uint16_t only_id;
	/** No update is asked of the SUC @ref held_suc before this. */
	k_timepoint_t update_after;
	uint8_t held_suc;
	bool lr;
	bool fl_only;
	uint8_t nls[ZWAVE_NWK_NODE_MASK_SIZE];
	uint8_t peer;
	uint8_t copy_seq;
	/** Sequence number of the last Command Complete from @ref peer, or 0. */
	uint8_t done_seq;
	/** Command and sequence number of the last node or range transferred to this one. */
	uint16_t taken;
	uint16_t copy_at;
	uint8_t seen[ZWAVE_NWK_NODE_MASK_SIZE];
	uint8_t ccs[ZWAVE_NWK_MAX_NIF_CCS];
	uint8_t ccs_len;
	enum zwave_radio_rate rate;
	struct zwave_nwk_route route;
	int load_err;
	struct zwave_ctl_priority {
		uint8_t rate;
		uint8_t repeaters[ZWAVE_NWK_MAX_REPEATERS];
	} __packed priority[ZWAVE_NODE_ID_MAX];
	struct {
		uint32_t home_id;
		uint8_t last_id;
		uint8_t node_id;
		uint8_t suc_id;
		uint8_t role;
		uint16_t last_lr_id;
		uint16_t lr_max_id;
	} __packed home;
	struct zwave_ctl_node nodes[ZWAVE_NODE_ID_MAX];
	struct zwave_ctl_lr_node {
		uint16_t id;
		struct {
			uint8_t capability[3];
			uint8_t generic;
			uint8_t specific;
		} info;
	} lr_nodes[CONFIG_ZWAVE_NWK_LR_NODES];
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
 * @brief Start or stop adding a node (5006 clauses 4.5.4.1 and 4.5.4.2), or giving the node list
 *	  to a controller that is in the network and in learn mode (clause 4.5.9.3).
 *
 * Ends by itself when a node was added. An inclusion controller gets the node list and a NodeID
 * from the SIS first; if that fails, it reports @ref ZWAVE_CTL_EVT_NODE_FAILED and tries again
 * after a minute.
 *
 * @param ctl The controller; started.
 * @param scope How far to look for it, or @ref ZWAVE_CTL_OFF. That also stops
 *		@ref zwave_ctl_smart_start_add.
 * @retval 0 Done.
 * @retval -EPERM This controller gets no NodeIDs for nodes.
 * @retval -EBUSY A node is being added or removed right now.
 */
int zwave_ctl_add_node(struct zwave_ctl *ctl, enum zwave_ctl_scope scope);

/**
 * @brief Start or stop removing a node, of this or, in direct range, another network (5006
 *	  clause 4.5.5).
 *
 * Ends by itself when a node was removed.
 *
 * @param ctl The controller; started.
 * @param scope How far to look for it, or @ref ZWAVE_CTL_OFF.
 * @return See @ref zwave_ctl_add_node.
 */
int zwave_ctl_remove_node(struct zwave_ctl *ctl, enum zwave_ctl_scope scope);

/**
 * @brief Start or stop removing one node of this network; others that ask are left alone.
 *
 * @param ctl The controller; started.
 * @param scope How far to look for it, or @ref ZWAVE_CTL_OFF.
 * @param node_id The node.
 * @retval -ENOENT No such node.
 * @return Otherwise see @ref zwave_ctl_remove_node.
 */
int zwave_ctl_remove_specific(struct zwave_ctl *ctl, enum zwave_ctl_scope scope, uint16_t node_id);

/**
 * @brief Start or stop giving the primary controller role to a controller in learn mode, which
 *	  is added first if it is not in the network (5006 clause 4.5.7.2).
 *
 * Ends by itself with @ref ZWAVE_CTL_EVT_PRIMARY_SHIFTED.
 *
 * @param ctl The controller; started.
 * @param scope How far to look for it, or @ref ZWAVE_CTL_OFF.
 * @retval 0 Done.
 * @retval -EPERM Not the primary controller, or there is a SUC: see @ref zwave_ctl_set_suc.
 * @retval -EBUSY A node is being added or removed right now.
 */
int zwave_ctl_shift_primary(struct zwave_ctl *ctl, enum zwave_ctl_scope scope);

/**
 * @brief The same for a SUC that is not the primary controller, in a network that lost it.
 *
 * @param ctl The controller; started.
 * @param scope How far to look for the new one, or @ref ZWAVE_CTL_OFF.
 * @retval -EPERM Not the SUC, or it is the primary controller itself.
 * @return Otherwise see @ref zwave_ctl_shift_primary.
 */
int zwave_ctl_create_primary(struct zwave_ctl *ctl, enum zwave_ctl_scope scope);

/**
 * @brief Start or stop listening for nodes to add by SmartStart (5006 clause 4.5.4.3.4), which
 *	  the smart_start callback tells. The other nodes repeat for them meanwhile.
 *
 * @param ctl The controller; started.
 * @param on Whether to; not kept across a restart.
 * @retval 0 Done.
 * @retval -EPERM Not the primary controller.
 */
int zwave_ctl_smart_start(struct zwave_ctl *ctl, bool on);

/**
 * @brief Add a node that the smart_start callback told, when it asks next (5006 clause
 *	  4.5.4.3.5).
 *
 * Ends with @ref ZWAVE_CTL_EVT_NODE_ADDED, after which the application must bootstrap S2 or
 * remove the node, or with @ref ZWAVE_CTL_EVT_NODE_FAILED.
 *
 * @param ctl The controller; started.
 * @param nwi_home_id Its NWI HomeID.
 * @param auth_home_id Bytes 13 to 16 of its DSK; the function makes the Auth HomeID of them (5006
 *		       Figure 4.12).
 * @param lr Whether to add it to the Long Range network (5006 clause 6.5.2) instead of the classic
 *	     one.
 * @retval 0 Waiting for the node.
 * @retval -EPERM Not the primary controller.
 * @retval -ENOTSUP No Long Range: see @ref zwave_ctl_has_lr.
 * @retval -EBUSY A node is being added or removed right now.
 */
int zwave_ctl_smart_start_add(struct zwave_ctl *ctl, uint32_t nwi_home_id, uint32_t auth_home_id,
			      bool lr);

/**
 * @brief Whether the frequency plan has a channel of Long Range for this controller.
 *
 * @param ctl The controller.
 */
bool zwave_ctl_has_lr(const struct zwave_ctl *ctl);

/**
 * @brief Go through the nodes of Long Range, by NodeID.
 *
 * @param ctl The controller.
 * @param after The last one, or 0 for the first.
 * @return The next NodeID, or 0 if there is none.
 */
uint16_t zwave_ctl_next_lr_node(struct zwave_ctl *ctl, uint16_t after);

/**
 * @brief The highest NodeID that the controller gives to a node in Long Range.
 *
 * @param ctl The controller.
 */
uint16_t zwave_ctl_lr_max_id(const struct zwave_ctl *ctl);

/**
 * @brief Set it; kept in settings. Nodes that are in the network keep theirs.
 *
 * @param ctl The controller.
 * @param max_id From @ref ZWAVE_NODE_ID_LR_MIN to @ref ZWAVE_NODE_ID_LR_MAX.
 * @retval 0 Done.
 * @retval -EINVAL Another NodeID.
 * @return Another error of settings.
 */
int zwave_ctl_set_lr_max_id(struct zwave_ctl *ctl, uint16_t max_id);

/**
 * @brief Start or stop learn mode (5006 clauses 4.5.2, 4.5.4 and 4.5.5).
 *
 * Ends by itself with @ref ZWAVE_CTL_EVT_LEARN_DONE, @ref ZWAVE_CTL_EVT_LEFT or
 * @ref ZWAVE_CTL_EVT_LEARN_FAILED.
 *
 * @param ctl The controller; started.
 * @param learn What for.
 * @retval 0 Done.
 * @retval -EPERM This is the primary controller of other nodes, which would lose it.
 * @retval -EBUSY It adds or removes nodes, or is joining or leaving right now.
 * @return Another error of @ref zwave_nwk_learn_mode.
 */
int zwave_ctl_learn_mode(struct zwave_ctl *ctl, enum zwave_ctl_learn learn);

/**
 * @brief Get the node list of the SUC (5006 clause 4.5.9.1); at most once a day by itself.
 *
 * Ends with @ref ZWAVE_CTL_EVT_UPDATED or @ref ZWAVE_CTL_EVT_UPDATE_FAILED.
 *
 * @param ctl The controller; started.
 * @retval 0 Started.
 * @retval -ENOENT No other controller is the SUC.
 * @retval -EBUSY The controller does something else.
 * @retval -EAGAIN The SUC aborted the last one or was busy, less than a minute ago.
 * @retval -EPERM The SUC said it does not provide updates.
 */
int zwave_ctl_request_update(struct zwave_ctl *ctl);

/**
 * @brief Give the SUC and SIS role to a controller, this one included, or end its own (5006
 *	  clause 4.5.7.3).
 *
 * Another controller answers with @ref ZWAVE_CTL_EVT_SUC_CHANGED or
 * @ref ZWAVE_CTL_EVT_SUC_REFUSED; for this one the function has done it when it returns.
 *
 * @param ctl The controller; started.
 * @param node_id Which one.
 * @param on Whether it is to have the role; only this one can lose it.
 * @retval 0 Done, or asked for.
 * @retval -EPERM Not the primary controller, or there is a SUC already.
 * @retval -ENOENT No such controller in the network.
 * @retval -EBUSY The controller does something else.
 * @return Another error of settings or of @ref zwave_nwk_send.
 */
int zwave_ctl_set_suc(struct zwave_ctl *ctl, uint16_t node_id, bool on);

/**
 * @brief Tell a controller which node is the SUC (5006 clause 4.3.2.17).
 *
 * @param ctl The controller; started.
 * @param node_id Whom to tell.
 * @retval 0 It knows.
 * @retval -ENOENT No such controller in the network.
 * @return Another error of @ref zwave_nwk_send.
 */
int zwave_ctl_send_suc_id(struct zwave_ctl *ctl, uint16_t node_id);

/**
 * @brief The roles of this controller and of the SUC.
 *
 * @param ctl The controller.
 * @param role Filled in.
 */
void zwave_ctl_get_role(struct zwave_ctl *ctl, struct zwave_ctl_role *role);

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
 * @retval -EADDRINUSE The node answered.
 * @retval -EBUSY A node is being added or removed.
 * @return Another error of @ref zwave_nwk_send.
 */
int zwave_ctl_remove_failed(struct zwave_ctl *ctl, uint16_t node_id);

/**
 * @brief Add a node, also through repeaters, that gets the NodeID of one that no longer answers
 *	  (5006 clause 4.5.6.2).
 *
 * Blocks as @ref zwave_ctl_remove_failed does. Ends with @ref ZWAVE_CTL_EVT_NODE_ADDED or
 * @ref ZWAVE_CTL_EVT_NODE_FAILED, or when @ref zwave_ctl_add_node is stopped. Until the new node
 * is there, the old one stays in the node list.
 *
 * @param ctl The controller; started.
 * @param node_id Its NodeID.
 * @retval 0 Waiting for the new node.
 * @retval -EPERM This controller gets no NodeIDs for nodes.
 * @retval -ENOTSUP A node of Long Range.
 * @return Otherwise see @ref zwave_ctl_remove_failed.
 */
int zwave_ctl_replace_failed(struct zwave_ctl *ctl, uint16_t node_id);

/**
 * @brief Ask a node of the network anew which nodes it reaches (5006 clause 4.3.2.4).
 *
 * Ends with @ref ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED or @ref ZWAVE_CTL_EVT_NEIGHBOURS_FAILED.
 *
 * @param ctl The controller; started.
 * @param node_id NodeID of the node.
 * @param fl_only Ask for the FL nodes alone; for a node that always listens.
 * @retval 0 Started.
 * @retval -ENOENT No such node, or the controller itself.
 * @retval -ENOTSUP It does not always listen.
 * @retval -EBUSY The controller adds or removes nodes, or does this already.
 */
int zwave_ctl_update_neighbours(struct zwave_ctl *ctl, uint16_t node_id, bool fl_only);

/**
 * @brief The nodes in direct range of a node, as it or they found.
 *
 * @param ctl The controller.
 * @param node_id NodeID of the node; the controller's own included.
 * @param repeaters_only Leave out the nodes that do not repeat.
 * @param mask Filled in: bit 0 of the first octet is NodeID 1. All 0 for an unknown node.
 */
void zwave_ctl_neighbours(struct zwave_ctl *ctl, uint16_t node_id, bool repeaters_only,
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
 * @retval -ENOENT One of them is not in the network, or @p node_id is a controller.
 * @return An error of @ref zwave_nwk_send.
 */
int zwave_ctl_assign_return_routes(struct zwave_ctl *ctl, uint16_t node_id, uint16_t dst);

/**
 * @brief The same, with a route that the node is to try first (5006 clause 4.3.2.31).
 *
 * @param ctl The controller; started.
 * @param node_id The node that gets the routes.
 * @param dst Their destination.
 * @param priority That route; of its @c flags the data rate counts, @c wake_up_ms does not.
 * @return See @ref zwave_ctl_assign_return_routes.
 */
int zwave_ctl_assign_priority_return_route(struct zwave_ctl *ctl, uint16_t node_id, uint16_t dst,
					   const struct zwave_nwk_route *priority);

/**
 * @brief The same for the routes to the SUC (5006 clause 4.3.2.20), which a node gets by itself
 *	  when it is added.
 *
 * @param ctl The controller; started.
 * @param node_id The node that gets the routes.
 * @param priority The route to try first, or NULL.
 * @return See @ref zwave_ctl_assign_return_routes; -ENOENT without a SUC too.
 */
int zwave_ctl_assign_suc_return_routes(struct zwave_ctl *ctl, uint16_t node_id,
				       const struct zwave_nwk_route *priority);

/**
 * @brief Set the route that the controller itself tries first towards a node (5006 clause
 *	  4.5.1.3); kept in settings.
 *
 * @param ctl The controller; started.
 * @param node_id The node.
 * @param route The route, with its data rate in @c flags, or NULL for none.
 * @retval 0 Done.
 * @retval -ENOENT No such node in the network.
 * @retval -EINVAL No such route: a repeater or the data rate is missing.
 * @return Another error of settings.
 */
int zwave_ctl_set_priority_route(struct zwave_ctl *ctl, uint16_t node_id,
				 const struct zwave_nwk_route *route);

/**
 * @brief The route set with @ref zwave_ctl_set_priority_route.
 *
 * @param ctl The controller.
 * @param node_id The node.
 * @param route Filled in, if there is one.
 * @return Whether there is one.
 */
bool zwave_ctl_priority_route(struct zwave_ctl *ctl, uint16_t node_id,
			      struct zwave_nwk_route *route);

/**
 * @brief Make a node forget its return routes to the controller, except direct range.
 *
 * @param ctl The controller; started.
 * @param node_id The node.
 * @param suc Those to the SUC instead.
 * @return See @ref zwave_ctl_assign_return_routes.
 */
int zwave_ctl_delete_return_routes(struct zwave_ctl *ctl, uint16_t node_id, bool suc);

/**
 * @brief Look up a node.
 *
 * @param ctl The controller.
 * @param node_id Its NodeID; the controller's own included.
 * @param node Filled in, unless NULL.
 * @retval 0 Found.
 * @retval -ENOENT No such node.
 */
int zwave_ctl_node(struct zwave_ctl *ctl, uint16_t node_id, struct zwave_ctl_node *node);

/**
 * @brief Whether a node has Network Layer Security: the commands to it that it covers go through
 *	  the secure_send callback, and only @ref zwave_nwk_secure_rx takes those of it.
 *
 * @param ctl The controller.
 * @param node_id The node.
 */
bool zwave_ctl_nls(const struct zwave_ctl *ctl, uint16_t node_id);

/**
 * @brief Note that a node has Network Layer Security (5046 clause 4.2.7), until it leaves; kept in
 *	  settings.
 *
 * @param ctl The controller.
 * @param node_id The node.
 * @retval 0 Done.
 * @retval -ENOENT No such node.
 * @return Another error of settings.
 */
int zwave_ctl_enable_nls(struct zwave_ctl *ctl, uint16_t node_id);

/**
 * @brief Take the HomeID and NodeID this controller had in a network, as its primary controller,
 *	  in place of its own network, which must have no other node.
 *
 * @param ctl The controller; started.
 * @param home_id The HomeID.
 * @param node_id The NodeID.
 * @retval 0 Done.
 * @retval -EINVAL Not valid.
 * @retval -EBUSY There are other nodes, or the controller does something.
 * @return Another error of settings.
 */
int zwave_ctl_restore_home(struct zwave_ctl *ctl, uint32_t home_id, uint8_t node_id);

/**
 * @brief Put a node in the node list that was there before; after @ref zwave_ctl_restore_home.
 *
 * @param ctl The controller.
 * @param node_id Its NodeID.
 * @param node What the list had.
 * @retval 0 Done, or it is this controller's own NodeID.
 * @retval -EINVAL Not valid.
 * @retval -ENOMEM No room for another node of Long Range.
 * @return Another error of settings.
 */
int zwave_ctl_restore_node(struct zwave_ctl *ctl, uint16_t node_id,
			   const struct zwave_ctl_node *node);

/**
 * @brief Put back which nodes a node reaches.
 *
 * @param ctl The controller.
 * @param node_id The node, in the node list.
 * @param mask As of @ref zwave_ctl_neighbours.
 * @retval 0 Done.
 * @retval -ENOENT No such node.
 */
int zwave_ctl_restore_neighbours(struct zwave_ctl *ctl, uint16_t node_id,
				 const uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE]);

/**
 * @brief Calculate routes between two nodes from what the nodes in range of each other are (5006
 *	  clause 4.5.1.3).
 *
 * @param ctl The controller.
 * @param from NodeID of the source.
 * @param to NodeID of the destination.
 * @param routes Filled in, shortest first; none is direct, and no two share a repeater.
 * @param max Number of @p routes.
 * @return How many were found.
 */
uint8_t zwave_ctl_routes(struct zwave_ctl *ctl, uint16_t from, uint16_t to,
			 struct zwave_nwk_route *routes, uint8_t max);

/**
 * @brief Whether this controller, as the SUC, gives another one its node list right now.
 *
 * @param ctl The controller.
 */
bool zwave_ctl_is_serving(const struct zwave_ctl *ctl);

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
