/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave application layer: the command classes of a Z-Wave Plus v2 end node.
 *
 * Implements the Root Device command classes every Z-Wave Plus v2 node supports (5046 clause
 * 7.2.2.1), except Security 2, Transport Service and Firmware Update Meta Data, and the Binary
 * Switch Device Type (5046 clause 7.3.5.9). There is one node per image.
 */

#ifndef ZEPHYR_INCLUDE_ZWAVE_APP_H_
#define ZEPHYR_INCLUDE_ZWAVE_APP_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/zwave/nwk.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Z-Wave application layer
 * @defgroup zwave_app Z-Wave application layer
 * @ingroup zwave
 * @{
 */

/** Role Type of an always listening end node (5046 Z-Wave Plus Info Command Class). */
#define ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON 0x05

/** What the node is; advertised by Z-Wave Plus Info, Version and Manufacturer Specific. */
struct zwave_app_info {
	/** Generic Device Class. */
	uint8_t generic;
	/** Specific Device Class. */
	uint8_t specific;
	/** Z-Wave Plus Role Type, e.g. @ref ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON. */
	uint8_t role_type;
	/** Installer Icon Type (5037 registry). */
	uint16_t installer_icon;
	/** User Icon Type (5037 registry). */
	uint16_t user_icon;
	/** Manufacturer ID. */
	uint16_t manufacturer_id;
	/** Product Type ID. */
	uint16_t product_type_id;
	/** Product ID. */
	uint16_t product_id;
	/** Firmware 0 Version. */
	uint8_t fw_version;
	/** Firmware 0 Sub Version. */
	uint8_t fw_sub_version;
	/** Hardware Version; 0 should not be used. */
	uint8_t hw_version;
};

/** Callbacks into the application, called from the stack's threads. */
struct zwave_app_cb {
	/** A network event happened. Optional. */
	void (*event)(enum zwave_nwk_event event);
	/** A Binary Switch or Basic Set turned the switch on or off. */
	void (*switch_set)(bool on);
	/** Turn the Identify indicator (Indicator ID 0x50) on or off. */
	void (*identify)(bool on);
};

/**
 * @brief Set up the node on a radio.
 *
 * @param radio The radio.
 * @param info What the node is; must stay valid.
 * @param cb Callbacks; must stay valid.
 * @return 0, an error of settings_subsys_init(), or an error of @ref zwave_nwk_init.
 */
int zwave_app_init(const struct device *radio, const struct zwave_app_info *info,
		   const struct zwave_app_cb *cb);

/**
 * @brief Start the node; see @ref zwave_nwk_start.
 *
 * @param home_id Stored HomeID, or 0 for a node in no network.
 * @param node_id Stored NodeID, or 0.
 * @return 0, or an error of @ref zwave_nwk_start.
 */
int zwave_app_start(uint32_t home_id, uint8_t node_id);

/**
 * @brief Start the node with the HomeID, NodeID, return routes and Lifeline that
 *	  settings_load() found, or as a node in no network if none were stored.
 *
 * Needs CONFIG_ZWAVE_APP_SETTINGS. Call zwave_app_init(), then settings_load(), then this.
 * The node stores them again whenever they change.
 *
 * @return 0, or an error of @ref zwave_nwk_start.
 */
int zwave_app_resume(void);

/**
 * @brief Enter or leave learn mode; see @ref zwave_nwk_learn_mode.
 *
 * @param on Whether to enter learn mode.
 * @return 0, or an error of @ref zwave_nwk_learn_mode.
 */
int zwave_app_learn_mode(bool on);

/**
 * @brief The switch changed locally, e.g. by a button: report it to the Lifeline.
 *
 * @param on New state.
 */
void zwave_app_switch_update(bool on);

/**
 * @brief State of the switch.
 *
 * @return Whether it is on.
 */
bool zwave_app_switch_get(void);

/**
 * @brief Reset to factory default (5046 clause 3.2.14): send Device Reset Locally
 *	  Notification to the Lifeline, forget the associations and leave the network.
 *
 * @return 0, or an error of @ref zwave_nwk_start.
 */
int zwave_app_reset_locally(void);

/** Length of the Device Specific Key (5046 clause 4.2.6.6.2). */
#define ZWAVE_DSK_LEN 16

/**
 * @brief The Device Specific Key: the first 16 bytes of the S2 public key. Its first two
 *	  bytes are the PIN a controller asks for when it grants an authenticated class.
 *
 * @param dsk Filled with the DSK.
 * @retval 0 Done.
 * @retval -EAGAIN The node was not started yet.
 */
int zwave_app_dsk(uint8_t dsk[ZWAVE_DSK_LEN]);

/**
 * @brief The node's network layer, e.g. for its HomeID and NodeID.
 *
 * @return The network layer.
 */
struct zwave_nwk *zwave_app_nwk(void);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ZWAVE_APP_H_ */
