/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave application layer: the command classes of a Z-Wave Plus v2 end node.
 *
 * Implements the Root Device command classes every Z-Wave Plus v2 node supports (5046 clause
 * 7.2.2.1) and, by Kconfig choice, the Binary Switch (5046 clause 7.3.5.9) or the Door Lock
 * Device Type (5046 clause 7.3.5.1). There is one node per image.
 * Security 2 needs CONFIG_ZWAVE_APP_S2, Firmware Update Meta Data MCUboot and
 * CONFIG_ZWAVE_APP_FIRMWARE_UPDATE.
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
#define ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON          0x05
/**
 * Role Type of a node that sleeps with its radio off and wakes to report: Reporting Sleeping End
 * Node (RSEN).
 */
#define ZWAVE_PLUS_ROLE_END_NODE_SLEEPING_REPORTING 0x06
/** Role Type of a frequently listening (FLiRS) end node: Listening Sleeping End Node (LSEN). */
#define ZWAVE_PLUS_ROLE_END_NODE_LISTENING_SLEEPING 0x07

/** What the node is; advertised by Z-Wave Plus Info, Version and Manufacturer Specific. */
struct zwave_app_info {
	/** Generic Device Class. */
	uint8_t generic;
	/** Specific Device Class. */
	uint8_t specific;
	/** Z-Wave Plus Role Type, e.g. @ref ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON. */
	uint8_t role_type;
	/**
	 * Wake Up Interval of a Listening Sleeping End Node, @ref ZWAVE_MAC_FL_250MS or
	 * @ref ZWAVE_MAC_FL_1000MS; 0 for a node that is always on.
	 */
	uint16_t fl_interval_ms;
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
	/** Firmware 0 ID, chosen by the manufacturer; an update must have the same. */
	uint16_t firmware_id;
	/** Firmware 0 Version. */
	uint8_t fw_version;
	/** Firmware 0 Sub Version. */
	uint8_t fw_sub_version;
	/** Hardware Version; 0 should not be used. */
	uint8_t hw_version;
};

/**
 * MCUboot image TLV that says which product a firmware update is for: Manufacturer ID and
 * Firmware ID, big endian. It must be protected; imgtool's --custom-tlv adds it.
 */
#define ZWAVE_FW_TLV_ID  0x00A0
/** Length of @ref ZWAVE_FW_TLV_ID. */
#define ZWAVE_FW_TLV_LEN 4

/** Callbacks into the application, called from the stack's threads. */
struct zwave_app_cb {
	/** A network event happened. Optional. */
	void (*event)(enum zwave_nwk_event event);
	/** A Binary Switch or Basic Set turned the switch on or off. */
	void (*switch_set)(bool on);
	/** A Door Lock Operation Set or Basic Set locks or unlocks the door. */
	void (*lock_set)(bool locked);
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
 * With CONFIG_ZWAVE_APP_S2 the caller computes the S2 public key: give it about 3 KB of stack.
 *
 * @param home_id Stored HomeID, or 0 for a node in no network.
 * @param node_id Stored NodeID, or 0.
 * @return 0, or an error of @ref zwave_nwk_start.
 */
int zwave_app_start(uint32_t home_id, uint16_t node_id);

/**
 * @brief Start the node with the HomeID, NodeID, return routes and Lifeline that
 *	  settings_load() found, or as a node in no network if none were stored.
 *
 * Needs CONFIG_ZWAVE_APP_SETTINGS. Call zwave_app_init(), then settings_load(), then this.
 * The node stores them again whenever they change.
 * As @ref zwave_app_start, it needs about 3 KB of stack with CONFIG_ZWAVE_APP_S2.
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
 * @brief The door was locked or unlocked locally, e.g. by hand: report it to the Lifeline.
 *
 * Also tells the stack the position of the bolt at boot, before zwave_app_resume().
 * Needs CONFIG_ZWAVE_APP_DOOR_LOCK, as does @ref zwave_app_lock_get.
 *
 * @param locked New state.
 */
void zwave_app_lock_update(bool locked);

/**
 * @brief State of the lock; locked until told otherwise.
 *
 * @return Whether it is locked: set so, with the bolt out.
 */
bool zwave_app_lock_get(void);

/**
 * @brief The bolt sensor changed: report it to the Lifeline.
 *
 * While the bolt is not out the door is reported unsecured, whatever the lock was set to; a bolt
 * that comes out secures it. Call it at boot, after zwave_app_resume(), if the bolt is not out.
 * Needs CONFIG_ZWAVE_APP_DOOR_LOCK.
 *
 * @param out Whether the bolt is out.
 */
void zwave_app_lock_bolt(bool out);

/**
 * @brief The door opened or closed: report it to the Lifeline. A sleeping node wakes to send.
 *
 * Also tells the stack the position of the door at boot, before zwave_app_resume().
 * Needs CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR, as does @ref zwave_app_door_get.
 *
 * @param open Whether it is open.
 */
void zwave_app_door_update(bool open);

/**
 * @brief Position of the door; closed until told otherwise.
 *
 * @return Whether it is open.
 */
bool zwave_app_door_get(void);

/**
 * @brief Report a measured battery level to the Lifeline; needs CONFIG_ZWAVE_APP_BATTERY.
 *
 * Call it at every periodic measurement, not more often than the Lifeline shall hear of it
 * (5032 registry). The first at or below CONFIG_ZWAVE_APP_BATTERY_LOW is a low battery warning.
 *
 * @param percent The level, 0..100.
 */
void zwave_app_battery_update(uint8_t percent);

/**
 * @brief Wake a sleeping node by hand: send a Wake Up Notification, and stay awake for the
 *	  answer; needs CONFIG_ZWAVE_APP_WAKE_UP. Nothing in no network. It is sent a second
 *	  later, and after any Lifeline report was confirmed.
 */
void zwave_app_wake_up(void);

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

/** Length of the QR code string (5044): with ProductType, ProductID and Supported Protocols. */
#define ZWAVE_QR_CODE_LEN (IS_ENABLED(CONFIG_ZWAVE_NWK_LR) ? 96 : 90)

/**
 * @brief Enter SmartStart Learn Mode (5006 clause 4.5.4.3): a node in no network asks to be
 *	  included by a controller that has its DSK, e.g. from its QR code; a node in a
 *	  network says once that it is included. Classic learn mode stops it. If S2
 *	  bootstrapping after a SmartStart inclusion fails, the node leaves the network
 *	  (an @ref ZWAVE_NWK_EVT_EXCLUDED event) and returns to SmartStart Learn Mode.
 *
 * @return 0, or an error.
 */
int zwave_app_smart_start(void);

/**
 * @brief The SmartStart QR code string (5044): requested keys, DSK, ProductType,
 *	  ProductID and, with Long Range, Supported Protocols. Print it as a QR code, type Text,
 *	  error correction L.
 *
 * @param buf Output, at least @ref ZWAVE_QR_CODE_LEN + 1 bytes.
 * @param size Size of @p buf.
 * @return Its length, or a negative errno.
 */
int zwave_app_qr_code(char *buf, size_t size);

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
