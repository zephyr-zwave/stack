/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Definitions shared by the application layer's command class sources.
 */

#ifndef ZEPHYR_SUBSYS_ZWAVE_APP_APP_INTERNAL_H_
#define ZEPHYR_SUBSYS_ZWAVE_APP_APP_INTERNAL_H_

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/iterable_sections.h>
#include <zephyr/zwave/app.h>

/** Command Class identifiers (5046). */
enum zwave_cc_id {
	ZWAVE_CC_PROTOCOL = 0x01,
	ZWAVE_CC_LONG_RANGE = 0x04,
	ZWAVE_CC_BASIC = 0x20,
	ZWAVE_CC_SWITCH_BINARY = 0x25,
	ZWAVE_CC_TRANSPORT_SERVICE = 0x55,
	ZWAVE_CC_ASSOCIATION_GRP_INFO = 0x59,
	ZWAVE_CC_DEVICE_RESET_LOCALLY = 0x5A,
	ZWAVE_CC_ZWAVEPLUS_INFO = 0x5E,
	ZWAVE_CC_MULTI_CHANNEL = 0x60,
	ZWAVE_CC_DOOR_LOCK = 0x62,
	ZWAVE_CC_SUPERVISION = 0x6C,
	ZWAVE_CC_NOTIFICATION = 0x71,
	ZWAVE_CC_MANUFACTURER_SPECIFIC = 0x72,
	ZWAVE_CC_POWERLEVEL = 0x73,
	ZWAVE_CC_FIRMWARE_UPDATE_MD = 0x7A,
	ZWAVE_CC_BATTERY = 0x80,
	ZWAVE_CC_WAKE_UP = 0x84,
	ZWAVE_CC_ASSOCIATION = 0x85,
	ZWAVE_CC_VERSION = 0x86,
	ZWAVE_CC_INDICATOR = 0x87,
	ZWAVE_CC_MULTI_CHANNEL_ASSOCIATION = 0x8E,
	ZWAVE_CC_SECURITY_0 = 0x98,
	ZWAVE_CC_SECURITY_2 = 0x9F,
};

/** Longest command, encapsulation included: the 3 segments 5046 clause 4.2.11.1 requires. */
#define ZWAVE_DATAGRAM_MAX 117

/** Application status of a command, as Supervision reports it (5046 Table 4.35). */
enum zwave_cc_status {
	/** The command is not supported. */
	ZWAVE_CC_NO_SUPPORT = 0x00,
	/** Accepted, still being processed. */
	ZWAVE_CC_WORKING = 0x01,
	/** Accepted, but the result differs from what was asked. */
	ZWAVE_CC_FAIL = 0x02,
	/** Done. */
	ZWAVE_CC_SUCCESS = 0xFF,
};

/** Security Class a command came with or is sent with. */
enum zwave_sec {
	/** Not encrypted. */
	ZWAVE_SEC_NONE = 0,
	/** S2 Unauthenticated; Requested Keys bit 0 (5046 Table 4.19). */
	ZWAVE_SEC_S2_UNAUTH,
	/** S2 Authenticated; bit 1. */
	ZWAVE_SEC_S2_AUTH,
	/** S2 Access Control; bit 2. */
	ZWAVE_SEC_S2_ACCESS,
	/** The temporary key of S2 bootstrapping. */
	ZWAVE_SEC_TEMP,
	/** S0; below every S2 class, but last so that those stay array indexes. */
	ZWAVE_SEC_S0,
};

/** Where a command came from. */
struct zwave_cc_ctx {
	/** Source NodeID. */
	uint8_t src;
	/** Received by multicast or broadcast: no response may be returned. */
	bool group;
	/** Security Class it came with; responses go back with the same. */
	uint8_t sec;
};

/** A supported command class. */
struct zwave_cc {
	/** Command Class identifier. */
	uint8_t cc;
	/** Version supported. */
	uint8_t version;
	/** Whether it is advertised in the Node Information Frame. */
	bool in_nif;
	/**
	 * Supported at every Security Class, also non-securely, and kept in the NIF after S2
	 * bootstrapping (5046 clause 4.2.6.1.3). Otherwise only the highest granted class.
	 */
	bool insecure;
	/** Commands sent to the Lifeline (5032 registry); 0 for none. */
	uint8_t lifeline_cmds[2];
	/**
	 * @brief Handle a command.
	 *
	 * @param ctx Where it came from.
	 * @param data Command Class, Command and payload; at least 2 bytes.
	 * @param len Length of @p data.
	 * @return Its application status.
	 */
	enum zwave_cc_status (*handle)(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				       uint8_t len);
	/** Return to factory default. Optional. */
	void (*reset)(void);
};

/**
 * @brief Whether a command is a Manufacturer Specific Get that must be answered though it is
 *	  not encrypted: S0 is the highest class granted (5046 clause 3.2.30.1).
 *
 * @param ctx Where it came from.
 * @param data Command Class and Command.
 * @return Whether it is.
 */
bool zwave_ms_plain_get(const struct zwave_cc_ctx *ctx, const uint8_t *data);

/** Define a supported command class. */
#define ZWAVE_CC_DEFINE(name, ...) STRUCT_SECTION_ITERABLE(zwave_cc, name) = {__VA_ARGS__}

/** Work queue of the application layer, for jobs that send. */
extern struct k_work_q zwave_app_workq;

/** What the node is. */
const struct zwave_app_info *zwave_app_get_info(void);

/** The application callbacks. */
const struct zwave_app_cb *zwave_app_get_cb(void);

/**
 * @brief Find a supported command class.
 *
 * @param cc Command Class identifier.
 * @return It, or NULL.
 */
const struct zwave_cc *zwave_cc_find(uint8_t cc);

/** The highest Security Class granted, S0 included, or @ref ZWAVE_SEC_NONE. */
uint8_t zwave_highest_sec(void);

/**
 * @brief Whether the command classes that are not always non-secure are supported at a
 *	  Security Class: only the highest granted one (5046 clause 7.2.6.8.1).
 *
 * @param sec Security Class.
 * @return Whether they are.
 */
bool zwave_cc_supported_at(uint8_t sec);

/**
 * @brief Pass a command to its command class.
 *
 * @param ctx Where it came from.
 * @param data Command Class, Command and payload.
 * @param len Length of @p data.
 * @return Its application status; NO_SUPPORT for an unknown command class.
 */
enum zwave_cc_status zwave_cc_dispatch(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				       uint8_t len);

/**
 * @brief Send a command to a node, segmented with Transport Service if it is longer than
 *	  one frame (5046 clause 4.2.11).
 *
 * A segmented datagram is sent in the background; its delivery is not reported.
 *
 * @param dst Destination NodeID.
 * @param data The command.
 * @param len Its length.
 * @retval 0 Delivered, or segmentation started.
 * @retval -EBUSY Another segmented datagram is being sent.
 * @retval -EMSGSIZE Too long, or too long for a broadcast.
 * @return Otherwise, the error of @ref zwave_nwk_send.
 */
int zwave_ts_send(uint8_t dst, const uint8_t *data, uint8_t len);

/**
 * @brief Send a command with a Security Class: encapsulated unless
 *	  @ref ZWAVE_SEC_NONE, then segmented if needed.
 *
 * @param dst Destination NodeID.
 * @param sec Security Class.
 * @param data The command.
 * @param len Its length.
 * @return 0, or the error of @ref zwave_s2_send, @ref zwave_s0_send or
 *	   @ref zwave_ts_send.
 */
int zwave_cc_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len);

/**
 * @brief Return a response to the sender of a command; nothing if it came by multicast.
 *
 * @param ctx Where the command came from.
 * @param data The response.
 * @param len Its length.
 */
void zwave_cc_reply(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len);

/** @brief Whether a Lifeline report still waits for its Supervision Report. */
bool zwave_cc_lifeline_pending(void);

/**
 * @brief Report a state change to the Lifeline (5046 clause 7.2.6.3.2).
 *
 * @param ctx The command that caused the change, or NULL for a local change.
 * @param data The report.
 * @param len Its length.
 */
void zwave_cc_lifeline_report(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len);

/** An association destination. */
struct zwave_assoc_dest {
	/** NodeID. */
	uint8_t node;
	/** Bit Address and End Point; meaningful if @ref ep_dest. */
	uint8_t ep;
	/** Whether it is an End Point destination (Multi Channel Association). */
	bool ep_dest;
};

/**
 * @brief The Lifeline destinations.
 *
 * @param n Set to their number.
 * @return The destinations.
 */
const struct zwave_assoc_dest *zwave_assoc_lifeline(size_t *n);

/**
 * @brief Send a command to an association destination, Multi Channel encapsulated for an
 *	  End Point (5046 Table 3.136).
 *
 * @param d The destination.
 * @param data The command.
 * @param len Its length.
 * @return The result of @ref zwave_cc_send.
 */
int zwave_assoc_send(const struct zwave_assoc_dest *d, const uint8_t *data, uint8_t len);

/**
 * @brief Replace the Lifeline destinations, e.g. with stored ones.
 *
 * @param d The destinations.
 * @param n Their number; extra ones are dropped.
 */
void zwave_assoc_restore(const struct zwave_assoc_dest *d, size_t n);

/** The NIF content depends on the keys granted: rebuild it. */
void zwave_app_security_changed(void);

/** NLS State Set, the only Security 2 command that Supervision may carry. */
#define ZWAVE_S2_NLS_STATE_SET 0x13

/** Security 2 state kept across reboots. */
struct zwave_s2_stored {
	/** Private key of the learn mode key pair. */
	uint8_t priv[32];
	/** Keys granted, as Requested Keys bits. */
	uint8_t granted;
	/** Network keys of S2 Unauthenticated, Authenticated and Access Control. */
	uint8_t keys[3][16];
};

#if defined(CONFIG_ZWAVE_APP_S2)
/** Protects Security 2 and Security 0. */
extern struct k_mutex zwave_s2_lock;

/** The highest S2 Security Class granted, or @ref ZWAVE_SEC_NONE. */
uint8_t zwave_s2_highest(void);

/**
 * @brief Send a command S2 encapsulated; held back for a nonce first if needed.
 *
 * @param dst Destination NodeID.
 * @param sec Security Class; its key must be known.
 * @param data The command.
 * @param len Its length.
 * @retval 0 Sent, or held back until the Nonce Report.
 * @retval -EACCES No key for @p sec.
 * @retval -EBUSY Another frame waits for a nonce.
 * @return Otherwise, the error of @ref zwave_ts_send.
 */
int zwave_s2_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len);

/** Wait until a frame held back for a nonce was sent, or gave up. */
void zwave_s2_flush(void);

/**
 * @brief Ask for a nonce before the next frame to a node.
 *
 * A peer that restarted has no SPAN: it answers a frame with a Nonce Report and S2 must not send
 * the frame again (5046 clause 4.2.6.5).
 *
 * @param peer The node.
 */
void zwave_s2_resync(uint8_t peer);

/** Network inclusion done: wait for S2 bootstrapping. */
void zwave_s2_included(void);

/** S0 bootstrapping starts instead of S2. Lock held. */
void zwave_s2_cancel(void);

/** Start Security 2 after the stored state was loaded; creates the key pair once. */
int zwave_s2_start(void);

/** The state to store. */
struct zwave_s2_stored *zwave_s2_stored(void);

/** The NLS state to store: 1 if enabled; kept apart so older stored S2 state still loads. */
uint8_t *zwave_s2_nls(void);
#else
static inline uint8_t zwave_s2_highest(void)
{
	return ZWAVE_SEC_NONE;
}
static inline int zwave_s2_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len)
{
	return -ENOTSUP;
}
static inline void zwave_s2_included(void)
{
}
static inline void zwave_s2_flush(void)
{
}
static inline void zwave_s2_resync(uint8_t peer)
{
}
static inline int zwave_s2_start(void)
{
	return 0;
}
#endif

/** Longest command S0 can send: two frames (5046 clause 4.2.5.2). */
#define ZWAVE_S0_CMD_MAX 52

/** Security 0 state kept across reboots. */
struct zwave_s0_stored {
	/** Whether @ref key is a granted key. */
	uint8_t granted;
	/** The network key. */
	uint8_t key[16];
};

#if defined(CONFIG_ZWAVE_APP_S0)
/** Whether the S0 key was granted. */
bool zwave_s0_granted(void);

/**
 * @brief Send a command S0 encapsulated, after a nonce came from the destination.
 *
 * @param dst Destination NodeID.
 * @param data The command.
 * @param len Its length.
 * @retval 0 In the queue; its delivery is not reported.
 * @retval -EACCES No S0 key.
 * @retval -EBUSY The queue is full.
 * @retval -EMSGSIZE Longer than @ref ZWAVE_S0_CMD_MAX, or a broadcast.
 * @return Otherwise, the error of @ref zwave_ts_send.
 */
int zwave_s0_send(uint8_t dst, const uint8_t *data, uint8_t len);

/** Wait until the queue is empty, with a limit. */
void zwave_s0_flush(void);

/** Network inclusion done: S0 bootstrapping may start for a short time. */
void zwave_s0_included(void);

/** S2 bootstrapping started: no S0 bootstrapping until the next inclusion. Lock held. */
void zwave_s0_block(void);

/** The state to store. */
struct zwave_s0_stored *zwave_s0_stored(void);
#else
static inline bool zwave_s0_granted(void)
{
	return false;
}
static inline int zwave_s0_send(uint8_t dst, const uint8_t *data, uint8_t len)
{
	return -ENOTSUP;
}
static inline void zwave_s0_flush(void)
{
}
static inline void zwave_s0_included(void)
{
}
static inline void zwave_s0_block(void)
{
}
#endif

/** What a controller sets of Wake Up, kept across reboots. */
struct zwave_wake_up_stored {
	/** Wake Up Interval in s; 0 for none. */
	uint32_t interval_s;
	/** Wake Up destination NodeID; 0 for none. */
	uint8_t node;
};

#if defined(CONFIG_ZWAVE_APP_WAKE_UP)
/** The node was included: a Wake Up period starts, for the controller to interview it. */
void zwave_wake_up_included(void);
/** A command came: a Wake Up period goes on. */
void zwave_wake_up_heard(void);
/** The state to store. */
struct zwave_wake_up_stored *zwave_wake_up_stored(void);
/** The node starts, its stored state loaded: the interval counts from now. */
void zwave_wake_up_start(void);
#else
static inline void zwave_wake_up_included(void)
{
}
static inline void zwave_wake_up_heard(void)
{
}
static inline void zwave_wake_up_start(void)
{
}
#endif

#if defined(CONFIG_ZWAVE_APP_SETTINGS) && defined(CONFIG_ZWAVE_APP_WAKE_UP)
/** Store the Wake Up state. */
void zwave_store_wake_up(void);
#else
static inline void zwave_store_wake_up(void)
{
}
#endif

#if defined(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
/** The Notification Status to store. */
uint8_t *zwave_notification_stored(void);
#endif

#if defined(CONFIG_ZWAVE_APP_SETTINGS) && defined(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
/** Store the Notification Status. */
void zwave_store_notification(void);
#else
static inline void zwave_store_notification(void)
{
}
#endif

/** Leave the network without telling anyone, as after a failed SmartStart inclusion. */
void zwave_app_leave(void);

#if defined(CONFIG_ZWAVE_APP_S2)
/** Classic learn mode starts: SmartStart Learn Mode is over. */
void zwave_ss_classic_learn(void);
/** The node was included; returns whether by SmartStart, if its Learn Mode was on. */
bool zwave_ss_included(void);
/** S2 bootstrapping succeeded, failed or did not start. */
void zwave_app_s2_result(bool ok);
/**
 * @brief Encode the QR code string (5044).
 *
 * @param dsk The DSK.
 * @param keys Requested Keys.
 * @param info ProductType and ProductID come from here.
 * @param out Output, at least ZWAVE_QR_CODE_LEN + 1 bytes.
 * @param size Size of @p out.
 * @return The length, or a negative errno.
 */
int zwave_qr_encode(const uint8_t dsk[ZWAVE_DSK_LEN], uint8_t keys,
		    const struct zwave_app_info *info, char *out, size_t size);
#else
static inline void zwave_ss_classic_learn(void)
{
}
static inline bool zwave_ss_included(void)
{
	return false;
}
#endif

#if defined(CONFIG_ZWAVE_APP_S2)
/** Store the Security 2 and Security 0 state. */
void zwave_store_s2(void);
#else
static inline void zwave_store_s2(void)
{
}
#endif

#if defined(CONFIG_ZWAVE_APP_SETTINGS)
/** Initialize the settings subsystem. */
int zwave_store_init(void);
/** Store the HomeID, NodeID and return routes. */
void zwave_store_nwk(void);
/** Store the Lifeline destinations. */
void zwave_store_lifeline(void);
/**
 * @brief Store that a firmware waits for its activation.
 *
 * @param checksum Its checksum, or NULL if none waits.
 */
void zwave_store_fw(const uint16_t *checksum);
#else
static inline int zwave_store_init(void)
{
	return 0;
}
static inline void zwave_store_nwk(void)
{
}
static inline void zwave_store_lifeline(void)
{
}
static inline void zwave_store_fw(const uint16_t *checksum)
{
	ARG_UNUSED(checksum);
}
#endif

/**
 * @brief A firmware stored before the reboot waits for its activation.
 *
 * @param checksum Its checksum.
 */
void zwave_fw_restore(uint16_t checksum);

#endif /* ZEPHYR_SUBSYS_ZWAVE_APP_APP_INTERNAL_H_ */
