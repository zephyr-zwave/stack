/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave MAC layer.
 *
 * The MAC of ITU-T G.9959 clause 8.1, as amended by the Z-Wave Alliance errata (5004): MPDU
 * format, CCA, acknowledgement and retransmission, and receive filtering, in all channel
 * configurations (G.9959 Table 7-3). And that of Z-Wave Long Range (5009 clause 6), for frames at
 * @ref ZWAVE_RADIO_RATE_LR1. A MAC on a plan with both, a controller's, does both at once.
 */

#ifndef ZEPHYR_INCLUDE_ZWAVE_MAC_H_
#define ZEPHYR_INCLUDE_ZWAVE_MAC_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Z-Wave MAC layer
 * @defgroup zwave_mac Z-Wave MAC
 * @ingroup connectivity
 * @{
 */

/** Uninitialized NodeID (G.9959 Table 8-13). */
#define ZWAVE_NODE_ID_UNINIT 0x00

/** Highest NodeID (G.9959 Table 8-13). */
#define ZWAVE_NODE_ID_MAX 0xE8

/** Broadcast NodeID (G.9959 Table 8-15). */
#define ZWAVE_NODE_ID_BROADCAST 0xFF

/** Source NodeID some joining nodes use instead of 0 (5006 clause 4.5.4.1). */
#define ZWAVE_NODE_ID_JOINING 0xEF

/** NodeID of the controller, also in Long Range (5006 clause 6), whose nodes talk to no other. */
#define ZWAVE_NODE_ID_CONTROLLER 0x001

/** Lowest NodeID of Long Range (5009 Table 6.15), but that of the controller. */
#define ZWAVE_NODE_ID_LR_MIN 0x100

/** Highest NodeID of a node in Long Range. */
#define ZWAVE_NODE_ID_LR_MAX 0xFA0

/** Highest NodeID in use in Long Range: that of a virtual node. */
#define ZWAVE_NODE_ID_LR_VIRTUAL_MAX 0xFA5

/** Broadcast NodeID in Long Range (5009 Table 6.17). */
#define ZWAVE_NODE_ID_LR_BROADCAST 0xFFF

/** Bytes of a multicast bit mask (G.9959 Figure 8-14). */
#define ZWAVE_MAC_MCAST_MASK_SIZE 29

/** Header types (G.9959 Table 8-14). */
enum zwave_mac_header_type {
	/** Singlecast MPDU; with DstNodeID 0xFF, a broadcast. */
	ZWAVE_MAC_HDR_SINGLECAST = 0x1,
	/** Multicast MPDU. */
	ZWAVE_MAC_HDR_MULTICAST = 0x2,
	/** Acknowledgement MPDU. */
	ZWAVE_MAC_HDR_ACK = 0x3,
	/** Explore MPDU, carrying an Explore NPDU (5006 Table 4.4). */
	ZWAVE_MAC_HDR_EXPLORE = 0x5,
};

/** A decoded MPDU, as passed to the receive callback (MD-DATA.indication). */
struct zwave_mac_frame {
	/** HomeID. */
	uint32_t home_id;
	/** Source NodeID. */
	uint16_t src;
	/** Destination NodeID; not meaningful for multicast. */
	uint16_t dst;
	/** Header type, @ref zwave_mac_header_type or a value higher layers interpret. */
	uint8_t header_type;
	/** The MPDU has the format of channel configuration 3 (G.9959 clause 8.1.3). */
	bool ch3;
	/** Routed subfield; in channel configuration 3 the routed header type. */
	bool routed;
	/** ACK Req subfield. */
	bool ack_req;
	/** Low power subfield. */
	bool low_power;
	/** Speed modified subfield; not in channel configuration 3. */
	bool speed_modified;
	/** Beaming information subfield (G.9959 Tables 8-14a and 8-14b). */
	uint8_t beam_info;
	/** Sequence number. */
	uint8_t seq;
	/** Multicast: bit address offset of mask bit 0 of byte 0 (G.9959 Table 8-16). */
	uint8_t mcast_offset;
	/** Multicast: number of mask bytes. */
	uint8_t mcast_mask_len;
	/** Multicast: the mask; NULL otherwise. */
	const uint8_t *mcast_mask;
	/** Data payload (MSDU). */
	const uint8_t *payload;
	/** Length of @ref payload. */
	uint8_t payload_len;
	/** Channel the frame came on. */
	uint8_t channel;
	/** Data rate the frame came at. */
	enum zwave_radio_rate rate;
	/** Received signal strength, in dBm. */
	int8_t rssi_dbm;
	/** Long Range: noise the sender hears, in dBm, or @ref ZWAVE_MAC_DBM_UNKNOWN. */
	int8_t noise_dbm;
	/** Long Range: power it was sent with, in dBm. */
	int8_t tx_power_dbm;
	/** ACK of Long Range: signal strength of what it acknowledges, or as @ref noise_dbm. */
	int8_t acked_rssi_dbm;
};

/** An RSSI or a transmit power that is not known. */
#define ZWAVE_MAC_DBM_UNKNOWN 127

/** What became of a frame that was sent. */
struct zwave_mac_tx_info {
	/** Channel it went out on last. */
	uint8_t channel;
	/** Transmit power, in dBm. */
	int8_t power_dbm;
	/** Channel the ACK came on. */
	uint8_t ack_channel;
	/** Signal strength of the ACK, in dBm, or @ref ZWAVE_MAC_DBM_UNKNOWN if none came. */
	int8_t ack_rssi_dbm;
	/** Long Range: noise on the channel, or @ref ZWAVE_MAC_DBM_UNKNOWN, as the next ones. */
	int8_t noise_dbm;
	/** Long Range: power the ACK was sent with... */
	int8_t ack_power_dbm;
	/** ...signal strength the other end received the frame with... */
	int8_t acked_rssi_dbm;
	/** ...and the noise there. */
	int8_t ack_noise_dbm;
};

/** A transmit request (MD-DATA.request). */
struct zwave_mac_tx {
	/**
	 * Destination NodeID, @ref ZWAVE_NODE_ID_BROADCAST or @ref ZWAVE_NODE_ID_LR_BROADCAST;
	 * ignored for multicast.
	 */
	uint16_t dst;
	/** Multicast bit mask of @ref ZWAVE_MAC_MCAST_MASK_SIZE bytes, or NULL for singlecast. */
	const uint8_t *mcast_mask;
	/**
	 * Sequence number, given by higher layers (G.9959 clause 8.1.3.3.7): 0x1..0xF, or
	 * any value in channel configuration 3 and Long Range.
	 */
	uint8_t seq;
	/** Ask for an ACK; singlecast to a NodeID, 0 and 0xEF of joining nodes included. */
	bool ack_req;
	/** Transmit at low power and mark the frame so (TxOptions 0x04). */
	bool low_power;
	/** Transmit this many dB below the usual power. */
	uint8_t damping_db;
	/** Set the Routed subfield; the routing header is part of @ref payload. */
	bool routed;
	/** Set the Speed modified subfield. */
	bool speed_modified;
	/** Send with @ref src as source NodeID: a repeater keeps the original source. */
	bool keep_src;
	/** Source NodeID used when @ref keep_src is set. */
	uint16_t src;
	/**
	 * NodeID of the repeater, or the destination, that is to take a routed frame, or 0. Instead
	 * of asking for an ACK, wait for @ref zwave_mac_silent_ack or an ACK of that node, and
	 * retransmit as without one (5006 clause 4.5.1.3).
	 */
	uint8_t next_hop;
	/**
	 * Wake Up Interval of an FL destination to wake with a beam first, @ref ZWAVE_MAC_FL_250MS
	 * or @ref ZWAVE_MAC_FL_1000MS, or 0. In channel configuration 3 and Long Range the beam is
	 * the same for both and ends early if the destination answers.
	 */
	uint16_t wake_up_ms;
	/** Send as an Explore MPDU: once, without waiting even if @c ack_req is set. */
	bool explore;
	/** HomeID to send on, or 0 for the MAC's own (SmartStart, 5006 clause 4.3.2.34). */
	uint32_t home_id;
	/** Send on HomeID 0 instead: to a controller that just left (5006 clause 4.5.5.1). */
	bool no_home;
	/**
	 * Another HomeID the ACK may come on, or 0: a node leaving a foreign network answers on
	 * its own (5006 Figure 4.30).
	 */
	uint32_t ack_home_id;
	/**
	 * Channel index; in configuration 3 another is taken if it stays busy. Ignored in Long
	 * Range, where the MAC chooses it (5009 clause 6.5.1.4).
	 */
	uint8_t channel;
	/**
	 * In Long Range, broadcast on the other channel than the MAC would choose: for a controller
	 * that was not heard yet, so that its channel is not known.
	 */
	bool lr_other_channel;
	/**
	 * Data rate to use. Long Range has singlecasts and broadcasts only: neither @c mcast_mask,
	 * @c explore, @c routed nor @c next_hop.
	 */
	enum zwave_radio_rate rate;
	/** Data payload (MSDU). */
	const uint8_t *payload;
	/** Length of @ref payload. */
	uint8_t payload_len;
	/** Filled in once it was sent, or NULL. */
	struct zwave_mac_tx_info *info;
};

/** Wake Up Interval of a 250 ms frequently listening (FL) node. */
#define ZWAVE_MAC_FL_250MS 250

/** Wake Up Interval of a 1000 ms FL node. */
#define ZWAVE_MAC_FL_1000MS 1000

/** Length of the beam in channel configuration 3, in ms, if no node answers it. */
#define ZWAVE_MAC_FRAGMENTED_BEAM_MS 3120

struct zwave_mac;

/**
 * @brief Called for each accepted frame, in the radio's receive thread.
 *
 * @param mac The MAC.
 * @param frame The frame; valid only during the call.
 * @param user_data What was given to @ref zwave_mac_init.
 */
typedef void (*zwave_mac_rx_cb_t)(struct zwave_mac *mac, const struct zwave_mac_frame *frame,
				  void *user_data);

/** MAC state; owned by the caller, all fields private. */
struct zwave_mac {
	/** @cond INTERNAL_HIDDEN */
	const struct device *radio;
	zwave_mac_rx_cb_t cb;
	void *user_data;
	uint32_t home_id;
	uint16_t node_id;
	bool promiscuous;
	bool ack_any_home;
	enum zwave_radio_region region;
	bool started;
	int8_t tx_power_dbm;
	int8_t normal_power_dbm;
	int8_t lr_power_dbm;
	bool rx_off;
	struct k_mutex tx_lock;
	struct k_sem ack_sem;
	atomic_t ack_wanted;
	bool ack_beam;
	uint16_t ack_src;
	uint16_t ack_dst;
	uint8_t ack_seq;
	uint32_t ack_home_id[2];
	struct zwave_mac_tx_info ack_info;
	uint16_t fl_interval_ms;
	bool sleeping;
	bool sleep_allowed;
	bool asleep;
	atomic_t awake_until;
	atomic_t held_until;
	struct k_work_delayable fl_work;
	bool lr_fl_broadcast;
	uint8_t lr_primary;
	uint16_t lr_peer;
	int16_t lr_loss_db;
	int8_t lr_peer_noise_dbm;
	int16_t lr_peer_seq;
	/* The singlecast taken last, and until when the same one is a retransmission. */
	int64_t rx_dup_until;
	uint32_t rx_home_id;
	uint16_t rx_src;
	uint8_t rx_seq;
	uint8_t rx_len;
	uint8_t rx_payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
	bool lr_heard;
	int8_t lr_noise_sample[ZWAVE_RADIO_MAX_CHANNELS];
	int16_t lr_noise[ZWAVE_RADIO_MAX_CHANNELS];
	struct k_work_delayable noise_work;
	/** @endcond */
};

/**
 * @brief Set up a MAC on a radio, with the receiver off.
 *
 * @param mac MAC state to initialize.
 * @param radio The radio.
 * @param cb Called for each accepted frame.
 * @param user_data Passed to @p cb.
 * @retval 0 Done.
 * @retval -ENODEV The radio is not ready.
 */
int zwave_mac_init(struct zwave_mac *mac, const struct device *radio, zwave_mac_rx_cb_t cb,
		   void *user_data);

/**
 * @brief Select another frequency plan than CONFIG_ZWAVE_MAC_REGION; the MAC must be stopped.
 *
 * @param mac The MAC.
 * @param region The plan.
 * @retval 0 Done.
 * @retval -EBUSY Started.
 */
int zwave_mac_set_region(struct zwave_mac *mac, enum zwave_radio_region region);

/**
 * @brief Set another usual transmit power than CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM.
 *
 * @param mac The MAC.
 * @param dbm The power, in dBm.
 */
void zwave_mac_set_tx_power(struct zwave_mac *mac, int8_t dbm);

/**
 * @brief Set another highest transmit power in Long Range than
 *	  CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM; nodes that are near get less.
 *
 * @param mac The MAC.
 * @param dbm The power, in dBm.
 */
void zwave_mac_set_lr_tx_power(struct zwave_mac *mac, int8_t dbm);

/**
 * @brief Turn the receiver of an always listening node off when it does not send, or on again
 *	  (macRxOnWhenIdle, G.9959 Table 8-20).
 *
 * @param mac The MAC; started.
 * @param on Whether to receive.
 * @return 0, -ENETDOWN if the MAC is stopped, or the error of the radio.
 */
int zwave_mac_receive(struct zwave_mac *mac, bool on);

/**
 * @brief Set macHomeID and macNodeID (G.9959 Table 8-20).
 *
 * @param mac The MAC.
 * @param home_id HomeID.
 * @param node_id NodeID, @ref ZWAVE_NODE_ID_UNINIT up to @ref ZWAVE_NODE_ID_MAX, or
 *		  @ref ZWAVE_NODE_ID_LR_MIN up to @ref ZWAVE_NODE_ID_LR_MAX.
 * @retval 0 Done.
 * @retval -EINVAL Reserved NodeID.
 */
int zwave_mac_set_address(struct zwave_mac *mac, uint32_t home_id, uint16_t node_id);

/**
 * @brief Set macPromiscuousMode (G.9959 Table 8-20): accept every frame.
 *
 * Frames addressed to this node on its HomeID are still acknowledged.
 *
 * @param mac The MAC.
 * @param on Whether to accept every frame.
 */
void zwave_mac_set_promiscuous(struct zwave_mac *mac, bool on);

/**
 * @brief Acknowledge singlecasts to this NodeID on every HomeID: an included node in learn mode
 *	  takes an Assign IDs Command of a foreign controller (5006 clause 4.5.5.2).
 *
 * @param mac The MAC.
 * @param on Whether to.
 */
void zwave_mac_set_ack_any_home(struct zwave_mac *mac, bool on);

/**
 * @brief Make this a frequently listening (FL) node; the MAC must be stopped.
 *
 * Sent frames then tell which beam wakes this node (G.9959 Tables 8-14a and 8-14b).
 *
 * @param mac The MAC.
 * @param interval_ms @ref ZWAVE_MAC_FL_250MS, @ref ZWAVE_MAC_FL_1000MS or 0 for an always
 *		      listening node.
 * @retval 0 Done.
 * @retval -EINVAL Another interval.
 * @retval -EBUSY Started.
 */
int zwave_mac_set_fl(struct zwave_mac *mac, uint16_t interval_ms);

/**
 * @brief Set macLRenableFLBroadcast (5009 Table 6.34): whether a sleeping FL node takes a beam to
 *	  all nodes in Long Range. Not until set.
 *
 * @param mac The MAC.
 * @param on Whether to.
 */
void zwave_mac_set_lr_fl_broadcast(struct zwave_mac *mac, bool on);

/**
 * @brief Make the node one that sleeps with its radio off, which no beam wakes: a Reporting
 * Sleeping End Node (5046 clause 8.4.7). Call before @ref zwave_mac_start.
 *
 * @param mac The MAC.
 * @param on Whether it is.
 */
void zwave_mac_set_sleeping(struct zwave_mac *mac, bool on);

/**
 * @brief Keep a sleeping or FL node awake for some time from now, whatever it sends and
 * receives meanwhile. A later call replaces the time.
 *
 * @param mac The MAC.
 * @param ms How long, at most 60 s; 0 lets it sleep at once, if @ref zwave_mac_allow_sleep
 *	     allows it.
 */
void zwave_mac_stay_awake(struct zwave_mac *mac, uint32_t ms);

/**
 * @brief Let an FL node turn its radio off between beam checks, or a sleeping node turn it off.
 *
 * It does so once nothing was sent or received for 2 s (5046 clause 8.4.8), and wakes up to
 * send. Does nothing on an always listening node.
 *
 * @param mac The MAC.
 * @param allow Whether to sleep; if false, a sleeping radio is turned on.
 */
void zwave_mac_allow_sleep(struct zwave_mac *mac, bool allow);

/**
 * @brief Turn the receiver on (macRxOnWhenIdle TRUE).
 *
 * Does nothing if the MAC is already started.
 *
 * @param mac The MAC.
 * @return 0, or the error of @ref zwave_radio_start.
 */
int zwave_mac_start(struct zwave_mac *mac);

/**
 * @brief Turn the radio off.
 *
 * @param mac The MAC.
 * @return 0, or the error of @ref zwave_radio_stop.
 */
int zwave_mac_stop(struct zwave_mac *mac);

/**
 * @brief Send an MSDU and wait for the result (MD-DATA.request and .confirm).
 *
 * @param mac The MAC; started.
 * @param tx The request.
 * @retval 0 SUCCESS: sent, and acknowledged if asked or if @c next_hop is set.
 * @retval -ETIMEDOUT NO_ACK: no ACK after aMacMaxFrameRetries retransmissions.
 * @retval -EBUSY NO_CCA: the channel stayed busy for macCCARetryDuration.
 * @retval -EMSGSIZE FRAME_TOO_LONG: longer than aMacMaxMSDUSizeX.
 * @retval -EINVAL INVALID_PARAMETER.
 * @retval -ENETDOWN The MAC is stopped.
 * @retval -EIO The radio failed.
 */
int zwave_mac_send(struct zwave_mac *mac, const struct zwave_mac_tx *tx);

/**
 * @brief Tell that the frame being sent to a @c next_hop was heard on its way: the silent
 *	  acknowledgement (5006 clause 4.5.1.3). Call it in the receive callback.
 *
 * @param mac The MAC.
 */
void zwave_mac_silent_ack(struct zwave_mac *mac);

/**
 * @brief Acknowledge a routed frame that is for another node and asks for no ACK: the last
 *	  repeater before an FL node does (5006 clause 4.5.1.3).
 *
 * @param mac The MAC; started.
 * @param frame The received frame.
 */
void zwave_mac_ack(struct zwave_mac *mac, const struct zwave_mac_frame *frame);

/**
 * @brief Encode an MPDU, without FCS, in the format its @c ch3 or @p rate tells.
 *
 * The Length field counts the FCS the radio appends at @p rate.
 *
 * @param frame The frame; @c channel and @c rssi_dbm are ignored, a non-NULL @c mcast_mask
 *		makes it multicast.
 * @param rate Data rate it will be sent at.
 * @param buf Output buffer.
 * @param size Size of @p buf.
 * @return Length of the PSDU without FCS, or -EMSGSIZE if longer than aMacMaxMSDUSizeX or
 *	   @p size.
 */
int zwave_mac_encode(const struct zwave_mac_frame *frame, enum zwave_radio_rate rate, uint8_t *buf,
		     size_t size);

/**
 * @brief Decode an MPDU received without FCS.
 *
 * Applies the length checks of G.9959 clause 8.1.5.1.3.1. A header extension of Long Range, all
 * types of which are reserved, is skipped (5009 clause 6.3.5).
 *
 * @param psdu The PSDU without FCS.
 * @param len Its length.
 * @param rate Data rate it came at.
 * @param ch3 Whether the frequency plan has channel configuration 3.
 * @param frame Filled in; its pointers point into @p psdu.
 * @retval 0 Done.
 * @retval -EBADMSG Malformed or bad length.
 */
int zwave_mac_decode(const uint8_t *psdu, uint8_t len, enum zwave_radio_rate rate, bool ch3,
		     struct zwave_mac_frame *frame);

/**
 * @brief Whether a multicast frame addresses @p node_id (G.9959 clause 8.1.3.6.1).
 *
 * @param frame A decoded multicast frame.
 * @param node_id NodeID.
 * @return true if its bit is set.
 */
bool zwave_mac_mcast_has(const struct zwave_mac_frame *frame, uint16_t node_id);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ZWAVE_MAC_H_ */
