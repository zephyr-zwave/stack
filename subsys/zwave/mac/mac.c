/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave MAC: transmission with CCA, ACK and retransmission, and receive filtering
 *	  (G.9959 clause 8.1.5, with errata 5004 clause 3.3; 5009 clause 6.5 for Long Range).
 */

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/mac.h>

#include "mac_internal.h"

LOG_MODULE_REGISTER(zwave_mac, CONFIG_ZWAVE_MAC_LOG_LEVEL);

/** aPhyTurnaroundTimeRXTX, in µs (G.9959 Table 7-27). */
#define TURNAROUND_US 1000

/** aMacMaxFrameRetries (G.9959 Table 8-18). */
#define MAX_FRAME_RETRIES 2

/** aMacMinRetransmitDelay, in ms (G.9959 Table 8-19); the backoff is above it. */
#define MIN_RETRANSMIT_DELAY_MS 10

/** aMacMaxRetransmitDelay, in ms (G.9959 Table 8-19); the backoff is below it. */
#define MAX_RETRANSMIT_DELAY_MS 40

/** macCCARetryDuration default, in ms (G.9959 Table 8-20). */
#define CCA_RETRY_DURATION_MS 1100
/**
 * How long a channel is busy before a frame takes another one, in ms: longer than a frame and its
 * ACK, as a node that receives those hears no other channel. Not from the specifications.
 */
#define CHANNEL_BUSY_MS       100

/* Longer than a retransmission takes to follow, also with a beam before it. */
#define DUPLICATE_MS 2000

/** aMacLRMaxFrameRetriesSecondary: retries on the other channel, after the usual ones (5009). */
#define LR_MAX_FRAME_RETRIES_SECONDARY 1
/** aMacLRMinCCARetryDuration, in ms, which is also the default of macLRCCARetryDuration. */
#define LR_CCA_RETRY_DURATION_MS       110
/** aMacLRBroadcastFLAckWait: longest delay of the ACK to a beam to all nodes, in ms. */
#define LR_BROADCAST_ACK_DELAY_MS      10
/** Channels of a plan with Long Range only: A and B. */
#define LR_CHANNELS                    2

/**
 * Signal a frame of Long Range is to arrive with, above the noise the receiver tells or, if that is
 * lower or unknown, above @ref LR_SENSITIVITY_DBM. It is for fading and interference; 5009 clause
 * 6.5.1.2.1 wants a robust link and gives no value.
 */
#define LR_MARGIN_DB          20
/** Sensitivity every receiver of Long Range has, in dBm (5009 clause 5.2). */
#define LR_SENSITIVITY_DBM    (-102)
/** The lowest power every transmitter of Long Range has, in dBm (5009 clause 5.2). */
#define LR_TX_POWER_MIN_DBM   (-10)
/** Powers a frame of Long Range may tell, in dBm (5009 Table 6.25). */
#define LR_TX_POWER_FIELD_MIN (-100)
#define LR_TX_POWER_FIELD_MAX 35
/** Loss of the path to a node that was not heard yet. */
#define LR_LOSS_UNKNOWN       INT16_MAX

/** Time between measurements of the noise, in ms. */
#define NOISE_PERIOD_MS 1000
/** How the average noise is stored: in 1/16 dB. */
#define NOISE_SCALE     16
/** Weight of a new measurement in the average: 1/8. */
#define NOISE_WEIGHT    8
/** No average or measurement yet, in either unit. */
#define NOISE_NONE      INT8_MAX

/** Sequence numbers in channel configurations 1 and 2: 0x1..0xF (G.9959 clause 8.1.3.3.7). */
#define SEQ_MIN        0x1
/** Highest sequence number in channel configurations 1 and 2; 3 has a whole octet. */
#define SEQ_MAX        0xF
/** Sequence number a legacy node may put in any ACK (G.9959 clause 8.1.3.3.7). */
#define SEQ_LEGACY_ACK 0x0

/** The frequency plan until @ref zwave_mac_set_region. */
#define DEFAULT_REGION                                                                                                               \
	(IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_ANZ)                                                                                     \
		 ? ZWAVE_RADIO_REGION_ANZ                                                                                            \
		 : (IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_CN)                                                                           \
			    ? ZWAVE_RADIO_REGION_CN                                                                                  \
			    : (IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_HK)                                                                \
				       ? ZWAVE_RADIO_REGION_HK                                                                       \
				       : (IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_IL)                                                     \
						  ? ZWAVE_RADIO_REGION_IL                                                            \
						  : (IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_IN)                                          \
							     ? ZWAVE_RADIO_REGION_IN                                                 \
							     : (IS_ENABLED(                                                          \
									CONFIG_ZWAVE_MAC_REGION_JP)                                  \
									? ZWAVE_RADIO_REGION_JP                                      \
									: (IS_ENABLED(                                               \
										   CONFIG_ZWAVE_MAC_REGION_KR)                       \
										   ? ZWAVE_RADIO_REGION_KR                           \
										   : (IS_ENABLED(                                    \
											      CONFIG_ZWAVE_MAC_REGION_RU)            \
											      ? ZWAVE_RADIO_REGION_RU                \
											      : (IS_ENABLED(                         \
													 CONFIG_ZWAVE_MAC_REGION_US) \
													 ? ZWAVE_RADIO_REGION_US     \
													 : ZWAVE_RADIO_REGION_EU)))))))))

/** NOP Power, which the MAC looks for to choose the power of the ACK: command class... */
#define PROTOCOL_CC       0x01
/** ...and command. */
#define NOP_POWER         0x18
/** Offset of its Tx Power Register octet. */
#define NOP_POWER_REG     2
/** Offset of its Tx Power Dampening octet, which older nodes leave out. */
#define NOP_POWER_DAMPING 3

/** How long an FL node stays awake after communicating, in ms (5046 clause 8.4.8). */
#define FL_AWAKE_MS   2000
/** Longest a node is kept awake ahead, in ms. */
#define AWAKE_MAX_MS  60000
/** How long until a sleeping node tries again to start its radio, in ms. */
#define WAKE_RETRY_MS 100

/** Recommended length of the beam that wakes a 1000 ms FL node, in ms... */
#define BEAM_LONG_MS  1100
/** ...and a 250 ms one (G.9959 clause 8.1.3.10). */
#define BEAM_SHORT_MS 275

/** Length of a fragment of a fragmented beam, in ms: 110 to 115 (G.9959 clause 8.1.3.11). */
#define FRAGMENT_MS        113
/** Time from the start of a fragment to that of the next, in ms: 190 to 200. */
#define FRAGMENT_PERIOD_MS 195
/** Fragments in a beam. */
#define FRAGMENT_COUNT     (ZWAVE_MAC_FRAGMENTED_BEAM_MS / FRAGMENT_PERIOD_MS)
BUILD_ASSERT(ZWAVE_MAC_FRAGMENTED_BEAM_MS % FRAGMENT_PERIOD_MS == 0);

/**
 * Longest time between the beam checks of an FL node in channel configuration 3, in ms. At
 * 1000 ms, about five periods, one check after the other could fall between two fragments. The
 * longest interval G.9959 clause 8.1.3.11 names.
 */
#define FRAGMENTED_CHECK_MS 900

/** Longest delay of the ACK to a fragment without this network's HomeID hash, in ms. */
#define NO_HASH_ACK_DELAY_MS 50

/**
 * How long the next repeater may take to repeat a frame, in ms, besides the air time: its network
 * layer's thread and its CCA. No clause gives a value.
 */
#define SILENT_ACK_WAIT_MS 40

/** PHY and MAC overhead of a frame, in octets, at most: preamble, start of frame and FCS. */
#define FRAME_OVERHEAD 43

/** Beaming information of a 250 ms FL node: short continuous beam (G.9959 Table 8-14a). */
#define BEAM_INFO_SHORT      0x1
/** Beaming information of a 1000 ms FL node: long continuous beam. */
#define BEAM_INFO_LONG       0x2
/** Beaming information of an FL node in channel configuration 3 (G.9959 Table 8-14b). */
#define BEAM_INFO_FRAGMENTED 0x4

/** Values in place of the HomeID hash that mark a beam without one (G.9959 8.1.3.10). */
static const uint8_t no_hash[] = {0x0A, 0x4A, 0x55};

/** HomeID hash seed (G.9959 clause 8.1.3.10). */
#define HASH_SEED 0xFF

/** aMacTransferAckTimeTX for channel configurations 1 and 2, in bits (G.9959 Table 8-19),
 * and for Long Range (5009 Table 6.33). */
static const uint16_t ack_bits[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = 168,
	[ZWAVE_RADIO_RATE_R2] = 248,
	[ZWAVE_RADIO_RATE_R3] = 416,
	[ZWAVE_RADIO_RATE_LR1] = 448,
};

/** aMacTransferAckTimeTX for channel configuration 3, in bits (G.9959 Table 8-19). */
#define CH3_ACK_BITS 296

/** Bit rate of each data rate, in bit/s (G.9959 Table 7-2). */
static const uint32_t bit_rates[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = 9600,
	[ZWAVE_RADIO_RATE_R2] = 40000,
	[ZWAVE_RADIO_RATE_R3] = 100000,
	[ZWAVE_RADIO_RATE_LR1] = 100000,
};

/**
 * @brief How long to wait for an ACK: aMacMinAckWaitDuration (G.9959 Table 8-18) plus the
 *	  margin for the peer's software ACK path.
 *
 * @param mac The MAC.
 * @param rate Data rate of the MPDU.
 * @return Wait time.
 */
static k_timeout_t ack_wait(const struct zwave_mac *mac, enum zwave_radio_rate rate)
{
	const uint32_t bits = zwave_mac_ch3(mac) ? CH3_ACK_BITS : ack_bits[rate];

	return K_USEC(TURNAROUND_US + bits * USEC_PER_SEC / bit_rates[rate] +
		      CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US);
}

/** How long to wait for the next repeater to repeat a PSDU of @p len octets. */
static k_timeout_t silent_ack_wait(enum zwave_radio_rate rate, uint8_t len)
{
	return K_MSEC(SILENT_ACK_WAIT_MS +
		      (len + FRAME_OVERHEAD) * BITS_PER_BYTE * MSEC_PER_SEC / bit_rates[rate]);
}

/**
 * @brief A random backoff strictly between aMacMinRetransmitDelay and aMacMaxRetransmitDelay.
 *
 * @param pause_ms Added to it: the pause of the region after a transmission, for two nodes whose
 *		   frames collided not to send again at the end of it, both at once.
 * @return The time.
 */
static k_timeout_t backoff(uint8_t pause_ms)
{
	return K_MSEC(pause_ms + MIN_RETRANSMIT_DELAY_MS + 1 +
		      sys_rand32_get() % (MAX_RETRANSMIT_DELAY_MS - MIN_RETRANSMIT_DELAY_MS - 1));
}

/** What nothing is known of yet. */
static const struct zwave_mac_tx_info no_ack = {
	.ack_rssi_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	.noise_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	.ack_power_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	.acked_rssi_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	.ack_noise_dbm = ZWAVE_MAC_DBM_UNKNOWN,
};

/** The transmit power @p damping_db below the normal or low one, in dBm. */
static int8_t damped_power(const struct zwave_mac *mac, bool lr, bool low_power, uint8_t damping_db)
{
	const int8_t normal = lr ? mac->lr_power_dbm : mac->normal_power_dbm;

	return (low_power ? CONFIG_ZWAVE_MAC_TX_POWER_LOW_DBM : normal) - damping_db;
}

/** Set the transmit power, if it is another. */
static void set_power(struct zwave_mac *mac, int8_t dbm)
{
	if (dbm != mac->tx_power_dbm && zwave_radio_set_tx_power(mac->radio, dbm) == 0) {
		mac->tx_power_dbm = dbm;
	}
}

/** Loss of the path to a node of Long Range, in dB, or @ref LR_LOSS_UNKNOWN. */
static int16_t lr_loss(const struct zwave_mac *mac, uint16_t node_id)
{
	return node_id == mac->lr_peer ? mac->lr_loss_db : LR_LOSS_UNKNOWN;
}

/**
 * @brief The least power that reaches a node of Long Range with a margin (5009 clause 6.5.1.2.1).
 *
 * @param mac The MAC.
 * @param node_id The node.
 * @param max_dbm The most to use, and what to use when nothing is known of the node.
 * @return Power, in dBm.
 */
static int8_t lr_power(const struct zwave_mac *mac, uint16_t node_id, int8_t max_dbm)
{
	const int16_t loss = lr_loss(mac, node_id);
	int noise = LR_SENSITIVITY_DBM;

	if (loss == LR_LOSS_UNKNOWN) {
		return max_dbm;
	}
	if (mac->lr_peer_noise_dbm != ZWAVE_MAC_DBM_UNKNOWN) {
		noise = MAX(noise, mac->lr_peer_noise_dbm);
	}

	return CLAMP(noise + LR_MARGIN_DB + loss, MIN(LR_TX_POWER_MIN_DBM, max_dbm), max_dbm);
}

/**
 * @brief Learn the loss of the path and the noise at the other end from a frame of Long Range.
 *
 * One that came again tells that the ACK to it did not arrive: the power to use is unknown again.
 * shortcut: only the last node is remembered, enough for an end node, whose only peer is the
 * controller; keep a table for a controller with more than one node.
 *
 * @param mac The MAC.
 * @param f The frame, sent to this node.
 */
static void lr_learn(struct zwave_mac *mac, const struct zwave_mac_frame *f)
{
	const bool ack = f->header_type == ZWAVE_MAC_HDR_ACK;
	const bool again = !ack && f->src == mac->lr_peer && f->seq == mac->lr_peer_seq;

	mac->lr_peer = f->src;
	mac->lr_peer_noise_dbm = f->noise_dbm;
	if (ack && f->acked_rssi_dbm != ZWAVE_MAC_DBM_UNKNOWN) {
		mac->lr_loss_db = mac->tx_power_dbm - f->acked_rssi_dbm;
	} else if (again ||
		   !IN_RANGE(f->tx_power_dbm, LR_TX_POWER_FIELD_MIN, LR_TX_POWER_FIELD_MAX)) {
		mac->lr_loss_db = LR_LOSS_UNKNOWN;
	} else {
		mac->lr_loss_db = f->tx_power_dbm - f->rssi_dbm;
	}
	if (!ack) {
		mac->lr_peer_seq = f->seq;
	}
}

/** The average noise on a channel, in dBm, as a frame of Long Range tells it. */
static int8_t lr_noise(const struct zwave_mac *mac, uint8_t channel)
{
	return mac->lr_noise[channel] == NOISE_NONE ? ZWAVE_MAC_DBM_UNKNOWN
						    : mac->lr_noise[channel] / NOISE_SCALE;
}

/** The first channel of a plan with Long Range, or @ref ZWAVE_RADIO_MAX_CHANNELS if none. */
static uint8_t lr_first_channel(const struct zwave_mac *mac)
{
	uint8_t ch = 0;

	while (ch < ZWAVE_RADIO_MAX_CHANNELS &&
	       (zwave_radio_region_channel(mac->region, ch)->rates & BIT(ZWAVE_RADIO_RATE_LR1)) ==
		       0) {
		ch++;
	}

	return ch;
}

/** The channel to use in Long Range: the primary one, or the other (5009 clause 6.5.1.4). */
static uint8_t lr_channel(const struct zwave_mac *mac, bool secondary)
{
	return zwave_mac_region_lr(mac->region) ? mac->lr_primary ^ secondary
						: lr_first_channel(mac);
}

/** Start to measure the noise on a plan with Long Range, once the receiver is on. */
static void lr_measure(struct zwave_mac *mac)
{
	if (lr_first_channel(mac) != ZWAVE_RADIO_MAX_CHANNELS) {
		k_work_reschedule(&mac->noise_work, K_MSEC(1));
	}
}

/**
 * @brief Measure the noise on the channels of Long Range, for the average that its frames tell
 *	  (5009 clause 6.3.1.7), until the radio is off.
 *
 * It must not have a frame of Long Range in it: a measurement counts only if none came until the
 * next one.
 */
static void noise_work_fn(struct k_work *work)
{
	struct zwave_mac *mac =
		CONTAINER_OF(k_work_delayable_from_work(work), struct zwave_mac, noise_work);
	const bool quiet = !mac->lr_heard;

	if (!mac->started || mac->asleep) {
		return;
	}
	mac->lr_heard = false;
	for (uint8_t ch = lr_first_channel(mac);
	     ch < (zwave_mac_region_lr(mac->region) ? LR_CHANNELS : ZWAVE_RADIO_MAX_CHANNELS);
	     ch++) {
		const int8_t last = mac->lr_noise_sample[ch];
		int16_t *avg = &mac->lr_noise[ch];

		if (quiet && last != NOISE_NONE) {
			*avg = *avg == NOISE_NONE
				       ? last * NOISE_SCALE
				       : *avg + (last * NOISE_SCALE - *avg) / NOISE_WEIGHT;
		}
		if (zwave_radio_get_rssi(mac->radio, ch, &mac->lr_noise_sample[ch]) != 0) {
			mac->lr_noise_sample[ch] = NOISE_NONE;
		}
	}
	k_work_reschedule(&mac->noise_work, K_MSEC(NOISE_PERIOD_MS));
}

/**
 * @brief Transmit an encoded MPDU at the power its Low power bit asks for.
 *
 * @param mac The MAC.
 * @param channel Channel.
 * @param rate Data rate.
 * @param psdu The PSDU without FCS.
 * @param len Its length.
 * @param low_power Whether to use aMacTxPhyPowerLevelLow.
 * @param damping_db How far below that power to stay.
 * @param flags Radio transmit flags.
 * @return The result of @ref zwave_radio_tx.
 */
static int radio_tx(struct zwave_mac *mac, uint8_t channel, enum zwave_radio_rate rate,
		    const uint8_t *psdu, uint8_t len, bool low_power, uint8_t damping_db,
		    uint32_t flags)
{
	set_power(mac, damped_power(mac, rate == ZWAVE_RADIO_RATE_LR1, low_power, damping_db));

	return zwave_radio_tx(mac->radio, channel, rate, psdu, len, flags);
}

/** Beaming information of this node (G.9959 Tables 8-14a and 8-14b). */
static uint8_t beam_info(const struct zwave_mac *mac)
{
	if (zwave_mac_ch3(mac) && mac->fl_interval_ms != 0) {
		return BEAM_INFO_FRAGMENTED;
	}
	switch (mac->fl_interval_ms) {
	case ZWAVE_MAC_FL_250MS:
		return BEAM_INFO_SHORT;
	case ZWAVE_MAC_FL_1000MS:
		return BEAM_INFO_LONG;
	default:
		return 0;
	}
}

/** Whether the radio of the node is ever off: an FL node's, or a sleeping one's. */
static bool sleeps(const struct zwave_mac *mac)
{
	return mac->fl_interval_ms != 0 || mac->sleeping;
}

/** Keep a started node that sleeps awake for @p ms from now, or as long as it is held. */
static void stay_awake_for(struct zwave_mac *mac, uint32_t ms)
{
	/* Stopped, nothing may be scheduled: the MAC may be initialized again. */
	if (mac->started && sleeps(mac)) {
		const uint32_t now = k_uptime_get_32();
		/* Far from now, the end is one of long ago that the clock came round to. */
		const uint32_t held = (uint32_t)atomic_get(&mac->held_until) - now;

		ms = held > AWAKE_MAX_MS ? ms : MAX(ms, held);
		atomic_set(&mac->awake_until, (atomic_val_t)(now + ms));
		k_work_reschedule(&mac->fl_work, K_MSEC(ms));
	}
}

/** Keep it awake for @ref FL_AWAKE_MS. */
static void stay_awake(struct zwave_mac *mac)
{
	stay_awake_for(mac, FL_AWAKE_MS);
}

/**
 * @brief How far to reduce the power of the ACK to a frame.
 *
 * NOP Power asks for it (5006 clause 4.3.2.24): in its Tx Power Dampening, or when that is
 * missing in its older Tx Power Register octet.
 *
 * @param rx The received MPDU.
 * @return Reduction in dB, 0 for every other frame and for reserved values.
 */
static uint8_t ack_damping(const struct zwave_mac_frame *rx)
{
	/** Tx Power Register values for 0, 1, 2... dB (5006 Table 4.60). */
	static const uint8_t reg[] = {0xF0, 0xC8, 0xA7, 0x91, 0x77, 0x67, 0x60, 0x46,
				      0x38, 0x35, 0x32, 0x30, 0x24, 0x22, 0x20};
	const uint8_t *p = rx->payload;

	if (rx->routed || rx->payload_len < NOP_POWER_REG + 1 || p[0] != PROTOCOL_CC ||
	    p[1] != NOP_POWER) {
		return 0;
	}
	if (rx->payload_len > NOP_POWER_DAMPING) {
		return p[NOP_POWER_DAMPING] < ARRAY_SIZE(reg) ? p[NOP_POWER_DAMPING] : 0;
	}
	for (uint8_t db = 0; db < ARRAY_SIZE(reg); db++) {
		if (reg[db] == p[NOP_POWER_REG]) {
			return db;
		}
	}

	return 0;
}

/**
 * @brief Acknowledge a singlecast MPDU (G.9959 clause 8.1.5.1.4.2).
 *
 * The radio leaves at least aPhyTurnaroundTimeRXTX between receiving and transmitting.
 *
 * @param mac The MAC.
 * @param rx The received MPDU.
 */
static void send_ack(struct zwave_mac *mac, const struct zwave_mac_frame *rx)
{
	const bool lr = rx->rate == ZWAVE_RADIO_RATE_LR1;
	const int8_t lr_dbm = lr_power(mac, rx->src, mac->lr_power_dbm);
	const struct zwave_mac_frame ack = {
		.ch3 = rx->ch3,
		.home_id = mac->home_id,
		.src = mac->node_id,
		/* A routed frame came from a repeater, which is the one that waits. */
		.dst = IS_ENABLED(CONFIG_ZWAVE_NWK) && !lr ? zwave_nwk_transmitter(rx) : rx->src,
		.header_type = ZWAVE_MAC_HDR_ACK,
		.low_power = rx->low_power,
		.beam_info = beam_info(mac),
		.seq = rx->seq,
		.noise_dbm = lr_noise(mac, rx->channel),
		.tx_power_dbm = lr_dbm,
		.acked_rssi_dbm = rx->rssi_dbm,
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len = zwave_mac_encode(&ack, rx->rate, buf, sizeof(buf));
	int ret;

	if (lr) {
		set_power(mac, lr_dbm);
		ret = zwave_radio_tx(mac->radio, rx->channel, rx->rate, buf, len, 0);
	} else {
		ret = radio_tx(mac, rx->channel, rx->rate, buf, len, rx->low_power, ack_damping(rx),
			       0);
	}
	if (ret != 0) {
		LOG_WRN("ACK to %u failed: %d", ack.dst, ret);
	}
}

/**
 * @brief Whether an ACK is the one the pending transmission waits for (G.9959 clauses
 *	  8.1.3.3.7 and 8.1.5.1.4.3), or answers the beam being sent (8.1.3.11).
 *
 * A beam frame has neither its sender nor a sequence number, so the ACK to it tells nothing by
 * them.
 *
 * @param mac The MAC.
 * @param f The received ACK MPDU.
 * @return true if it matches.
 */
static bool ack_matches(struct zwave_mac *mac, const struct zwave_mac_frame *f)
{
	return (f->home_id == mac->ack_home_id[0] || f->home_id == mac->ack_home_id[1]) &&
	       f->src == mac->ack_src &&
	       (mac->ack_beam || (f->dst == mac->ack_dst &&
				  (f->seq == mac->ack_seq || (f->seq == SEQ_LEGACY_ACK && !f->ch3 &&
							      f->rate != ZWAVE_RADIO_RATE_LR1))));
}

void zwave_mac_ack(struct zwave_mac *mac, const struct zwave_mac_frame *frame)
{
	send_ack(mac, frame);
}

void zwave_mac_silent_ack(struct zwave_mac *mac)
{
	if (atomic_cas(&mac->ack_wanted, true, false)) {
		k_sem_give(&mac->ack_sem);
	}
}

/**
 * Whether @p f is the singlecast taken last, sent again because its ACK got lost (5007 clause
 * 3.31). The same payload too: a new frame may come with the number of an old one.
 *
 * shortcut: one frame is remembered, so a retransmission is taken again if another node's frame
 * came in between; keep one per source if that is seen.
 */
static bool is_duplicate(struct zwave_mac *mac, const struct zwave_mac_frame *f)
{
	const int64_t now = k_uptime_get();
	const bool again = now < mac->rx_dup_until && f->home_id == mac->rx_home_id &&
			   f->src == mac->rx_src && f->seq == mac->rx_seq &&
			   f->payload_len == mac->rx_len &&
			   memcmp(f->payload, mac->rx_payload, f->payload_len) == 0;

	mac->rx_dup_until = now + DUPLICATE_MS;
	mac->rx_home_id = f->home_id;
	mac->rx_src = f->src;
	mac->rx_seq = f->seq;
	mac->rx_len = f->payload_len;
	memcpy(mac->rx_payload, f->payload, f->payload_len);

	return again;
}

/** Radio receive callback: filter, acknowledge and pass up (G.9959 clause 8.1.5.1.3). */
static void radio_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx,
		     void *user_data)
{
	struct zwave_mac *mac = user_data;
	const bool lr = rx->rate == ZWAVE_RADIO_RATE_LR1;
	struct zwave_mac_frame f;
	bool for_us;

	ARG_UNUSED(dev);

	if (zwave_mac_decode(rx->psdu, rx->len, rx->rate, zwave_mac_ch3(mac), &f) != 0) {
		return;
	}
	f.channel = rx->channel;
	f.rssi_dbm = rx->rssi_dbm;

	if (lr) {
		mac->lr_heard = true;
		if (f.src > ZWAVE_NODE_ID_LR_VIRTUAL_MAX && !mac->promiscuous) {
			/* Reserved (5007 clause 3.13). */
			return;
		}
		if (f.home_id == mac->home_id && f.dst == mac->node_id) {
			mac->lr_primary = f.channel;
			lr_learn(mac, &f);
		}
	}

	if (IS_ENABLED(CONFIG_ZWAVE_NWK_TEST_LINK_CUT) && zwave_nwk_test_link_is_cut(&f)) {
		return;
	}

	if (f.header_type == ZWAVE_MAC_HDR_ACK && ack_matches(mac, &f) &&
	    atomic_cas(&mac->ack_wanted, true, false)) {
		mac->ack_info = no_ack;
		mac->ack_info.ack_channel = f.channel;
		mac->ack_info.ack_rssi_dbm = f.rssi_dbm;
		if (lr) {
			mac->ack_info.ack_power_dbm = f.tx_power_dbm;
			mac->ack_info.acked_rssi_dbm = f.acked_rssi_dbm;
			mac->ack_info.ack_noise_dbm = f.noise_dbm;
		}
		stay_awake(mac);
		k_sem_give(&mac->ack_sem);
	}

	if (f.header_type == ZWAVE_MAC_HDR_MULTICAST) {
		for_us = zwave_mac_mcast_has(&f, mac->node_id);
	} else {
		for_us = f.dst == mac->node_id ||
			 f.dst == (lr ? ZWAVE_NODE_ID_LR_BROADCAST : ZWAVE_NODE_ID_BROADCAST);
	}
	for_us = for_us && f.home_id == mac->home_id && f.header_type != ZWAVE_MAC_HDR_ACK;

	if (for_us) {
		stay_awake(mac);
	}

	/*
	 * Acknowledge what is addressed to this node, also in promiscuous mode and with NodeID 0:
	 * a node in learn mode listens to every HomeID yet acknowledges its Assign IDs Command.
	 */
	if ((f.home_id == mac->home_id || mac->ack_any_home) &&
	    f.header_type == ZWAVE_MAC_HDR_SINGLECAST && f.ack_req && f.dst == mac->node_id &&
	    (!lr || f.src <= ZWAVE_NODE_ID_LR_VIRTUAL_MAX)) {
		send_ack(mac, &f);
	}

	/* Routed frames are the network layer's to tell apart. */
	if (for_us && f.header_type == ZWAVE_MAC_HDR_SINGLECAST && f.ack_req && !f.routed &&
	    f.dst == mac->node_id && is_duplicate(mac, &f)) {
		return;
	}

	/* Routed and Explore MPDUs go up to be repeated (G.9959 clause 8.1.3.3.5). */
	if (!mac->promiscuous && !for_us &&
	    !((f.routed || f.header_type == ZWAVE_MAC_HDR_EXPLORE) && f.home_id == mac->home_id &&
	      f.header_type != ZWAVE_MAC_HDR_ACK)) {
		return;
	}

	if (mac->cb != NULL) {
		mac->cb(mac, &f, mac->user_data);
	}
}

/** Whether @p hash is one of @ref no_hash. */
static bool is_no_hash(uint8_t hash)
{
	return memchr(no_hash, hash, sizeof(no_hash)) != NULL;
}

/** HomeID hash of a beam (G.9959 clause 8.1.3.10, 5009 clause 6.3.6.4). */
static uint8_t home_id_hash(uint32_t home_id, bool lr)
{
	uint8_t b[sizeof(home_id)];
	uint8_t hash = HASH_SEED;

	sys_put_be32(home_id, b);
	for (size_t i = 0; i < sizeof(b); i++) {
		hash ^= b[i];
	}

	return is_no_hash(hash) && !lr ? hash + 1 : hash;
}

/** Turn a sleeping radio on; with @c tx_lock held. */
static int wake(struct zwave_mac *mac)
{
	int ret = 0;

	if (mac->asleep) {
		ret = zwave_radio_start(mac->radio, radio_rx, mac);
		mac->asleep = ret != 0;
		if (ret == 0) {
			lr_measure(mac);
		}
	}

	return ret;
}

/** How often an FL node checks for a beam, in ms. */
static uint32_t check_interval_ms(const struct zwave_mac *mac)
{
	return zwave_mac_ch3(mac) || zwave_mac_region_lr(mac->region)
		       ? MIN(mac->fl_interval_ms, FRAGMENTED_CHECK_MS)
		       : mac->fl_interval_ms;
}

/**
 * @brief Turn the radio of an FL node on for the frame that follows a beam.
 *
 * In channel configuration 3 also acknowledge a fragment to this NodeID, for the sender to end
 * the beam (G.9959 clause 8.1.3.11). Not one to all nodes: errata 5004 clause 3.2 suggests to,
 * but 5011 clause 3.61 expects none. In Long Range one to all nodes is taken and acknowledged, or
 * neither, as @ref zwave_mac_set_lr_fl_broadcast says (5009 clause 6.3.7.1).
 *
 * @param mac The MAC, its radio off.
 * @param beam The beam it heard.
 */
static void wake_by_beam(struct zwave_mac *mac, const struct zwave_radio_beam *beam)
{
	const bool lr = zwave_mac_region_lr(mac->region);
	const bool ch3 = zwave_mac_ch3(mac);
	const bool to_all = lr && beam->node_id == ZWAVE_NODE_ID_LR_BROADCAST;
	const bool answer = (ch3 || lr) && (beam->node_id == mac->node_id || to_all);
	/*
	 * What to answer. The beam does not tell whom, but in Long Range there is only the
	 * controller. Without it senders listen on every channel.
	 */
	const struct zwave_mac_frame fragment = {
		.ch3 = ch3,
		.src = lr ? ZWAVE_NODE_ID_CONTROLLER : ZWAVE_NODE_ID_UNINIT,
		.channel = lr ? beam->channel : 0,
		.rate = lr ? ZWAVE_RADIO_RATE_LR1 : ZWAVE_RADIO_RATE_R3,
		.rssi_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	};

	if (to_all && !mac->lr_fl_broadcast) {
		return;
	}

	if (answer) {
		const k_timepoint_t end = sys_timepoint_calc(K_MSEC(FRAGMENT_MS));
		struct zwave_radio_beam next;

		/* The sender hears nothing before its fragment ends. */
		while (!sys_timepoint_expired(end) &&
		       zwave_radio_receive_beam(mac->radio, mac->node_id, &next) == 0) {
		}
		if (to_all) {
			k_msleep(sys_rand32_get() % (LR_BROADCAST_ACK_DELAY_MS + 1));
		} else if (is_no_hash(beam->home_id_hash) && !lr) {
			/* A node of another network may answer too. */
			k_msleep(sys_rand32_get() % (NO_HASH_ACK_DELAY_MS + 1));
		}
	}
	if (wake(mac) != 0) {
		return;
	}
	LOG_DBG("woken by a beam");
	/* If the ACK is lost, the frame comes only after the whole fragmented beam. */
	stay_awake_for(mac, FL_AWAKE_MS + (ch3 || lr ? ZWAVE_MAC_FRAGMENTED_BEAM_MS : 0));
	if (answer) {
		send_ack(mac, &fragment);
	}
}

/**
 * @brief Put a node to sleep, or have an FL node check for a beam.
 *
 * Runs on the radio's receive thread, so it must not wait for a sender, whose ACK arrives there.
 */
static void fl_work_fn(struct k_work *work)
{
	struct zwave_mac *mac =
		CONTAINER_OF(k_work_delayable_from_work(work), struct zwave_mac, fl_work);
	struct zwave_radio_beam beam;
	int32_t left = (int32_t)((uint32_t)atomic_get(&mac->awake_until) - k_uptime_get_32());
	const bool lr = zwave_mac_region_lr(mac->region);

	if (k_mutex_lock(&mac->tx_lock, K_NO_WAIT) != 0) {
		return; /* A sender: it reschedules this work when done. */
	}
	if (!mac->started) {
		goto out;
	}
	if (!mac->sleep_allowed) {
		if (wake(mac) != 0) {
			k_work_reschedule(
				&mac->fl_work,
				K_MSEC(mac->sleeping ? WAKE_RETRY_MS : check_interval_ms(mac)));
		}
		goto out;
	}
	if (!mac->asleep) {
		if (left > 0) {
			k_work_reschedule(&mac->fl_work, K_MSEC(left));
			goto out;
		}
		(void)zwave_radio_stop(mac->radio);
		mac->asleep = true;
	}
	if (mac->sleeping) {
		goto out;
	}
	/* Before the check, whose length would otherwise add to the interval. */
	k_work_reschedule(&mac->fl_work, K_MSEC(check_interval_ms(mac)));
	if (zwave_radio_receive_beam(mac->radio, mac->node_id, &beam) == 0 &&
	    ((is_no_hash(beam.home_id_hash) && !lr) ||
	     beam.home_id_hash == home_id_hash(mac->home_id, lr))) {
		wake_by_beam(mac, &beam);
	}
out:
	k_mutex_unlock(&mac->tx_lock);
}

int zwave_mac_init(struct zwave_mac *mac, const struct device *radio, zwave_mac_rx_cb_t cb,
		   void *user_data)
{
	if (!device_is_ready(radio)) {
		return -ENODEV;
	}

	*mac = (struct zwave_mac){
		.radio = radio,
		.cb = cb,
		.user_data = user_data,
		.region = DEFAULT_REGION,
		/* Unknown until the first transmission sets it. */
		.tx_power_dbm = INT8_MIN,
		.normal_power_dbm = CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM,
		.lr_power_dbm = CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM,
		.lr_loss_db = LR_LOSS_UNKNOWN,
		.lr_peer_seq = -1,
	};
	for (int ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS; ch++) {
		mac->lr_noise[ch] = NOISE_NONE;
		mac->lr_noise_sample[ch] = NOISE_NONE;
	}
	k_mutex_init(&mac->tx_lock);
	k_sem_init(&mac->ack_sem, 0, 1);
	k_work_init_delayable(&mac->fl_work, fl_work_fn);
	k_work_init_delayable(&mac->noise_work, noise_work_fn);

	return zwave_radio_set_region(radio, mac->region);
}

int zwave_mac_set_region(struct zwave_mac *mac, enum zwave_radio_region region)
{
	int ret;

	if (mac->started) {
		return -EBUSY;
	}

	ret = zwave_radio_set_region(mac->radio, region);
	if (ret == 0) {
		mac->region = region;
		mac->lr_primary = 0;
	}

	return ret;
}

void zwave_mac_set_tx_power(struct zwave_mac *mac, int8_t dbm)
{
	mac->normal_power_dbm = dbm;
}

void zwave_mac_set_lr_tx_power(struct zwave_mac *mac, int8_t dbm)
{
	mac->lr_power_dbm = dbm;
}

/** Turn the radio off after a frame if @ref zwave_mac_receive asked for it; @c tx_lock held. */
static int rest(struct zwave_mac *mac)
{
	int ret = 0;

	if (mac->rx_off && !mac->asleep) {
		ret = zwave_radio_stop(mac->radio);
		mac->asleep = ret == 0;
	}

	return ret;
}

int zwave_mac_receive(struct zwave_mac *mac, bool on)
{
	int ret = -ENETDOWN;

	k_mutex_lock(&mac->tx_lock, K_FOREVER);
	if (mac->started) {
		mac->rx_off = !on;
		ret = on ? wake(mac) : rest(mac);
	}
	k_mutex_unlock(&mac->tx_lock);

	return ret;
}

int zwave_mac_set_address(struct zwave_mac *mac, uint32_t home_id, uint16_t node_id)
{
	if (node_id > ZWAVE_NODE_ID_MAX &&
	    !IN_RANGE(node_id, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX)) {
		return -EINVAL;
	}
	mac->home_id = home_id;
	mac->node_id = node_id;

	return 0;
}

void zwave_mac_set_promiscuous(struct zwave_mac *mac, bool on)
{
	mac->promiscuous = on;
}

void zwave_mac_set_ack_any_home(struct zwave_mac *mac, bool on)
{
	mac->ack_any_home = on;
}

int zwave_mac_set_fl(struct zwave_mac *mac, uint16_t interval_ms)
{
	if (interval_ms != 0 && interval_ms != ZWAVE_MAC_FL_250MS &&
	    interval_ms != ZWAVE_MAC_FL_1000MS) {
		return -EINVAL;
	}
	if (mac->started) {
		return -EBUSY;
	}
	mac->fl_interval_ms = interval_ms;

	return 0;
}

void zwave_mac_set_sleeping(struct zwave_mac *mac, bool on)
{
	mac->sleeping = on;
}

void zwave_mac_stay_awake(struct zwave_mac *mac, uint32_t ms)
{
	ms = MIN(ms, AWAKE_MAX_MS);
	atomic_set(&mac->held_until, (atomic_val_t)(k_uptime_get_32() + ms));
	stay_awake_for(mac, ms);
}

void zwave_mac_set_lr_fl_broadcast(struct zwave_mac *mac, bool on)
{
	mac->lr_fl_broadcast = on;
}

void zwave_mac_allow_sleep(struct zwave_mac *mac, bool allow)
{
	mac->sleep_allowed = allow && sleeps(mac);
	if (allow) {
		stay_awake(mac);
	} else if (mac->started && sleeps(mac)) {
		k_work_reschedule(&mac->fl_work, K_NO_WAIT);
	}
}

int zwave_mac_start(struct zwave_mac *mac)
{
	int ret;

	if (mac->started) {
		return 0;
	}
	ret = zwave_radio_start(mac->radio, radio_rx, mac);

	if (ret == 0) {
		mac->started = true;
		stay_awake(mac);
		lr_measure(mac);
	}

	return ret;
}

int zwave_mac_stop(struct zwave_mac *mac)
{
	int ret;

	k_mutex_lock(&mac->tx_lock, K_FOREVER);
	mac->started = false;
	mac->asleep = false;
	mac->rx_off = false;
	(void)k_work_cancel_delayable(&mac->fl_work);
	(void)k_work_cancel_delayable(&mac->noise_work);
	ret = zwave_radio_stop(mac->radio);
	k_mutex_unlock(&mac->tx_lock);

	return ret;
}

/**
 * @brief Transmit after a clear CCA, trying again until macCCARetryDuration has passed
 *	  (G.9959 clause 8.1.5.1.1).
 *
 * In channel configuration 3 a frame takes any free channel once its own was busy for
 * @ref CHANNEL_BUSY_MS: all have the same rate and receivers listen on all (5011 clause 3.11).
 *
 * @param mac The MAC.
 * @param tx The request.
 * @param first The channel; in Long Range not that of the request.
 * @param dbm The power.
 * @param psdu The encoded MPDU, or NULL to send the continuous beam.
 * @param len Its length.
 * @param beam The beam.
 * @return 0, -EBUSY (NO_CCA) or the radio's error.
 */
static int tx_with_cca(struct zwave_mac *mac, const struct zwave_mac_tx *tx, uint8_t first,
		       int8_t dbm, const uint8_t *psdu, uint8_t len,
		       const struct zwave_radio_beam *beam)
{
	uint8_t channel = first;
	const int64_t start = k_uptime_get();
	const int64_t deadline =
		start + (tx->rate == ZWAVE_RADIO_RATE_LR1 ? LR_CCA_RETRY_DURATION_MS
							  : CCA_RETRY_DURATION_MS);
	uint8_t channels = 1;
	int ret;

	while (true) {
		/* An ACK to another node may have changed it. */
		set_power(mac, dbm);
		if (psdu != NULL) {
			ret = -EBUSY;
			for (uint8_t i = 0; i < channels && ret == -EBUSY; i++) {
				channel = (first + i) % ZWAVE_RADIO_MAX_CHANNELS;
				ret = zwave_radio_tx(mac->radio, channel, tx->rate, psdu, len,
						     ZWAVE_RADIO_TX_CCA);
			}
			if (tx->info != NULL) {
				tx->info->channel = channel;
				tx->info->power_dbm = dbm;
			}
		} else {
			ret = zwave_radio_tx_beam(mac->radio, first, beam,
						  tx->wake_up_ms == ZWAVE_MAC_FL_250MS
							  ? BEAM_SHORT_MS
							  : BEAM_LONG_MS);
		}
		if (ret != -EBUSY || k_uptime_get() >= deadline) {
			return ret;
		}
		k_sleep(backoff(0));
		if (zwave_mac_ch3(mac) && k_uptime_get() - start >= CHANNEL_BUSY_MS) {
			channels = ZWAVE_RADIO_MAX_CHANNELS;
		}
	}
}

/** Move a started MAC to another plan; with @c tx_lock held. */
static int beam_region(struct zwave_mac *mac, enum zwave_radio_region region)
{
	int ret = zwave_radio_stop(mac->radio);

	if (ret == 0) {
		ret = zwave_radio_set_region(mac->radio, region);
	}
	if (ret == 0) {
		mac->region = region;
		mac->lr_primary = 0;
		ret = zwave_radio_start(mac->radio, radio_rx, mac);
	}

	return ret;
}

/** The code in a beam of Long Range for a transmit power (5009 Table 6.31), rounded down. */
static uint8_t beam_power(int8_t dbm)
{
	static const int8_t codes[] = {-6, -2, 2,  6,  10, 13, 16, 19,
				       21, 23, 25, 26, 27, 28, 29, 30};
	uint8_t code = ARRAY_SIZE(codes) - 1;

	while (code > 0 && codes[code] > dbm) {
		code--;
	}

	return code;
}

/**
 * @brief Send a fragmented beam (G.9959 clause 8.1.3.11), until the node to wake answers it.
 *
 * Each fragment goes on the next channel. One whose channel is busy is left out: the node hears
 * another.
 *
 * In Long Range they go on both channels, of which a controller's plan has one (5007 clause 3.27):
 * it changes to the plan with both meanwhile, and hears nothing else.
 *
 * @param mac The MAC, with @c tx_lock held.
 * @param tx The request that needs the beam.
 * @param beam The beam.
 * @param home_id HomeID the answer comes on.
 * @return 0 if any fragment was sent, -EBUSY if none was, or the radio's error.
 */
static int tx_fragmented_beam(struct zwave_mac *mac, const struct zwave_mac_tx *tx,
			      const struct zwave_radio_beam *beam, uint32_t home_id)
{
	const bool lr = tx->rate == ZWAVE_RADIO_RATE_LR1;
	const uint8_t channels = lr ? LR_CHANNELS : ZWAVE_RADIO_MAX_CHANNELS;
	const enum zwave_radio_region region = mac->region;
	int ret = -EBUSY;

	if (lr && !zwave_mac_region_lr(region)) {
		ret = beam_region(mac, region == ZWAVE_RADIO_REGION_US_LR_A ||
						       region == ZWAVE_RADIO_REGION_US_LR_B
					       ? ZWAVE_RADIO_REGION_US_LR
					       : ZWAVE_RADIO_REGION_EU_LR);
		if (ret != 0) {
			(void)beam_region(mac, region);
			return ret;
		}
		ret = -EBUSY;
	}
	set_power(mac, damped_power(mac, lr, tx->low_power, tx->damping_db));
	mac->ack_src = tx->dst;
	mac->ack_home_id[0] = home_id;
	mac->ack_home_id[1] = home_id;
	mac->ack_beam = true;
	k_sem_reset(&mac->ack_sem);
	atomic_set(&mac->ack_wanted, true);
	for (uint8_t i = 0; i < FRAGMENT_COUNT; i++) {
		const k_timepoint_t next = sys_timepoint_calc(K_MSEC(FRAGMENT_PERIOD_MS));
		int err = -EBUSY;

		/*
		 * Long Range: a channel that is busy, or out of duty cycle as 864 MHz soon is,
		 * leaves its fragment to the other one. Without it, nodes miss half a beam. Else
		 * fragments keep to their turns, on different channels (5011 clause 3.50).
		 */
		for (uint8_t n = 0; n < (lr ? channels : 1) && err == -EBUSY; n++) {
			err = zwave_radio_tx_beam(mac->radio, (tx->channel + i + n) % channels,
						  beam, FRAGMENT_MS);
		}
		if (err != -EBUSY) {
			ret = err;
		}
		if ((err != 0 && err != -EBUSY) ||
		    k_sem_take(&mac->ack_sem, sys_timepoint_timeout(next)) == 0) {
			break;
		}
	}
	atomic_set(&mac->ack_wanted, false);
	mac->ack_beam = false;
	if (mac->region != region) {
		int err = beam_region(mac, region);

		ret = err != 0 ? err : ret;
	}

	return ret;
}

/** Whether a request for Long Range is one that it has (5009 clauses 6.3.1 to 6.3.4). */
static bool lr_tx_valid(const struct zwave_mac_tx *tx)
{
	const bool to_node = tx->dst <= ZWAVE_NODE_ID_CONTROLLER ||
			     IN_RANGE(tx->dst, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_VIRTUAL_MAX);

	return tx->mcast_mask == NULL && !tx->explore && !tx->routed &&
	       tx->next_hop == ZWAVE_NODE_ID_UNINIT && tx->payload_len != 0 &&
	       (to_node || (tx->dst == ZWAVE_NODE_ID_LR_BROADCAST && !tx->ack_req));
}

int zwave_mac_send(struct zwave_mac *mac, const struct zwave_mac_tx *tx)
{
	const bool lr = tx->rate == ZWAVE_RADIO_RATE_LR1;
	const int8_t max_dbm = damped_power(mac, lr, tx->low_power, tx->damping_db);
	struct zwave_mac_frame f = {
		.ch3 = zwave_mac_ch3(mac),
		.home_id = tx->home_id != 0 || tx->no_home ? tx->home_id : mac->home_id,
		.src = tx->keep_src ? tx->src : mac->node_id,
		.dst = tx->dst,
		.header_type = tx->explore              ? ZWAVE_MAC_HDR_EXPLORE
			       : tx->mcast_mask != NULL ? ZWAVE_MAC_HDR_MULTICAST
							: ZWAVE_MAC_HDR_SINGLECAST,
		.routed = tx->routed,
		.ack_req = tx->ack_req,
		.low_power = tx->low_power,
		.speed_modified = tx->speed_modified,
		/* A repeated frame is another node's. */
		.beam_info = tx->keep_src ? 0 : beam_info(mac),
		.seq = tx->seq,
		.mcast_mask = tx->mcast_mask,
		.payload = tx->payload,
		.payload_len = tx->payload_len,
		.noise_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	};
	const struct zwave_radio_beam beam = {
		.node_id = tx->dst,
		.home_id_hash = home_id_hash(f.home_id, lr),
		.tx_power = beam_power(max_dbm),
	};
	const uint8_t pause_ms = zwave_radio_region_access(mac->region)->pause_ms;
	const bool wait_ack = !tx->explore && (tx->ack_req || tx->next_hop != ZWAVE_NODE_ID_UNINIT);
	const int retries =
		MAX_FRAME_RETRIES +
		(lr && zwave_mac_region_lr(mac->region) ? LR_MAX_FRAME_RETRIES_SECONDARY : 0);
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	k_timeout_t wait;
	/* NodeID 0 or 0xEF is a joining node, addressed during inclusion (5006 4.5.4.1). */
	bool to_node = tx->mcast_mask == NULL &&
		       (tx->dst <= ZWAVE_NODE_ID_MAX || tx->dst == ZWAVE_NODE_ID_JOINING);
	int len;
	int ret;

	if (!mac->started) {
		return -ENETDOWN;
	}
	if (lr ? !lr_tx_valid(tx)
	       : (!f.ch3 && (tx->seq < SEQ_MIN || tx->seq > SEQ_MAX)) ||
			    tx->rate >= ZWAVE_RADIO_RATE_COUNT || (wait_ack && !to_node) ||
			    (tx->mcast_mask == NULL && !to_node &&
			     tx->dst != ZWAVE_NODE_ID_BROADCAST)) {
		return -EINVAL;
	}
	len = zwave_mac_encode(&f, tx->rate, psdu, sizeof(psdu));
	if (len < 0) {
		return len;
	}

	k_mutex_lock(&mac->tx_lock, K_FOREVER);
	mac->ack_info = no_ack;
	ret = mac->started ? wake(mac) : -ENETDOWN;
	if (ret != 0) {
		goto out;
	}
	if (tx->wake_up_ms != 0) {
		ret = f.ch3 || lr ? tx_fragmented_beam(mac, tx, &beam, f.home_id)
				  : tx_with_cca(mac, tx, tx->channel, max_dbm, NULL, 0, &beam);
		if (ret != 0) {
			goto out;
		}
	}
	wait = tx->ack_req ? ack_wait(mac, tx->rate) : silent_ack_wait(tx->rate, len);
	if (wait_ack) {
		mac->ack_src = tx->ack_req ? tx->dst : tx->next_hop;
		/* Also when it repeats another node's frame. */
		mac->ack_dst = mac->node_id;
		mac->ack_seq = tx->seq;
		mac->ack_home_id[0] = f.home_id;
		mac->ack_home_id[1] = tx->ack_home_id != 0 ? tx->ack_home_id : f.home_id;
		k_sem_reset(&mac->ack_sem);
		atomic_set(&mac->ack_wanted, true);
	}

	for (int attempt = 0; attempt <= retries; attempt++) {
		uint8_t channel = tx->channel;
		int8_t dbm = max_dbm;

		/* An ACK that arrives during the backoff still counts (errata 5004 3.3). */
		if (attempt > 0 && k_sem_take(&mac->ack_sem, backoff(pause_ms)) == 0) {
			ret = 0;
			break;
		}
		if (lr) {
			channel = lr_channel(mac,
					     tx->lr_other_channel || attempt > MAX_FRAME_RETRIES);
			/* A frame that got no ACK goes again with all the power. */
			if (attempt == 0) {
				dbm = lr_power(mac, tx->dst, max_dbm);
			}
			f.noise_dbm = lr_noise(mac, channel);
			f.tx_power_dbm = dbm;
			(void)zwave_mac_encode(&f, tx->rate, psdu, sizeof(psdu));
		}
		ret = tx_with_cca(mac, tx, channel, dbm, psdu, len, NULL);
		if (ret != 0 || !wait_ack) {
			break;
		}
		ret = k_sem_take(&mac->ack_sem, wait) == 0 ? 0 : -ETIMEDOUT;
		if (ret == 0) {
			break;
		}
		LOG_DBG("no ACK from %u, attempt %d", tx->dst, attempt);
	}
	atomic_set(&mac->ack_wanted, false);
	stay_awake(mac);
out:
	if (tx->info != NULL) {
		const struct zwave_mac_tx_info *ack = ret == 0 ? &mac->ack_info : &no_ack;

		tx->info->ack_channel = mac->ack_info.ack_channel;
		tx->info->ack_rssi_dbm = ack->ack_rssi_dbm;
		tx->info->ack_power_dbm = ack->ack_power_dbm;
		tx->info->acked_rssi_dbm = ack->acked_rssi_dbm;
		tx->info->ack_noise_dbm = ack->ack_noise_dbm;
		tx->info->noise_dbm = lr ? f.noise_dbm : ZWAVE_MAC_DBM_UNKNOWN;
	}
	(void)rest(mac);
	k_mutex_unlock(&mac->tx_lock);

	return ret;
}
