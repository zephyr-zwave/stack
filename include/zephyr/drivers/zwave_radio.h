/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave radio driver API.
 *
 * The PHY of ITU-T G.9959 clause 7.1: the PD service (PD-DATA, clause 7.1.4.1) and the parts
 * of the PLME service (clause 7.1.4.2) that a MAC needs: TRX mode, channel and transmit
 * power. Frequency plans are those of the Z-Wave Alliance Frequency Region Allocation (5005),
 * Table 3.1, and those of Z-Wave Long Range its Tables 4.1 and 4.2, with the PHY of the Z-Wave
 * Long Range PHY and MAC Layer Specification (5009).
 *
 * A PSDU here is an MPDU without its frame check sequence: the driver, or its hardware,
 * appends the FCS on transmission and drops received frames whose FCS is wrong.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_H_
#define ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_H_

#include <errno.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Z-Wave radio driver API
 * @defgroup zwave_radio Z-Wave radio
 * @ingroup io_interfaces
 * @{
 */

/** Data rates (G.9959 Table 7-2, 5009 clause 5.2). */
enum zwave_radio_rate {
	/** R1: 9.6 kbit/s, FSK, Manchester. */
	ZWAVE_RADIO_RATE_R1,
	/** R2: 40 kbit/s, FSK, NRZ. */
	ZWAVE_RADIO_RATE_R2,
	/** R3: 100 kbit/s, GFSK, NRZ. */
	ZWAVE_RADIO_RATE_R3,
	/** LR1, Long Range: 100 kbit/s, DSSS O-QPSK. */
	ZWAVE_RADIO_RATE_LR1,
	/** Number of data rates. */
	ZWAVE_RADIO_RATE_COUNT,
};

/**
 * Frequency plans (5005 Tables 3.1, 4.1 and 4.2). A controller has one channel of Long Range next
 * to the others, an end device that is in a network over Long Range has both and no other.
 */
enum zwave_radio_region {
	/** Australia and New Zealand. */
	ZWAVE_RADIO_REGION_ANZ,
	/** China. */
	ZWAVE_RADIO_REGION_CN,
	/** Europe. */
	ZWAVE_RADIO_REGION_EU,
	/** Hong Kong. */
	ZWAVE_RADIO_REGION_HK,
	/** Israel. */
	ZWAVE_RADIO_REGION_IL,
	/** India. */
	ZWAVE_RADIO_REGION_IN,
	/** Japan. */
	ZWAVE_RADIO_REGION_JP,
	/** Korea. */
	ZWAVE_RADIO_REGION_KR,
	/** Russia. */
	ZWAVE_RADIO_REGION_RU,
	/** United States. */
	ZWAVE_RADIO_REGION_US,
	/** United States, with Long Range channel A too. */
	ZWAVE_RADIO_REGION_US_LR_A,
	/** United States, with Long Range channel B too. */
	ZWAVE_RADIO_REGION_US_LR_B,
	/** United States, Long Range only. */
	ZWAVE_RADIO_REGION_US_LR,
	/** Europe, with Long Range channel A too. */
	ZWAVE_RADIO_REGION_EU_LR_A,
	/** Europe, with Long Range channel B too. */
	ZWAVE_RADIO_REGION_EU_LR_B,
	/** Europe, Long Range only. */
	ZWAVE_RADIO_REGION_EU_LR,
	/** Number of frequency plans. */
	ZWAVE_RADIO_REGION_COUNT,
};

/** Most channels in a frequency plan: F1, F2 and F3 of 5005 Table 3.1. */
#define ZWAVE_RADIO_MAX_CHANNELS 3

/** Largest PSDU at LR1, with its FCS: aPhyMaxFrameSizeLR1 (5009 Table 5.27). */
#define ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 190

/** Largest PSDU of all, with its FCS. */
#define ZWAVE_RADIO_MAX_FRAME_SIZE ZWAVE_RADIO_MAX_FRAME_SIZE_LR1

/** Largest PSDU at R3, with its FCS: aPhyMaxFrameSizeR3 (G.9959 Table 7-27). */
#define ZWAVE_RADIO_MAX_FRAME_SIZE_R3 170

/** Largest PSDU at R1 and R2, with its FCS: aPhyMaxFrameSizeR1/R2 (G.9959 Table 7-27). */
#define ZWAVE_RADIO_MAX_FRAME_SIZE_R1_R2 64

/** FCS size at R1 and R2: an 8-bit checksum. */
#define ZWAVE_RADIO_FCS_SIZE_R1_R2 1

/** FCS size at R3 and LR1: a 16-bit CRC. */
#define ZWAVE_RADIO_FCS_SIZE_R3 2

/** Clear channel assessment threshold until another is set, in dBm (G.9959 clause 7.1.2.5.4). */
#define ZWAVE_RADIO_CCA_THRESHOLD_DBM (-80)

/** The same at LR1 (5009 clause 5.2). */
#define ZWAVE_RADIO_CCA_THRESHOLD_LR_DBM (-60)

/** Highest NodeID outside of Long Range; a beam to one above it is of Long Range. */
#define ZWAVE_RADIO_NODE_ID_MAX 0xFF

/** @ref zwave_radio_tx flag: transmit only if a CCA finds the channel clear. */
#define ZWAVE_RADIO_TX_CCA BIT(0)

/** One channel of a frequency plan. */
struct zwave_radio_channel {
	/** Centre frequency in Hz; 0 if the plan does not have this channel. */
	uint32_t freq_hz;
	/** Data rates on this channel, as a mask of BIT(@ref zwave_radio_rate). */
	uint8_t rates;
};

/**
 * Rules of a country on when and how strongly to transmit. EU: ETSI EN 300 220-2 V3.3.1 Table 4,
 * by the duty cycle of each band, not by polite spectrum access. JP: ARIB STD-T108 part 2, clause
 * 3.4, for two unit channels. KR: technical standards of the radio equipment that needs no report,
 * article 8, paragraph 4, item 6.
 */
struct zwave_radio_access {
	/** How long a CCA listens, in µs. */
	uint16_t listen_us;
	/**
	 * Silence after each transmission, in ms; 0 for none. If there is one, only the answer to a
	 * frame just received goes without a CCA.
	 */
	uint8_t pause_ms;
	/** Highest transmit power, in dBm. */
	int8_t max_dbm;
	/** Whether answers, like ACKs, use up and need time on the air as other frames do. */
	bool answers_count;
	/** Longest time on the air in any hour on each channel, in ms; 0 if not limited. */
	uint32_t airtime_ms[ZWAVE_RADIO_MAX_CHANNELS];
};

/** A received frame (PD-DATA.indication with the PLME-SOF.indication parameters). */
struct zwave_radio_rx_frame {
	/** The PSDU, without its FCS. Valid only during the callback. */
	const uint8_t *psdu;
	/** Length of @p psdu. */
	uint8_t len;
	/** Channel index (0 for F1) the frame came on. */
	uint8_t channel;
	/** Data rate of the frame. */
	enum zwave_radio_rate rate;
	/** Received signal strength, in dBm. */
	int8_t rssi_dbm;
};

/** What @ref zwave_radio_tx_stream sends. */
enum zwave_radio_stream {
	/** A carrier without modulation (5013 cases 3.2 and 3.6). */
	ZWAVE_RADIO_STREAM_CARRIER,
	/** The bits 10, repeated (5013 cases 3.3 and 3.4). */
	ZWAVE_RADIO_STREAM_10,
	/** The bits 1000, repeated (5013 case 3.5). */
	ZWAVE_RADIO_STREAM_1000,
	/** Number of streams. */
	ZWAVE_RADIO_STREAM_COUNT,
};

/** A beam frame (G.9959 clause 8.1.3.10, 5009 clause 6.3). */
struct zwave_radio_beam {
	/** NodeID the beam wakes; 0xFF for all, 0xFFF for all in Long Range. */
	uint16_t node_id;
	/** HomeID hash, or 0x0A, 0x4A or 0x55 if the beam has none, which one of Long Range does.
	 */
	uint8_t home_id_hash;
	/** Long Range: code of the transmit power, 0 to 15 (5009 Table 6.31). */
	uint8_t tx_power;
	/** Channel a received beam came on; not for one to send. */
	uint8_t channel;
};

/**
 * @brief Called for each received frame, in thread context.
 *
 * @param dev The radio.
 * @param frame The frame; copy what is needed before returning.
 * @param user_data What was given to @ref zwave_radio_start.
 */
typedef void (*zwave_radio_rx_cb_t)(const struct device *dev,
				    const struct zwave_radio_rx_frame *frame, void *user_data);

/** @cond INTERNAL_HIDDEN */
__subsystem struct zwave_radio_driver_api {
	int (*set_region)(const struct device *dev, enum zwave_radio_region region);
	int (*set_tx_power)(const struct device *dev, int8_t dbm);
	int (*start)(const struct device *dev, zwave_radio_rx_cb_t cb, void *user_data);
	int (*stop)(const struct device *dev);
	int (*tx)(const struct device *dev, uint8_t channel, enum zwave_radio_rate rate,
		  const uint8_t *psdu, uint8_t len, uint32_t flags);
	int (*receive_beam)(const struct device *dev, uint16_t node_id,
			    struct zwave_radio_beam *beam);
	int (*tx_beam)(const struct device *dev, uint8_t channel,
		       const struct zwave_radio_beam *beam, uint32_t duration_ms);
	/* Optional */
	int (*get_rssi)(const struct device *dev, uint8_t channel, int8_t *dbm);
	int (*set_cca_threshold)(const struct device *dev, uint8_t channel, int8_t dbm);
	void (*tx_time)(const struct device *dev, uint32_t *ms);
	int (*tx_stream)(const struct device *dev, uint8_t channel, enum zwave_radio_rate rate,
			 enum zwave_radio_stream stream);
	int (*tx_raw)(const struct device *dev, uint8_t channel, enum zwave_radio_rate rate,
		      const uint8_t *data, uint8_t len);
};
/** @endcond */

/** Short names of the frequency plans, for shells. */
extern const char *const zwave_radio_region_names[ZWAVE_RADIO_REGION_COUNT];

/**
 * @brief Look up a channel of a frequency plan.
 *
 * @param region The frequency plan.
 * @param channel Channel index, 0 for F1.
 * @return The channel, or NULL if @p region or @p channel is out of range. A channel the
 *	   plan does not have is returned with a zero frequency.
 */
const struct zwave_radio_channel *zwave_radio_region_channel(enum zwave_radio_region region,
							     uint8_t channel);

/**
 * @brief Look up the rules on when to transmit in a frequency plan.
 *
 * @param region The frequency plan, a valid one.
 * @return The rules.
 */
const struct zwave_radio_access *zwave_radio_region_access(enum zwave_radio_region region);

/**
 * @brief Select the frequency plan. The radio must be stopped.
 *
 * @param dev The radio.
 * @param region The frequency plan.
 * @retval 0 Done.
 * @retval -EINVAL Unknown plan.
 * @retval -ENOTSUP The radio does not support this plan.
 * @retval -EBUSY The radio is started.
 */
static inline int zwave_radio_set_region(const struct device *dev, enum zwave_radio_region region)
{
	return DEVICE_API_GET(zwave_radio, dev)->set_region(dev, region);
}

/**
 * @brief Set the transmit power (phyTransmitPower, G.9959 Table 7-28).
 *
 * @param dev The radio.
 * @param dbm Power in dBm; the radio uses the nearest level it supports at or below it, and no
 *	      more than the frequency plan allows (@ref zwave_radio_access).
 * @retval 0 Done.
 * @retval -EIO The radio refused it.
 */
static inline int zwave_radio_set_tx_power(const struct device *dev, int8_t dbm)
{
	return DEVICE_API_GET(zwave_radio, dev)->set_tx_power(dev, dbm);
}

/**
 * @brief Turn the receiver on (RX_ON) on every channel of the frequency plan.
 *
 * @param dev The radio.
 * @param cb Called for each received frame.
 * @param user_data Passed to @p cb.
 * @retval 0 Done.
 * @retval -EALREADY Already started.
 * @retval -EIO The radio failed.
 */
static inline int zwave_radio_start(const struct device *dev, zwave_radio_rx_cb_t cb,
				    void *user_data)
{
	return DEVICE_API_GET(zwave_radio, dev)->start(dev, cb, user_data);
}

/**
 * @brief Turn the transceiver off (TRX_OFF).
 *
 * @param dev The radio.
 * @retval 0 Done, or already stopped.
 */
static inline int zwave_radio_stop(const struct device *dev)
{
	return DEVICE_API_GET(zwave_radio, dev)->stop(dev);
}

/**
 * @brief Transmit a PSDU (PD-DATA.request) and wait until it is sent (PD-DATA.confirm).
 *
 * The receiver is back on afterwards. The radio must be started. In a plan with rules on when to
 * transmit (@ref zwave_radio_access) this first waits for the end of the pause, and does a CCA
 * also without @ref ZWAVE_RADIO_TX_CCA, unless it is in time to answer the last frame.
 *
 * @param dev The radio.
 * @param channel Channel index, 0 for F1.
 * @param rate Data rate; the plan must have it on @p channel.
 * @param psdu The PSDU, without its FCS. A radio may read the length to send from its Length
 *             field, so that must be there and right.
 * @param len Length of @p psdu.
 * @param flags @ref ZWAVE_RADIO_TX_CCA or 0.
 * @retval 0 Sent.
 * @retval -EINVAL Bad channel, rate or length.
 * @retval -ENETDOWN The radio is stopped.
 * @retval -EBUSY The CCA found the channel busy, or the rules forbid it now; nothing was sent.
 * @retval -EIO The radio failed.
 */
static inline int zwave_radio_tx(const struct device *dev, uint8_t channel,
				 enum zwave_radio_rate rate, const uint8_t *psdu, uint8_t len,
				 uint32_t flags)
{
	return DEVICE_API_GET(zwave_radio, dev)->tx(dev, channel, rate, psdu, len, flags);
}

/**
 * @brief Listen once, as briefly as the radio can, for a beam (G.9959 clause 8.1.3.12).
 *
 * The radio must be stopped, after having been started at least once, and is off again
 * afterwards. The HomeID hash is not checked.
 *
 * @param dev The radio.
 * @param node_id NodeID to listen for; a beam to all counts too.
 * @param beam Filled in with the beam.
 * @retval 0 A beam to @p node_id or to all is on air.
 * @retval -ENOMSG None.
 * @retval -EBUSY The radio is started.
 * @retval -EIO The radio failed.
 */
static inline int zwave_radio_receive_beam(const struct device *dev, uint16_t node_id,
					   struct zwave_radio_beam *beam)
{
	return DEVICE_API_GET(zwave_radio, dev)->receive_beam(dev, node_id, beam);
}

/**
 * @brief Send beam frames back to back (G.9959 clause 8.1.3.10) after a clear CCA and wait for
 *	  their end: a continuous beam, or one fragment of a fragmented beam.
 *
 * The receiver is back on afterwards. The radio must be started.
 *
 * @param dev The radio.
 * @param channel Channel index in a plan with channel configuration 3, where beams go at R3 on
 *		  any channel, or of one of Long Range for a beam of it. Other plans have one
 *		  channel for other beams, at R2, and this is ignored.
 * @param beam Whom to wake.
 * @param duration_ms How long it lasts, at most; it ends within one beam frame of that.
 * @retval 0 Sent.
 * @retval -EINVAL Too short for one beam frame, or no such channel.
 * @retval -ENETDOWN The radio is stopped.
 * @retval -EBUSY The CCA found the channel busy, or the rules forbid it now; nothing was sent.
 * @retval -EIO The radio failed.
 */
static inline int zwave_radio_tx_beam(const struct device *dev, uint8_t channel,
				      const struct zwave_radio_beam *beam, uint32_t duration_ms)
{
	return DEVICE_API_GET(zwave_radio, dev)->tx_beam(dev, channel, beam, duration_ms);
}

/**
 * @brief Measure the signal strength on a channel now, with or without a frame on it.
 *
 * @param dev The radio.
 * @param channel Channel index, 0 for F1.
 * @param dbm Set to the signal strength.
 * @retval 0 Done.
 * @retval -EINVAL The plan has no such channel.
 * @retval -ENETDOWN The radio is stopped.
 * @retval -EAGAIN There is no measurement yet.
 * @retval -ENOSYS The driver does not have it.
 */
static inline int zwave_radio_get_rssi(const struct device *dev, uint8_t channel, int8_t *dbm)
{
	if (DEVICE_API_GET(zwave_radio, dev)->get_rssi == NULL) {
		return -ENOSYS;
	}

	return DEVICE_API_GET(zwave_radio, dev)->get_rssi(dev, channel, dbm);
}

/**
 * @brief Set the signal strength from which on a channel is busy, in every plan, until a reset.
 *
 * Another than @ref ZWAVE_RADIO_CCA_THRESHOLD_DBM or @ref ZWAVE_RADIO_CCA_THRESHOLD_LR_DBM, which
 * 0 brings back, may break the rules of JP and KR.
 *
 * @param dev The radio.
 * @param channel Channel index, 0 for F1.
 * @param dbm The threshold.
 * @retval 0 Done.
 * @retval -EINVAL No such channel.
 * @retval -ENOSYS The driver does not have it.
 */
static inline int zwave_radio_set_cca_threshold(const struct device *dev, uint8_t channel,
						int8_t dbm)
{
	if (DEVICE_API_GET(zwave_radio, dev)->set_cca_threshold == NULL) {
		return -ENOSYS;
	}

	return DEVICE_API_GET(zwave_radio, dev)->set_cca_threshold(dev, channel, dbm);
}

/**
 * @brief Read or clear how long the radio has transmitted.
 *
 * @param dev The radio.
 * @param ms Set to the time on each of @ref ZWAVE_RADIO_MAX_CHANNELS channels, in ms, or NULL to
 *	     start again from 0.
 * @retval 0 Done.
 * @retval -ENOSYS The driver does not have it.
 */
static inline int zwave_radio_tx_time(const struct device *dev, uint32_t *ms)
{
	if (DEVICE_API_GET(zwave_radio, dev)->tx_time == NULL) {
		return -ENOSYS;
	}
	DEVICE_API_GET(zwave_radio, dev)->tx_time(dev, ms);

	return 0;
}

/**
 * @brief Transmit without a pause until @ref zwave_radio_stop, for measurements in a laboratory.
 *
 * The radio must be stopped. There is no CCA, and no rule on when to transmit is followed: only
 * for a shielded or cabled setup. Drivers have it with @kconfig{CONFIG_ZWAVE_RADIO_TEST}.
 *
 * @param dev The radio.
 * @param channel Channel index, 0 for F1.
 * @param rate Data rate; the plan must have it on @p channel.
 * @param stream What to send.
 * @retval 0 Started.
 * @retval -EINVAL Bad channel, rate or stream.
 * @retval -EBUSY The radio is started, or already sends a stream.
 * @retval -ENOSYS The driver does not have it.
 * @retval -EIO The radio failed.
 */
static inline int zwave_radio_tx_stream(const struct device *dev, uint8_t channel,
					enum zwave_radio_rate rate, enum zwave_radio_stream stream)
{
	if (DEVICE_API_GET(zwave_radio, dev)->tx_stream == NULL) {
		return -ENOSYS;
	}

	return DEVICE_API_GET(zwave_radio, dev)->tx_stream(dev, channel, rate, stream);
}

/**
 * @brief Transmit a preamble, a start of frame and @p data as it is, for tests of a receiver.
 *
 * Nothing is checked or added: a frame must bring its FCS, right or wrong. The radio must be
 * started. There is no CCA. Drivers have it with @kconfig{CONFIG_ZWAVE_RADIO_TEST}.
 *
 * @param dev The radio.
 * @param channel Channel index, 0 for F1.
 * @param rate Data rate; the plan must have it on @p channel.
 * @param data What to send.
 * @param len Its length, 1 or more.
 * @retval 0 Sent.
 * @retval -EINVAL Bad channel, rate or length.
 * @retval -ENETDOWN The radio is stopped.
 * @retval -ENOSYS The driver does not have it.
 * @retval -EIO The radio failed.
 */
static inline int zwave_radio_tx_raw(const struct device *dev, uint8_t channel,
				     enum zwave_radio_rate rate, const uint8_t *data, uint8_t len)
{
	if (DEVICE_API_GET(zwave_radio, dev)->tx_raw == NULL) {
		return -ENOSYS;
	}

	return DEVICE_API_GET(zwave_radio, dev)->tx_raw(dev, channel, rate, data, len);
}

/**
 * @brief Check a transmit request against the frequency plan and G.9959 Table 7-27.
 *
 * For drivers.
 *
 * @param region The frequency plan.
 * @param channel Channel index, 0 for F1.
 * @param rate Data rate.
 * @param len PSDU length without FCS.
 * @retval 0 Valid.
 * @retval -EINVAL Not valid.
 */
int zwave_radio_check_tx(enum zwave_radio_region region, uint8_t channel,
			 enum zwave_radio_rate rate, uint8_t len);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_H_ */
