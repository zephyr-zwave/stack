/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave radio of the Silicon Labs EFR32 Series 2, through RAIL.
 *
 * RAIL's Z-Wave support provides the region PHYs and appends and checks the FCS. The driver
 * receives on every channel of the plan with RAIL's Z-Wave RX channel hopping, and maps the
 * plan's channels and data rates (5005 Table 3.1) to RAIL's channel indexes by frequency and
 * baud rate.
 */

#define DT_DRV_COMPAT silabs_efr32_zwave_radio

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <sl_rail.h>
#include <sl_rail_util_compatible_pa.h>
#include <sl_rail_zwave.h>

LOG_MODULE_REGISTER(zwave_radio_efr32, CONFIG_ZWAVE_RADIO_LOG_LEVEL);

/** RAIL TX FIFO size; RAIL wants a power of two, at least 64 bytes. */
#define TX_FIFO_BYTES 256

/** Marks a channel and rate pair RAIL's region does not have. */
#define NO_RAIL_CHANNEL UINT8_MAX

/** R1 frequency offset (G.9959 Table 7-4); RAIL includes it in its R1 channel frequency. */
#define R1_FREQ_OFFSET_HZ 20000

/** RAIL power unit: deci-dBm per dBm. */
#define DDBM_PER_DBM 10

/**
 * Words of RAIL's RX channel hopping buffer. Measured: RAIL needs 1050 for the 3 channels of
 * the EU plan, and writes the size it needs into buffer_words when given less.
 */
#define HOP_BUFFER_WORDS 1100

/**
 * CCA listening time, in µs: aPhyTurnaroundTimeRXTX (G.9959 Table 7-27).
 * shortcut: a single fixed listen; the MAC milestone sets regional LBT timing.
 */
#define CCA_DURATION_US 1000

/** Longest a frame can take to be sent before it is deemed lost, in ms. */
#define TX_TIMEOUT_MS 200

/** Beam tag, first byte of a beam frame (G.9959 clause 8.1.3.10). */
#define BEAM_TAG 0x55

/** Bytes of a beam frame after its start of frame: tag, NodeID and HomeID hash. */
#define BEAM_FRAME_LEN 3

/** Preamble of a beam frame at R2, in bits: 20 bytes (G.9959 Table 7-10)... */
#define BEAM_PREAMBLE_BITS_R2 160
/** ...and at R3: 8 bytes. */
#define BEAM_PREAMBLE_BITS_R3 64

/**
 * Time of a beam frame at R2, in µs: 4800 of preamble, start of frame and 3 bytes, and the
 * gap RAIL leaves between them (measured: 229 frames in 1166 ms)...
 */
#define BEAM_FRAME_US_R2 5090
/** ...and at R3: 960 and the gap (measured: 8 frames more take 9.1 ms more). */
#define BEAM_FRAME_US_R3 1140

/** Longest a beam check can take before it is deemed failed. */
#define BEAM_TIMEOUT K_MSEC(200)

/** Events handled whenever the radio is up. */
#define EVENTS_NORMAL                                                                              \
	(SL_RAIL_EVENT_RX_PACKET_RECEIVED | SL_RAIL_EVENTS_TX_COMPLETION | SL_RAIL_EVENT_CAL_NEEDED)

/** Events that end a beam check; hopping ends all the time in normal reception. */
#define EVENTS_BEAM (SL_RAIL_EVENT_ZWAVE_BEAM | SL_RAIL_EVENT_RX_CHANNEL_HOPPING_COMPLETE)

/** Back to receiving after each packet. */
static const sl_rail_state_transitions_t to_rx = {
	.success = SL_RAIL_RF_STATE_RX,
	.error = SL_RAIL_RF_STATE_RX,
};

/** A frame copied out of RAIL in the event handler. */
struct efr32_frame {
	/** The PSDU without FCS. */
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	/** Length of @ref psdu. */
	uint8_t len;
	/** RAIL channel index it came on. */
	uint8_t rail_channel;
	/** Its signal strength, in dBm. */
	int8_t rssi_dbm;
};

/** Driver state; there is one radio. */
struct efr32_data {
	/** The device, for callbacks. */
	const struct device *dev;
	/** RAIL instance. */
	sl_rail_handle_t handle;
	/** Selected frequency plan. */
	enum zwave_radio_region region;
	/** RAIL channel index per plan channel and data rate, or @ref NO_RAIL_CHANNEL. */
	uint8_t rail_channel[ZWAVE_RADIO_MAX_CHANNELS][ZWAVE_RADIO_RATE_COUNT];
	/** Whether the receiver is on. */
	bool started;
	/** Receive callback. */
	zwave_radio_rx_cb_t cb;
	/** Argument of @ref cb. */
	void *user_data;
	/** Serializes API calls. */
	struct k_mutex lock;
	/** Given when a transmission ends. */
	struct k_sem tx_sem;
	/** Result of the last transmission. */
	int tx_status;
	/** Packets it still has to send: a beam is one transmission of many. */
	uint32_t tx_left;
	/** A beam check is running. */
	bool beam_check;
	/** A beam check changed RAIL's setup; @ref efr32_start must restore it. */
	bool beam_setup;
	/** Given when a beam check ends. */
	struct k_sem beam_sem;
	/** Result of the beam check. */
	int beam_status;
	/** The beam it heard. */
	struct zwave_radio_beam beam;
	/** Frames received but not yet given to @ref cb. */
	struct k_msgq rxq;
	/** Storage of @ref rxq. */
	struct efr32_frame rxq_buf[CONFIG_ZWAVE_RADIO_SILABS_EFR32_RX_QUEUE_SIZE];
	/** Hands queued frames to @ref cb in thread context. */
	struct k_work rx_work;
	/** RAIL TX FIFO. */
	sl_rail_fifo_buffer_align_t tx_fifo[TX_FIFO_BYTES / sizeof(sl_rail_fifo_buffer_align_t)];
	/** RAIL RX channel hopping buffer. */
	uint32_t hop_buffer[HOP_BUFFER_WORDS];
	/** RAIL RX channel hopping entries, filled by RAIL. */
	sl_rail_rx_channel_hopping_config_entry_t hop_entries[SL_RAIL_NUM_ZWAVE_CHANNELS];
};

/** The one instance. */
static struct efr32_data efr32_data;

/** RAIL's region tables, per frequency plan. */
static const sl_rail_zwave_region_config_t *const rail_regions[ZWAVE_RADIO_REGION_COUNT] = {
	[ZWAVE_RADIO_REGION_ANZ] = &sl_rail_zwave_region_anz,
	[ZWAVE_RADIO_REGION_CN] = &sl_rail_zwave_region_cn,
	[ZWAVE_RADIO_REGION_EU] = &sl_rail_zwave_region_eu,
	[ZWAVE_RADIO_REGION_HK] = &sl_rail_zwave_region_hk,
	[ZWAVE_RADIO_REGION_IL] = &sl_rail_zwave_region_il,
	[ZWAVE_RADIO_REGION_IN] = &sl_rail_zwave_region_in,
	[ZWAVE_RADIO_REGION_JP] = &sl_rail_zwave_region_jp,
	[ZWAVE_RADIO_REGION_KR] = &sl_rail_zwave_region_kr,
	[ZWAVE_RADIO_REGION_RU] = &sl_rail_zwave_region_ru,
	[ZWAVE_RADIO_REGION_US] = &sl_rail_zwave_region_us,
};

/** RAIL baud rate of each data rate. */
static const sl_rail_zwave_baud_t rail_bauds[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = SL_RAIL_ZWAVE_BAUD_9600,
	[ZWAVE_RADIO_RATE_R2] = SL_RAIL_ZWAVE_BAUD_40_K,
	[ZWAVE_RADIO_RATE_R3] = SL_RAIL_ZWAVE_BAUD_100_K,
};

/** Stack of @ref rx_workq. */
static K_KERNEL_STACK_DEFINE(rx_stack, CONFIG_ZWAVE_RADIO_SILABS_EFR32_RX_STACK_SIZE);
/** Runs @ref efr32_data.rx_work. Not the system work queue: work that sends waits there for the
 * ACK. */
static struct k_work_q rx_workq;

/** Copy a received frame out of RAIL and queue it; called from the RAIL event handler. */
static void efr32_rx_event(struct efr32_data *data)
{
	sl_rail_rx_packet_info_t info;
	sl_rail_rx_packet_details_t details;
	sl_rail_rx_packet_handle_t pkt;
	struct efr32_frame f;

	pkt = sl_rail_get_rx_packet_info(data->handle, SL_RAIL_RX_PACKET_HANDLE_NEWEST, &info);
	if (pkt == SL_RAIL_RX_PACKET_HANDLE_INVALID ||
	    info.packet_status != SL_RAIL_RX_PACKET_READY_SUCCESS ||
	    info.packet_bytes > sizeof(f.psdu) ||
	    sl_rail_get_rx_packet_details(data->handle, pkt, &details) != SL_RAIL_STATUS_NO_ERROR ||
	    sl_rail_copy_rx_packet(data->handle, f.psdu, &info) != SL_RAIL_STATUS_NO_ERROR) {
		return;
	}
	f.len = info.packet_bytes;
	f.rail_channel = details.channel;
	f.rssi_dbm = details.rssi_dbm;

	if (k_msgq_put(&data->rxq, &f, K_NO_WAIT) != 0) {
		return; /* Like a frame lost on air; the MAC retransmits. */
	}
	k_work_submit_to_queue(&rx_workq, &data->rx_work);
}

/** End a beam check on the first event that settles it; from the RAIL event handler. */
static void efr32_beam_event(struct efr32_data *data, sl_rail_events_t events)
{
	sl_rail_zwave_beam_details_t details;

	if (events & SL_RAIL_EVENT_ZWAVE_BEAM) {
		if (sl_rail_zwave_get_rx_beam_details(data->handle, &details) ==
		    SL_RAIL_STATUS_NO_ERROR) {
			data->beam.node_id = details.node_id;
			data->beam.home_id_hash = details.home_id_hash;
			data->beam_status = 0;
		}
	} else if ((events & (SL_RAIL_EVENT_RX_CHANNEL_HOPPING_COMPLETE |
			      SL_RAIL_EVENT_RX_PACKET_RECEIVED)) == 0) {
		return;
	}
	data->beam_check = false;
	k_sem_give(&data->beam_sem);
}

/** RAIL event handler, in interrupt context. */
static void efr32_rail_events(sl_rail_handle_t handle, sl_rail_events_t events)
{
	struct efr32_data *data = &efr32_data;

	if (data->beam_check) {
		efr32_beam_event(data, events);
	} else if (events & SL_RAIL_EVENT_RX_PACKET_RECEIVED) {
		efr32_rx_event(data);
	}
	if (events & SL_RAIL_EVENTS_TX_COMPLETION) {
		if (events & SL_RAIL_EVENT_TX_PACKET_SENT) {
			data->tx_status = 0;
			data->tx_left--;
		} else if (events & SL_RAIL_EVENT_TX_CHANNEL_BUSY) {
			data->tx_status = -EBUSY;
			data->tx_left = 0;
		} else {
			data->tx_status = -EIO;
			data->tx_left = 0;
		}
		if (data->tx_left == 0) {
			k_sem_give(&data->tx_sem);
		}
	}
	if (events & SL_RAIL_EVENT_CAL_NEEDED) {
		(void)sl_rail_calibrate(handle, NULL, SL_RAIL_CAL_ALL_PENDING);
	}
}

/** Give each queued frame to the callback, as a plan channel and data rate. */
static void efr32_rx_work(struct k_work *work)
{
	struct efr32_data *data = CONTAINER_OF(work, struct efr32_data, rx_work);
	struct efr32_frame f;

	while (k_msgq_get(&data->rxq, &f, K_NO_WAIT) == 0) {
		struct zwave_radio_rx_frame frame = {
			.psdu = f.psdu,
			.len = f.len,
			.rssi_dbm = f.rssi_dbm,
		};
		bool found = false;

		for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS && !found; ch++) {
			for (uint8_t r = 0; r < ZWAVE_RADIO_RATE_COUNT && !found; r++) {
				if (data->rail_channel[ch][r] == f.rail_channel) {
					frame.channel = ch;
					frame.rate = r;
					found = true;
				}
			}
		}
		if (found && data->started && data->cb != NULL) {
			data->cb(data->dev, &frame, data->user_data);
		}
	}
}

/**
 * @brief Configure RAIL for @p region and map the plan's channels to RAIL's.
 *
 * @param data Driver state.
 * @param region The frequency plan.
 * @retval 0 Done.
 * @retval -EIO RAIL refused the region.
 */
static int efr32_config_region(struct efr32_data *data, enum zwave_radio_region region)
{
	const sl_rail_zwave_region_config_t *rail = rail_regions[region];

	if (sl_rail_zwave_config_region(data->handle, rail) != SL_RAIL_STATUS_NO_ERROR) {
		return -EIO;
	}
	/*
	 * Calibrate image rejection for every channel now. Otherwise RAIL asks for it at each
	 * channel's first use, and the time it takes there makes the first frames miss ACKs.
	 */
	if (sl_rail_zwave_perform_ir_cal(data->handle, NULL, false) != SL_RAIL_STATUS_NO_ERROR) {
		LOG_WRN("IR calibration failed");
	}

	memset(data->rail_channel, NO_RAIL_CHANNEL, sizeof(data->rail_channel));
	for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS; ch++) {
		const struct zwave_radio_channel *plan = zwave_radio_region_channel(region, ch);

		for (uint8_t i = 0; i < SL_RAIL_NUM_ZWAVE_CHANNELS; i++) {
			for (uint8_t r = 0; r < ZWAVE_RADIO_RATE_COUNT; r++) {
				uint32_t freq = plan->freq_hz +
						(r == ZWAVE_RADIO_RATE_R1 ? R1_FREQ_OFFSET_HZ : 0);

				if (plan->freq_hz != 0 && rail->frequency_hz[i] == freq &&
				    rail->baud_rate[i] == rail_bauds[r] &&
				    (plan->rates & BIT(r)) != 0) {
					data->rail_channel[ch][r] = i;
				}
			}
		}
	}
	for (uint8_t i = 0; i < SL_RAIL_NUM_ZWAVE_CHANNELS; i++) {
		LOG_DBG("RAIL channel %u: %u Hz, baud %u", i, rail->frequency_hz[i],
			rail->baud_rate[i]);
	}
	data->region = region;

	return 0;
}

/** @copydoc zwave_radio_set_region */
static int efr32_set_region(const struct device *dev, enum zwave_radio_region region)
{
	struct efr32_data *data = dev->data;
	int ret;

	if (region >= ZWAVE_RADIO_REGION_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = data->started ? -EBUSY : efr32_config_region(data, region);
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_set_tx_power */
static int efr32_set_tx_power(const struct device *dev, int8_t dbm)
{
	struct efr32_data *data = dev->data;
	sl_rail_status_t status;

	k_mutex_lock(&data->lock, K_FOREVER);
	status = sl_rail_set_tx_power_dbm(data->handle, (sl_rail_tx_power_t)dbm * DDBM_PER_DBM);
	k_mutex_unlock(&data->lock);

	return status == SL_RAIL_STATUS_NO_ERROR ? 0 : -EIO;
}

/** @copydoc zwave_radio_start */
static int efr32_start(const struct device *dev, zwave_radio_rx_cb_t cb, void *user_data)
{
	struct efr32_data *data = dev->data;
	sl_rail_rx_channel_hopping_config_t hop = {
		.p_buffer = data->hop_buffer,
		.buffer_words = ARRAY_SIZE(data->hop_buffer),
		.p_entries = data->hop_entries,
	};
	const sl_rail_zwave_region_config_t *rail = rail_regions[data->region];
	sl_rail_status_t status;
	int ret = 0;

	/* Hop over every channel of RAIL's region table. */
	for (uint8_t i = 0; i < SL_RAIL_NUM_ZWAVE_CHANNELS; i++) {
		if (rail->frequency_hz[i] != SL_RAIL_ZWAVE_FREQ_INVALID) {
			hop.number_of_channels++;
		}
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->started) {
		ret = -EALREADY;
		goto out;
	}
	data->cb = cb;
	data->user_data = user_data;
	if (data->beam_setup) {
		/* The image rejection calibration of set_region still holds. */
		if (sl_rail_zwave_config_region(data->handle, rail) != SL_RAIL_STATUS_NO_ERROR ||
		    sl_rail_set_rx_transitions(data->handle, &to_rx) != SL_RAIL_STATUS_NO_ERROR) {
			ret = -EIO;
			goto out;
		}
		data->beam_setup = false;
	}
	status = sl_rail_zwave_config_rx_channel_hopping(data->handle, &hop);
	if (status == SL_RAIL_STATUS_NO_ERROR) {
		status = sl_rail_enable_rx_channel_hopping(data->handle, true, true);
	}
	if (status == SL_RAIL_STATUS_NO_ERROR) {
		status = sl_rail_start_rx(data->handle, 0, NULL);
	}
	if (status != SL_RAIL_STATUS_NO_ERROR) {
		/* RAIL reports in buffer_words how much hopping buffer it needs. */
		LOG_ERR("RX start failed: %d (hopping buffer %u/%u words)", (int)status,
			hop.buffer_words, HOP_BUFFER_WORDS);
		ret = -EIO;
		goto out;
	}
	data->started = true;
out:
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_stop */
static int efr32_stop(const struct device *dev)
{
	struct efr32_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->started = false;
	(void)sl_rail_idle(data->handle, SL_RAIL_IDLE_ABORT, true);
	(void)sl_rail_enable_rx_channel_hopping(data->handle, false, true);
	k_msgq_purge(&data->rxq);
	k_mutex_unlock(&data->lock);

	return 0;
}

/** The CCA of G.9959 clause 7.1.2.9. */
static const sl_rail_lbt_config_t cca = {
	.lbt_tries = 1,
	.lbt_threshold_dbm = ZWAVE_RADIO_CCA_THRESHOLD_DBM,
	.lbt_duration_us = CCA_DURATION_US,
};

/** @copydoc zwave_radio_tx */
static int efr32_tx(const struct device *dev, uint8_t channel, enum zwave_radio_rate rate,
		    const uint8_t *psdu, uint8_t len, uint32_t flags)
{
	struct efr32_data *data = dev->data;
	sl_rail_status_t status;
	uint8_t rail_channel;
	int ret;

	ret = zwave_radio_check_tx(data->region, channel, rate, len);
	if (ret != 0) {
		return ret;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	rail_channel = data->rail_channel[channel][rate];
	if (!data->started) {
		ret = -ENETDOWN;
		goto out;
	}
	if (rail_channel == NO_RAIL_CHANNEL) {
		ret = -EINVAL;
		goto out;
	}

	k_sem_reset(&data->tx_sem);
	data->tx_left = 1;
	if (sl_rail_write_tx_fifo(data->handle, psdu, len, true) != len) {
		ret = -EIO;
		goto out;
	}
	if (flags & ZWAVE_RADIO_TX_CCA) {
		status = sl_rail_start_cca_lbt_tx(data->handle, rail_channel,
						  SL_RAIL_TX_OPTIONS_DEFAULT, &cca, NULL);
	} else {
		status = sl_rail_start_tx(data->handle, rail_channel, SL_RAIL_TX_OPTIONS_DEFAULT,
					  NULL);
	}
	if (status != SL_RAIL_STATUS_NO_ERROR) {
		LOG_ERR("TX start failed: %d", (int)status);
		ret = -EIO;
		goto out;
	}
	ret = k_sem_take(&data->tx_sem, K_MSEC(TX_TIMEOUT_MS)) == 0 ? data->tx_status : -EIO;
out:
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_receive_beam */
static int efr32_receive_beam(const struct device *dev, uint8_t node_id,
			      struct zwave_radio_beam *beam)
{
	struct efr32_data *data = dev->data;
	int ret = -EIO;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->started) {
		k_mutex_unlock(&data->lock);
		return -EBUSY;
	}

	k_sem_reset(&data->beam_sem);
	data->beam_status = -ENOMSG;
	data->beam_setup = true;
	data->beam_check = true;
	if (sl_rail_zwave_set_node_id(data->handle, node_id) == SL_RAIL_STATUS_NO_ERROR &&
	    sl_rail_config_events(data->handle, EVENTS_BEAM, EVENTS_BEAM) ==
		    SL_RAIL_STATUS_NO_ERROR &&
	    sl_rail_zwave_receive_beam(data->handle, NULL, NULL) == SL_RAIL_STATUS_NO_ERROR &&
	    k_sem_take(&data->beam_sem, BEAM_TIMEOUT) == 0) {
		ret = data->beam_status;
		*beam = data->beam;
	}
	(void)sl_rail_config_events(data->handle, EVENTS_BEAM, SL_RAIL_EVENTS_NONE);
	(void)sl_rail_idle(data->handle, SL_RAIL_IDLE_ABORT, true);
	data->beam_check = false;
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_tx_beam */
static int efr32_tx_beam(const struct device *dev, uint8_t channel,
			 const struct zwave_radio_beam *beam, uint32_t duration_ms)
{
	struct efr32_data *data = dev->data;
	const uint8_t frame[BEAM_FRAME_LEN] = {BEAM_TAG, beam->node_id, beam->home_id_hash};
	uint16_t preamble_bits = BEAM_PREAMBLE_BITS_R2;
	uint32_t frame_us = BEAM_FRAME_US_R2;
	sl_rail_tx_repeat_config_t repeat = {0};
	uint8_t rail_channel = NO_RAIL_CHANNEL;
	uint32_t count;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS && rail_channel == NO_RAIL_CHANNEL;
	     ch++) {
		rail_channel = data->rail_channel[ch][ZWAVE_RADIO_RATE_R2];
	}
	if (rail_channel == NO_RAIL_CHANNEL && channel < ZWAVE_RADIO_MAX_CHANNELS) {
		/* Channel configuration 3 (G.9959 clause 8.1.3.14). */
		rail_channel = data->rail_channel[channel][ZWAVE_RADIO_RATE_R3];
		preamble_bits = BEAM_PREAMBLE_BITS_R3;
		frame_us = BEAM_FRAME_US_R3;
	}
	count = duration_ms * USEC_PER_MSEC / frame_us;
	if (!data->started) {
		ret = -ENETDOWN;
		goto out;
	}
	if (rail_channel == NO_RAIL_CHANNEL || count == 0 || count > UINT16_MAX) {
		ret = -EINVAL;
		goto out;
	}
	repeat.iterations = count - 1;

	/*
	 * RAIL takes the length of a frame from its 8th byte, which a beam frame lacks. The
	 * fixed length applies to the receiver too, so stop it first.
	 */
	(void)sl_rail_idle(data->handle, SL_RAIL_IDLE_ABORT, true);
	(void)sl_rail_set_fixed_length(data->handle, sizeof(frame));
	/* The same frame, back to back, with RAIL's repeated transmissions. */
	k_sem_reset(&data->tx_sem);
	data->tx_left = count;
	if (sl_rail_write_tx_fifo(data->handle, frame, sizeof(frame), true) != sizeof(frame) ||
	    sl_rail_set_tx_alt_preamble_length(data->handle, preamble_bits) !=
		    SL_RAIL_STATUS_NO_ERROR ||
	    sl_rail_set_next_tx_repeat(data->handle, &repeat) != SL_RAIL_STATUS_NO_ERROR ||
	    sl_rail_start_cca_lbt_tx(data->handle, rail_channel,
				     SL_RAIL_TX_OPTION_REMOVE_CRC | SL_RAIL_TX_OPTION_RESEND |
					     SL_RAIL_TX_OPTION_ALT_PREAMBLE_LEN,
				     &cca, NULL) != SL_RAIL_STATUS_NO_ERROR) {
		LOG_ERR("beam start failed");
		ret = -EIO;
	} else if (k_sem_take(&data->tx_sem, K_MSEC(duration_ms + TX_TIMEOUT_MS)) == 0) {
		ret = data->tx_status;
	} else {
		ret = -EIO;
	}
	/* RAIL went back to receiving by itself, with the wrong length. */
	(void)sl_rail_idle(data->handle, SL_RAIL_IDLE_ABORT, true);
	(void)sl_rail_set_fixed_length(data->handle, SL_RAIL_SET_FIXED_LENGTH_INVALID);
	if (sl_rail_start_rx(data->handle, 0, NULL) != SL_RAIL_STATUS_NO_ERROR) {
		LOG_ERR("RX restart failed");
	}
out:
	k_mutex_unlock(&data->lock);

	return ret;
}

/** Driver API of the EFR32 radio. */
static DEVICE_API(zwave_radio, efr32_api) = {
	.set_region = efr32_set_region,
	.set_tx_power = efr32_set_tx_power,
	.start = efr32_start,
	.stop = efr32_stop,
	.tx = efr32_tx,
	.receive_beam = efr32_receive_beam,
	.tx_beam = efr32_tx_beam,
};

/** Bring RAIL up in Z-Wave mode on the default plan, receiver off. */
static int efr32_init(const struct device *dev)
{
	struct efr32_data *data = dev->data;
	const sl_rail_config_t rail_config = {
		.events_callback = efr32_rail_events,
		.rx_packet_queue_entries = sl_rail_builtin_rx_packet_queue_entries,
		.p_rx_packet_queue = sl_rail_builtin_rx_packet_queue_ptr,
		.rx_fifo_bytes = sl_rail_builtin_rx_fifo_bytes,
		.p_rx_fifo_buffer = sl_rail_builtin_rx_fifo_ptr,
		.tx_fifo_bytes = sizeof(data->tx_fifo),
		.p_tx_fifo_buffer = data->tx_fifo,
	};
	/* Promiscuous until the MAC filters on home ID; no auto-ACK until the MAC needs it. */
	const sl_rail_zwave_config_t zwave_config = {
		.options = SL_RAIL_ZWAVE_OPTION_PROMISCUOUS_MODE |
			   SL_RAIL_ZWAVE_OPTION_DETECT_BEAM_FRAMES,
		.ack_config =
			{
				.ack_timeout_us = SL_RAIL_ZWAVE_MAX_ACK_TIMEOUT_US,
				.rx_transitions = to_rx,
				.tx_transitions = to_rx,
			},
		.timings =
			{
				.idle_to_rx = SL_RAIL_ZWAVE_TIME_IDLE_TO_RX_US,
				.tx_to_rx = SL_RAIL_ZWAVE_TIME_TX_TO_RX_US,
				.idle_to_tx = SL_RAIL_ZWAVE_TIME_IDLE_TO_TX_US,
				.rx_to_tx = SL_RAIL_ZWAVE_TIME_RX_TO_TX_US,
			},
	};
	const struct k_work_queue_config rx_workq_cfg = {.name = "zwave_rx"};
	sl_rail_handle_t handle = SL_RAIL_EFR32_HANDLE;
	sl_rail_status_t status;
	int ret;

	data->dev = dev;
	k_mutex_init(&data->lock);
	k_sem_init(&data->tx_sem, 0, 1);
	k_sem_init(&data->beam_sem, 0, 1);
	k_msgq_init(&data->rxq, (char *)data->rxq_buf, sizeof(struct efr32_frame),
		    ARRAY_SIZE(data->rxq_buf));
	k_work_init(&data->rx_work, efr32_rx_work);
	/* The ACK is due right after the frame: ahead of every other thread. */
	k_work_queue_start(&rx_workq, rx_stack, K_KERNEL_STACK_SIZEOF(rx_stack),
			   K_HIGHEST_THREAD_PRIO, &rx_workq_cfg);

	if (sl_rail_init(&handle, &rail_config, NULL) != SL_RAIL_STATUS_NO_ERROR) {
		LOG_ERR("sl_rail_init failed");
		return -EIO;
	}
	data->handle = handle;
	if (IS_ENABLED(CONFIG_PM)) {
		const sl_rail_timer_sync_config_t timer_sync = SL_RAIL_TIMER_SYNC_DEFAULT;

		/* RAIL keeps the SoC out of EM2 while the radio is busy and its clock in sync. */
		if (sl_rail_config_sleep(handle, &timer_sync) != SL_RAIL_STATUS_NO_ERROR ||
		    sl_rail_init_power_manager() != SL_RAIL_STATUS_NO_ERROR) {
			LOG_ERR("RAIL sleep setup failed");
			return -EIO;
		}
	}
	sl_rail_util_pa_init();

	status = sl_rail_config_cal(handle, SL_RAIL_CAL_ALL);
	if (status == SL_RAIL_STATUS_NO_ERROR) {
		status = sl_rail_config_events(handle, SL_RAIL_EVENTS_ALL, EVENTS_NORMAL);
	}
	if (status == SL_RAIL_STATUS_NO_ERROR) {
		status = sl_rail_zwave_init(handle, &zwave_config);
	}
	if (status != SL_RAIL_STATUS_NO_ERROR) {
		LOG_ERR("RAIL Z-Wave setup failed: %d", (int)status);
		return -EIO;
	}

	ret = efr32_config_region(data, ZWAVE_RADIO_REGION_EU);
	if (ret != 0) {
		LOG_ERR("region setup failed");
		return ret;
	}

	if (sl_rail_util_pa_post_init(handle, SL_RAIL_TX_PA_MODE_SUB_GHZ) !=
		    SL_RAIL_STATUS_NO_ERROR ||
	    sl_rail_set_tx_transitions(handle, &to_rx) != SL_RAIL_STATUS_NO_ERROR ||
	    sl_rail_set_rx_transitions(handle, &to_rx) != SL_RAIL_STATUS_NO_ERROR) {
		LOG_ERR("RAIL PA or transitions setup failed");
		return -EIO;
	}
	return efr32_set_tx_power(dev, CONFIG_ZWAVE_RADIO_SILABS_EFR32_TX_POWER_DBM);
}

DEVICE_DT_INST_DEFINE(0, efr32_init, NULL, &efr32_data, NULL, POST_KERNEL,
		      CONFIG_ZWAVE_RADIO_INIT_PRIORITY, &efr32_api);
