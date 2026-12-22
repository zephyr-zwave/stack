/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Simulated Z-Wave radio.
 *
 * Every instance in the image shares one ideal medium: a frame sent by one started instance
 * reaches every other started instance on the same frequency plan, at once, without loss.
 * Each instance receives on every channel of its plan, as @ref zwave_radio_start asks.
 * Tests can cut links between instances with zwave_radio_sim_block().
 */

#define DT_DRV_COMPAT zephyr_zwave_radio_sim

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/drivers/zwave_radio_sim.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/slist.h>

LOG_MODULE_REGISTER(zwave_radio_sim, CONFIG_ZWAVE_RADIO_LOG_LEVEL);

/** Signal strength reported for every received frame, in dBm. */
#define SIM_RSSI_DBM (-50)

/** A frame waiting in a receiver's queue. */
struct sim_frame {
	/** The PSDU, without FCS. */
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	/** Length of @ref psdu. */
	uint8_t len;
	/** Channel index it was sent on. */
	uint8_t channel;
	/** Data rate it was sent at. */
	enum zwave_radio_rate rate;
};

/** NodeID of a beam for every node. */
#define BEAM_BROADCAST 0xFF

/** Per-instance state. */
struct sim_data {
	/** Node in @ref sim_radios. */
	sys_snode_t node;
	/** The device, for callbacks. */
	const struct device *dev;
	/** Selected frequency plan. */
	enum zwave_radio_region region;
	/** Whether the receiver is on. */
	bool started;
	/** Receive callback. */
	zwave_radio_rx_cb_t cb;
	/** Argument of @ref cb. */
	void *user_data;
	/** Frames received but not yet given to @ref cb. */
	struct k_msgq rxq;
	/** Storage of @ref rxq. */
	struct sim_frame rxq_buf[CONFIG_ZWAVE_RADIO_SIM_RX_QUEUE_SIZE];
	/** Hands queued frames to @ref cb in thread context. */
	struct k_work rx_work;
	/** Instances this one cannot hear or reach, as BIT(index). */
	uint32_t blocked;
	/** Index of this instance, for @ref blocked. */
	uint8_t index;
	/** The last beam this instance sent. */
	struct zwave_radio_beam beam;
	/** Uptime at which @ref beam ends, in ms. */
	int64_t beam_end;
};

/** Every instance, the medium's listeners. */
static sys_slist_t sim_radios = SYS_SLIST_STATIC_INIT(&sim_radios);

/** Guards @ref sim_radios and each instance's @c started, @c cb and @c region. */
static K_MUTEX_DEFINE(sim_lock);

/** Give each queued frame to the instance's callback. */
static void sim_rx_work(struct k_work *work)
{
	struct sim_data *data = CONTAINER_OF(work, struct sim_data, rx_work);
	struct sim_frame f;

	while (k_msgq_get(&data->rxq, &f, K_NO_WAIT) == 0) {
		struct zwave_radio_rx_frame frame = {
			.psdu = f.psdu,
			.len = f.len,
			.channel = f.channel,
			.rate = f.rate,
			.rssi_dbm = SIM_RSSI_DBM,
		};

		/* A stop between queueing and here drops the frame, like a radio turned off. */
		if (data->started && data->cb != NULL) {
			data->cb(data->dev, &frame, data->user_data);
		}
	}
}

/** @copydoc zwave_radio_set_region */
static int sim_set_region(const struct device *dev, enum zwave_radio_region region)
{
	struct sim_data *data = dev->data;

	if (region >= ZWAVE_RADIO_REGION_COUNT) {
		return -EINVAL;
	}
	if (data->started) {
		return -EBUSY;
	}
	data->region = region;

	return 0;
}

/** @copydoc zwave_radio_set_tx_power */
static int sim_set_tx_power(const struct device *dev, int8_t dbm)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(dbm);

	return 0;
}

/** @copydoc zwave_radio_start */
static int sim_start(const struct device *dev, zwave_radio_rx_cb_t cb, void *user_data)
{
	struct sim_data *data = dev->data;
	int ret = 0;

	k_mutex_lock(&sim_lock, K_FOREVER);
	if (data->started) {
		ret = -EALREADY;
	} else {
		data->cb = cb;
		data->user_data = user_data;
		data->started = true;
	}
	k_mutex_unlock(&sim_lock);

	return ret;
}

/** @copydoc zwave_radio_stop */
static int sim_stop(const struct device *dev)
{
	struct sim_data *data = dev->data;

	k_mutex_lock(&sim_lock, K_FOREVER);
	data->started = false;
	k_msgq_purge(&data->rxq);
	k_mutex_unlock(&sim_lock);

	return 0;
}

/** @copydoc zwave_radio_tx */
static int sim_tx(const struct device *dev, uint8_t channel, enum zwave_radio_rate rate,
		  const uint8_t *psdu, uint8_t len, uint32_t flags)
{
	struct sim_data *data = dev->data;
	struct sim_frame f = {.len = len, .channel = channel, .rate = rate};
	struct sim_data *rx;
	int ret;

	ARG_UNUSED(flags); /* The ideal medium is always clear. */

	ret = zwave_radio_check_tx(data->region, channel, rate, len);
	if (ret != 0) {
		return ret;
	}
	memcpy(f.psdu, psdu, len);

	k_mutex_lock(&sim_lock, K_FOREVER);
	if (!data->started) {
		k_mutex_unlock(&sim_lock);
		return -ENETDOWN;
	}
	SYS_SLIST_FOR_EACH_CONTAINER(&sim_radios, rx, node) {
		if (rx == data || !rx->started || rx->region != data->region ||
		    (data->blocked & BIT(rx->index)) != 0) {
			continue;
		}
		if (k_msgq_put(&rx->rxq, &f, K_NO_WAIT) != 0) {
			LOG_WRN("%s: RX queue full, frame lost", rx->dev->name);
			continue;
		}
		k_work_submit(&rx->rx_work);
	}
	k_mutex_unlock(&sim_lock);

	return 0;
}

/** @copydoc zwave_radio_receive_beam */
static int sim_receive_beam(const struct device *dev, uint8_t node_id,
			    struct zwave_radio_beam *beam)
{
	struct sim_data *data = dev->data;
	struct sim_data *tx;
	int ret = -ENOMSG;

	k_mutex_lock(&sim_lock, K_FOREVER);
	if (data->started) {
		k_mutex_unlock(&sim_lock);
		return -EBUSY;
	}
	SYS_SLIST_FOR_EACH_CONTAINER(&sim_radios, tx, node) {
		if (tx != data && tx->region == data->region &&
		    (data->blocked & BIT(tx->index)) == 0 && k_uptime_get() < tx->beam_end &&
		    (tx->beam.node_id == node_id || tx->beam.node_id == BEAM_BROADCAST)) {
			*beam = tx->beam;
			ret = 0;
			break;
		}
	}
	k_mutex_unlock(&sim_lock);

	return ret;
}

/** Driver API of the simulated radio. */
static DEVICE_API(zwave_radio, sim_api) = {
	.set_region = sim_set_region,
	.set_tx_power = sim_set_tx_power,
	.start = sim_start,
	.stop = sim_stop,
	.tx = sim_tx,
	.receive_beam = sim_receive_beam,
};

void zwave_radio_sim_beam(const struct device *from, uint8_t node_id, uint8_t home_id_hash,
			  uint32_t duration_ms)
{
	struct sim_data *data = from->data;

	k_mutex_lock(&sim_lock, K_FOREVER);
	data->beam = (struct zwave_radio_beam){.node_id = node_id, .home_id_hash = home_id_hash};
	data->beam_end = k_uptime_get() + duration_ms;
	k_mutex_unlock(&sim_lock);
}

void zwave_radio_sim_block(const struct device *a, const struct device *b, bool blocked)
{
	struct sim_data *da = a->data;
	struct sim_data *db = b->data;

	k_mutex_lock(&sim_lock, K_FOREVER);
	WRITE_BIT(da->blocked, db->index, blocked);
	WRITE_BIT(db->blocked, da->index, blocked);
	k_mutex_unlock(&sim_lock);
}

/** Join the medium. */
static int sim_init(const struct device *dev)
{
	struct sim_data *data = dev->data;
	static uint8_t count;

	data->dev = dev;
	data->index = count++;
	data->region = ZWAVE_RADIO_REGION_EU;
	k_msgq_init(&data->rxq, (char *)data->rxq_buf, sizeof(struct sim_frame),
		    ARRAY_SIZE(data->rxq_buf));
	k_work_init(&data->rx_work, sim_rx_work);

	k_mutex_lock(&sim_lock, K_FOREVER);
	sys_slist_append(&sim_radios, &data->node);
	k_mutex_unlock(&sim_lock);

	return 0;
}

/** Define instance @p n. */
#define SIM_DEFINE(n)                                                                              \
	static struct sim_data sim_data_##n;                                                       \
	DEVICE_DT_INST_DEFINE(n, sim_init, NULL, &sim_data_##n, NULL, POST_KERNEL,                 \
			      CONFIG_ZWAVE_RADIO_INIT_PRIORITY, &sim_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_DEFINE)
