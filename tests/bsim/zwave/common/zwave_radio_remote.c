/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave radio driver whose radio is on another simulated device.
 */

#define DT_DRV_COMPAT zephyr_zwave_radio_remote

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <bs_tracing.h>
#include <bsim_args_runner.h>

#include "bridge_msg.h"
#include "zwave_radio_remote.h"

/** Remote radios, on devices 1 to this. */
#define REMOTE_COUNT      DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT)
/** Received frames queued per radio, as in the EFR32 driver. */
#define REMOTE_RX_QUEUE   4
/** Stack of the threads below; test callbacks run on it. */
#define REMOTE_STACK_SIZE 4096
/** Priority of the callbacks: that of the system work queue, where drivers call them. */
#define REMOTE_CB_PRIO    CONFIG_SYSTEM_WORKQUEUE_PRIORITY
/** Priority of the pump: above everything that waits for it. */
#define REMOTE_PUMP_PRIO  K_HIGHEST_THREAD_PRIO

/** Per-instance state. */
struct remote_data {
	/** The device, for callbacks. */
	const struct device *dev;
	/** Whether the receiver is on. */
	bool started;
	/** Receive callback. */
	zwave_radio_rx_cb_t cb;
	/** Argument of @ref cb. */
	void *user_data;
	/** Serializes API calls. */
	struct k_mutex lock;
	/** Given when the result of a request arrives. */
	struct k_sem done;
	/** That result. */
	struct bridge_msg result;
	/** Frames received but not yet given to @ref cb. */
	struct k_msgq rxq;
	/** Storage of @ref rxq. */
	struct bridge_msg rxq_buf[REMOTE_RX_QUEUE];
	/** Hands queued frames to @ref cb. */
	struct k_work rx_work;
	/** Runs @ref rx_work: each remote node has its own, as real ones would. */
	struct k_work_q workq;
	/** The last frame it sent. */
	struct bridge_msg last_tx;
	/** The radio it cannot hear, or NULL. */
	struct remote_data *cut;
	/** Channels it finds busy, as a bit mask. */
	uint8_t busy;
	/** Data rates it cannot hear, as a bit mask. */
	uint8_t deaf;
	/** The next frame it sends is to have a wrong FCS. */
	bool bad_fcs;
	/** Noise it measures, in dBm, or 0 if it cannot. */
	int8_t noise_dbm;
};

static struct remote_data remotes[REMOTE_COUNT];
static struct bridge_link links[REMOTE_COUNT];
static K_THREAD_STACK_ARRAY_DEFINE(workq_stacks, REMOTE_COUNT, REMOTE_STACK_SIZE);
static K_THREAD_STACK_DEFINE(pump_stack, REMOTE_STACK_SIZE);
static struct k_thread pump_thread;

/** Give each queued frame to the callback. */
static void remote_rx_work(struct k_work *work)
{
	struct remote_data *data = CONTAINER_OF(work, struct remote_data, rx_work);
	struct bridge_msg msg;

	while (k_msgq_get(&data->rxq, &msg, K_NO_WAIT) == 0) {
		const struct zwave_radio_rx_frame frame = {
			.psdu = msg.psdu,
			.len = msg.len,
			.channel = msg.channel,
			.rate = msg.rate,
			.rssi_dbm = msg.rssi_dbm,
		};

		if (data->started && data->cb != NULL) {
			data->cb(data->dev, &frame, data->user_data);
		}
	}
}

/** Handle one message from a bridge. */
static void remote_handle(struct remote_data *data, const struct bridge_msg *msg)
{
	if (msg->type == BRIDGE_RESULT) {
		data->result = *msg;
		k_sem_give(&data->done);
		return;
	}
	if (!data->started || (data->deaf & BIT(msg->rate)) != 0 ||
	    (data->cut != NULL && data->cut->last_tx.len == msg->len &&
	     memcmp(data->cut->last_tx.psdu, msg->psdu, msg->len) == 0)) {
		return;
	}
	if (k_msgq_put(&data->rxq, msg, K_NO_WAIT) == 0) {
		k_work_submit_to_queue(&data->workq, &data->rx_work);
	}
}

/** Take the messages of every bridge as their time comes. */
static void remote_pump(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		for (size_t i = 0; i < REMOTE_COUNT; i++) {
			const struct bridge_msg *msg;

			while ((msg = bridge_receive(&links[i])) != NULL) {
				remote_handle(&remotes[i], msg);
			}
		}
		k_usleep(BRIDGE_POLL_US);
	}
}

/** Send a request and wait for its result; the caller holds the lock. */
static int remote_request(struct remote_data *data, struct bridge_msg *msg)
{
	k_sem_reset(&data->done);
	bridge_send(&links[data - remotes], msg);
	k_sem_take(&data->done, K_FOREVER);

	return data->result.arg;
}

/** The same for a request with only an argument. */
static int remote_call(const struct device *dev, enum bridge_msg_type type, int32_t arg)
{
	struct remote_data *data = dev->data;
	struct bridge_msg msg = {.type = type, .arg = arg};
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = remote_request(data, &msg);
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_set_region */
static int remote_set_region(const struct device *dev, enum zwave_radio_region region)
{
	return remote_call(dev, BRIDGE_SET_REGION, region);
}

/** @copydoc zwave_radio_set_tx_power */
static int remote_set_tx_power(const struct device *dev, int8_t dbm)
{
	return remote_call(dev, BRIDGE_SET_TX_POWER, dbm);
}

/** @copydoc zwave_radio_start */
static int remote_start(const struct device *dev, zwave_radio_rx_cb_t cb, void *user_data)
{
	struct remote_data *data = dev->data;
	struct bridge_msg msg = {.type = BRIDGE_START};
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = remote_request(data, &msg);
	if (ret == 0) {
		data->cb = cb;
		data->user_data = user_data;
		data->started = true;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_stop */
static int remote_stop(const struct device *dev)
{
	struct remote_data *data = dev->data;
	struct bridge_msg msg = {.type = BRIDGE_STOP};
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->started = false;
	ret = remote_request(data, &msg);
	k_msgq_purge(&data->rxq);
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_tx */
static int remote_tx(const struct device *dev, uint8_t channel, enum zwave_radio_rate rate,
		     const uint8_t *psdu, uint8_t len, uint32_t flags)
{
	struct remote_data *data = dev->data;
	struct bridge_msg msg = {
		.type = BRIDGE_TX,
		.arg = flags,
		.channel = channel,
		.rate = rate,
		.len = len,
	};
	int ret;

	if ((flags & ZWAVE_RADIO_TX_CCA) != 0 && (data->busy & BIT(channel)) != 0) {
		return -EBUSY;
	}

	/* The driver at the other end refuses such a length; do not overrun the message. */
	memcpy(msg.psdu, psdu, MIN(len, sizeof(msg.psdu)));

	k_mutex_lock(&data->lock, K_FOREVER);
	msg.bad_fcs = data->bad_fcs;
	data->bad_fcs = false;
	data->last_tx = msg;
	ret = remote_request(data, &msg);
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_receive_beam */
static int remote_receive_beam(const struct device *dev, uint16_t node_id,
			       struct zwave_radio_beam *beam)
{
	struct remote_data *data = dev->data;
	struct bridge_msg msg = {.type = BRIDGE_RECEIVE_BEAM, .arg = node_id};
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = remote_request(data, &msg);
	*beam = data->result.beam;
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_tx_beam */
static int remote_tx_beam(const struct device *dev, uint8_t channel,
			  const struct zwave_radio_beam *beam, uint32_t duration_ms)
{
	struct remote_data *data = dev->data;
	struct bridge_msg msg = {
		.type = BRIDGE_BEAM,
		.arg = duration_ms,
		.channel = channel,
		.beam = *beam,
	};
	int ret;

	if ((data->busy & BIT(channel)) != 0) {
		return -EBUSY;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = remote_request(data, &msg);
	k_mutex_unlock(&data->lock);

	return ret;
}

/** @copydoc zwave_radio_get_rssi */
static int remote_get_rssi(const struct device *dev, uint8_t channel, int8_t *dbm)
{
	const struct remote_data *data = dev->data;

	ARG_UNUSED(channel);

	*dbm = data->noise_dbm;

	return data->noise_dbm == 0 ? -EAGAIN : 0;
}

void zwave_radio_remote_set_noise(const struct device *dev, int8_t dbm)
{
	struct remote_data *data = dev->data;

	data->noise_dbm = dbm;
}

void zwave_radio_remote_corrupt_fcs(const struct device *dev)
{
	struct remote_data *data = dev->data;

	data->bad_fcs = true;
}

void zwave_radio_remote_set_busy(const struct device *dev, uint8_t channels)
{
	struct remote_data *data = dev->data;

	data->busy = channels;
}

void zwave_radio_remote_set_deaf(const struct device *dev, uint8_t rates)
{
	struct remote_data *data = dev->data;

	data->deaf = rates;
}

void zwave_radio_remote_block(const struct device *a, const struct device *b, bool blocked)
{
	struct remote_data *da = a->data;
	struct remote_data *db = b->data;

	__ASSERT_NO_MSG(da->dev == a && db->dev == b);
	da->cut = blocked ? db : NULL;
	db->cut = blocked ? da : NULL;
}

/** Driver API of a remote radio. */
static DEVICE_API(zwave_radio, remote_api) = {
	.set_region = remote_set_region,
	.set_tx_power = remote_set_tx_power,
	.start = remote_start,
	.stop = remote_stop,
	.tx = remote_tx,
	.receive_beam = remote_receive_beam,
	.tx_beam = remote_tx_beam,
	.get_rssi = remote_get_rssi,
};

/** Set up one radio, and with the last one the links to all; does nothing in a bridge. */
static int remote_init(const struct device *dev)
{
	struct remote_data *data = dev->data;
	size_t i = data - remotes;

	if (get_device_nbr() != BRIDGE_TEST_DEV) {
		return 0;
	}
	data->dev = dev;
	k_mutex_init(&data->lock);
	k_sem_init(&data->done, 0, 1);
	k_msgq_init(&data->rxq, (char *)data->rxq_buf, sizeof(data->rxq_buf[0]), REMOTE_RX_QUEUE);
	k_work_init(&data->rx_work, remote_rx_work);
	k_work_queue_start(&data->workq, workq_stacks[i], K_THREAD_STACK_SIZEOF(workq_stacks[i]),
			   REMOTE_CB_PRIO, NULL);

	if (i == REMOTE_COUNT - 1) {
		bridge_open(links, BRIDGE_TEST_DEV + 1, REMOTE_COUNT);
		k_thread_create(&pump_thread, pump_stack, K_THREAD_STACK_SIZEOF(pump_stack),
				remote_pump, NULL, NULL, NULL, REMOTE_PUMP_PRIO, 0, K_NO_WAIT);
	}

	return 0;
}

/** Define instance @p n. */
#define REMOTE_DEFINE(n)                                                                           \
	DEVICE_DT_INST_DEFINE(n, remote_init, NULL, &remotes[n], NULL, POST_KERNEL,                \
			      CONFIG_ZWAVE_RADIO_INIT_PRIORITY, &remote_api);

DT_INST_FOREACH_STATUS_OKAY(REMOTE_DEFINE)
