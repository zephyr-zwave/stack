/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Measures the supply voltage and reports it as the battery level.
 */

#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include "node.h"

/** The ADC input is AVDD divided by 4 (boards/zgm230_rb4205b.overlay). */
#define SUPPLY_DIVIDER 4
/** Voltage of an empty battery, two alkaline cells in series. */
#define EMPTY_MV       2000
/** Voltage of a full one. */
#define FULL_MV        3000
/** Time between measurements. */
#define PERIOD         K_HOURS(1)

static const struct adc_dt_spec supply = ADC_DT_SPEC_GET(DT_PATH(zephyr_user));

static void measure(struct k_work *work)
{
	uint16_t raw = 0;
	struct adc_sequence seq = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
	};
	int32_t mv;
	int ret;

	k_work_schedule(k_work_delayable_from_work(work), PERIOD);

	(void)adc_sequence_init_dt(&supply, &seq);
	ret = adc_read_dt(&supply, &seq);
	mv = raw;
	if (ret == 0) {
		ret = adc_raw_to_millivolts_dt(&supply, &mv);
	}
	if (ret != 0) {
		printk("battery measurement failed: %d\n", ret);
		return;
	}
	mv *= SUPPLY_DIVIDER;
	printk("battery %d mV\n", mv);
	/* shortcut: linear in the voltage, use the cell's discharge curve in a product */
	zwave_app_battery_update(CLAMP((mv - EMPTY_MV) * 100 / (FULL_MV - EMPTY_MV), 0, 100));
}

static K_WORK_DELAYABLE_DEFINE(measure_work, measure);

void battery_start(void)
{
	int ret = adc_is_ready_dt(&supply) ? adc_channel_setup_dt(&supply) : -ENODEV;

	if (ret != 0) {
		printk("battery measurement unavailable: %d\n", ret);
		return;
	}
	k_work_schedule(&measure_work, K_NO_WAIT);
}
