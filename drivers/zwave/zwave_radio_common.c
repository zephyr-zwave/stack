/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Frequency plans and transmit checks shared by the Z-Wave radio drivers.
 */

#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/sys/util.h>

/** R1 and R2 on one channel. */
#define RATES_R1_R2 (BIT(ZWAVE_RADIO_RATE_R1) | BIT(ZWAVE_RADIO_RATE_R2))

/** R1, R2 and R3 on one channel. */
#define RATES_ALL (RATES_R1_R2 | BIT(ZWAVE_RADIO_RATE_R3))

/** R3 only. */
#define RATES_R3 BIT(ZWAVE_RADIO_RATE_R3)

/** A channel at @p khz kHz carrying @p r. */
#define CH(khz, r) {.freq_hz = (khz) * 1000U, .rates = (r)}

/** Frequency plans, 5005 Table 3.1: channels F1, F2, F3. */
static const struct zwave_radio_channel plans[ZWAVE_RADIO_REGION_COUNT][ZWAVE_RADIO_MAX_CHANNELS] =
	{
		[ZWAVE_RADIO_REGION_ANZ] = {CH(919800, RATES_R3), CH(921400, RATES_R1_R2)},
		[ZWAVE_RADIO_REGION_CN] = {CH(868400, RATES_ALL)},
		[ZWAVE_RADIO_REGION_EU] = {CH(869850, RATES_R3), CH(868400, RATES_R1_R2)},
		[ZWAVE_RADIO_REGION_HK] = {CH(919800, RATES_R3), CH(919800, RATES_R1_R2)},
		[ZWAVE_RADIO_REGION_IL] = {CH(916000, RATES_ALL)},
		[ZWAVE_RADIO_REGION_IN] = {CH(865200, RATES_ALL)},
		[ZWAVE_RADIO_REGION_JP] = {CH(922500, RATES_R3), CH(923900, RATES_R3),
					   CH(926300, RATES_R3)},
		[ZWAVE_RADIO_REGION_KR] = {CH(920900, RATES_R3), CH(921700, RATES_R3),
					   CH(923100, RATES_R3)},
		[ZWAVE_RADIO_REGION_RU] = {CH(869000, RATES_ALL)},
		[ZWAVE_RADIO_REGION_US] = {CH(916000, RATES_R3), CH(908400, RATES_R1_R2)},
};

const struct zwave_radio_channel *zwave_radio_region_channel(enum zwave_radio_region region,
							     uint8_t channel)
{
	if (region >= ZWAVE_RADIO_REGION_COUNT || channel >= ZWAVE_RADIO_MAX_CHANNELS) {
		return NULL;
	}

	return &plans[region][channel];
}

int zwave_radio_check_tx(enum zwave_radio_region region, uint8_t channel,
			 enum zwave_radio_rate rate, uint8_t len)
{
	const struct zwave_radio_channel *ch = zwave_radio_region_channel(region, channel);
	unsigned int max = (rate == ZWAVE_RADIO_RATE_R3)
				   ? ZWAVE_RADIO_MAX_FRAME_SIZE - ZWAVE_RADIO_FCS_SIZE_R3
				   : ZWAVE_RADIO_MAX_FRAME_SIZE_R1_R2 - ZWAVE_RADIO_FCS_SIZE_R1_R2;

	if (ch == NULL || rate >= ZWAVE_RADIO_RATE_COUNT || (ch->rates & BIT(rate)) == 0 ||
	    len == 0 || len > max) {
		return -EINVAL;
	}

	return 0;
}
