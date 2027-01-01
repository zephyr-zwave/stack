/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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

/** Long Range only. */
#define RATES_LR1 BIT(ZWAVE_RADIO_RATE_LR1)

/** A channel at @p khz kHz carrying @p r. */
#define CH(khz, r) {.freq_hz = (khz) * 1000U, .rates = (r)}

/** How long a CCA listens, in µs: aPhyTurnaroundTimeRXTX (G.9959 Table 7-27). */
#define CCA_US 1000

/** Frequency plans, 5005 Table 3.1: channels F1, F2, F3; and Tables 4.1 and 4.2. */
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
		[ZWAVE_RADIO_REGION_US_LR_A] = {CH(916000, RATES_R3), CH(908400, RATES_R1_R2),
						CH(912000, RATES_LR1)},
		[ZWAVE_RADIO_REGION_US_LR_B] = {CH(916000, RATES_R3), CH(908400, RATES_R1_R2),
						CH(920000, RATES_LR1)},
		[ZWAVE_RADIO_REGION_US_LR] = {CH(912000, RATES_LR1), CH(920000, RATES_LR1)},
		[ZWAVE_RADIO_REGION_EU_LR_A] = {CH(869850, RATES_R3), CH(868400, RATES_R1_R2),
						CH(864000, RATES_LR1)},
		[ZWAVE_RADIO_REGION_EU_LR_B] = {CH(869850, RATES_R3), CH(868400, RATES_R1_R2),
						CH(866000, RATES_LR1)},
		[ZWAVE_RADIO_REGION_EU_LR] = {CH(864000, RATES_LR1), CH(866000, RATES_LR1)},
};

const char *const zwave_radio_region_names[ZWAVE_RADIO_REGION_COUNT] = {
	[ZWAVE_RADIO_REGION_ANZ] = "anz",         [ZWAVE_RADIO_REGION_CN] = "cn",
	[ZWAVE_RADIO_REGION_EU] = "eu",           [ZWAVE_RADIO_REGION_HK] = "hk",
	[ZWAVE_RADIO_REGION_IL] = "il",           [ZWAVE_RADIO_REGION_IN] = "in",
	[ZWAVE_RADIO_REGION_JP] = "jp",           [ZWAVE_RADIO_REGION_KR] = "kr",
	[ZWAVE_RADIO_REGION_RU] = "ru",           [ZWAVE_RADIO_REGION_US] = "us",
	[ZWAVE_RADIO_REGION_US_LR_A] = "us_lr_a", [ZWAVE_RADIO_REGION_US_LR_B] = "us_lr_b",
	[ZWAVE_RADIO_REGION_US_LR] = "us_lr",     [ZWAVE_RADIO_REGION_EU_LR_A] = "eu_lr_a",
	[ZWAVE_RADIO_REGION_EU_LR_B] = "eu_lr_b", [ZWAVE_RADIO_REGION_EU_LR] = "eu_lr",
};

const struct zwave_radio_channel *zwave_radio_region_channel(enum zwave_radio_region region,
							     uint8_t channel)
{
	if (region >= ZWAVE_RADIO_REGION_COUNT || channel >= ZWAVE_RADIO_MAX_CHANNELS) {
		return NULL;
	}

	return &plans[region][channel];
}

const struct zwave_radio_access *zwave_radio_region_access(enum zwave_radio_region region)
{
	static const struct zwave_radio_access none = {.listen_us = CCA_US, .max_dbm = INT8_MAX};
/* 25 mW e.r.p. in bands K, L, M and Q; the antenna is taken to be no better than a dipole. */
#define EU(...)                                                                                    \
	{                                                                                          \
		.listen_us = CCA_US, .max_dbm = 14, .answers_count = true,                         \
		.airtime_ms = {__VA_ARGS__}                                                        \
	}
/* In ms in any hour: 1 % on 866, 868.4 and 869.85 MHz, and 0.1 % on 864 MHz. */
#define DC_1  36000
#define DC_01 3600
	static const struct zwave_radio_access eu = EU(DC_1, DC_1);
	static const struct zwave_radio_access eu_lr_a = EU(DC_1, DC_1, DC_01);
	static const struct zwave_radio_access eu_lr_b = EU(DC_1, DC_1, DC_1);
	static const struct zwave_radio_access eu_lr = EU(DC_01, DC_1);
/* 360 s on a channel and 720 s in all: 240 s on each of three, less a last beam fragment. */
#define JP_MS 238000
	static const struct zwave_radio_access jp = {.listen_us = CCA_US,
						     .pause_ms = 2,
						     .max_dbm = INT8_MAX,
						     .airtime_ms = {JP_MS, JP_MS, JP_MS}};
	static const struct zwave_radio_access kr = {
		.listen_us = 5000, .pause_ms = 50, .max_dbm = INT8_MAX};

	switch (region) {
	case ZWAVE_RADIO_REGION_EU:
		return &eu;
	case ZWAVE_RADIO_REGION_EU_LR_A:
		return &eu_lr_a;
	case ZWAVE_RADIO_REGION_EU_LR_B:
		return &eu_lr_b;
	case ZWAVE_RADIO_REGION_EU_LR:
		return &eu_lr;
	case ZWAVE_RADIO_REGION_JP:
		return &jp;
	case ZWAVE_RADIO_REGION_KR:
		return &kr;
	default:
		return &none;
	}
}

int zwave_radio_check_tx(enum zwave_radio_region region, uint8_t channel,
			 enum zwave_radio_rate rate, uint8_t len)
{
	const struct zwave_radio_channel *ch = zwave_radio_region_channel(region, channel);
	static const uint8_t max[ZWAVE_RADIO_RATE_COUNT] = {
		[ZWAVE_RADIO_RATE_R1] =
			ZWAVE_RADIO_MAX_FRAME_SIZE_R1_R2 - ZWAVE_RADIO_FCS_SIZE_R1_R2,
		[ZWAVE_RADIO_RATE_R2] =
			ZWAVE_RADIO_MAX_FRAME_SIZE_R1_R2 - ZWAVE_RADIO_FCS_SIZE_R1_R2,
		[ZWAVE_RADIO_RATE_R3] = ZWAVE_RADIO_MAX_FRAME_SIZE_R3 - ZWAVE_RADIO_FCS_SIZE_R3,
		[ZWAVE_RADIO_RATE_LR1] = ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - ZWAVE_RADIO_FCS_SIZE_R3,
	};

	if (ch == NULL || rate >= ZWAVE_RADIO_RATE_COUNT || (ch->rates & BIT(rate)) == 0 ||
	    len == 0 || len > max[rate]) {
		return -EINVAL;
	}

	return 0;
}
