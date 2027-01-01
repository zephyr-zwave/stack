/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Helpers shared by the Z-Wave MAC sources.
 */

#ifndef ZEPHYR_SUBSYS_ZWAVE_MAC_MAC_INTERNAL_H_
#define ZEPHYR_SUBSYS_ZWAVE_MAC_MAC_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/zwave/mac.h>

/** Whether a frequency plan has channel configuration 3 (G.9959 Table 7-3). */
static inline bool zwave_mac_region_ch3(enum zwave_radio_region region)
{
	return region == ZWAVE_RADIO_REGION_JP || region == ZWAVE_RADIO_REGION_KR;
}

/** Whether a MAC's frequency plan has channel configuration 3. */
static inline bool zwave_mac_ch3(const struct zwave_mac *mac)
{
	return zwave_mac_region_ch3(mac->region);
}

/** Whether a frequency plan has Long Range only: channel configuration 3 of 5009 Table 5.3. */
static inline bool zwave_mac_region_lr(enum zwave_radio_region region)
{
	return region == ZWAVE_RADIO_REGION_US_LR || region == ZWAVE_RADIO_REGION_EU_LR;
}

/**
 * @brief The frequency plan of the same place for one of the two networks.
 *
 * @param region The plan in use.
 * @param lr Whether Long Range is wanted, with both of its channels, or classic Z-Wave.
 * @return The plan; @p region if there is no other.
 */
static inline enum zwave_radio_region zwave_mac_region_for(enum zwave_radio_region region, bool lr)
{
	switch (region) {
	case ZWAVE_RADIO_REGION_US:
	case ZWAVE_RADIO_REGION_US_LR:
		return lr ? ZWAVE_RADIO_REGION_US_LR : ZWAVE_RADIO_REGION_US;
	case ZWAVE_RADIO_REGION_EU:
	case ZWAVE_RADIO_REGION_EU_LR:
		return lr ? ZWAVE_RADIO_REGION_EU_LR : ZWAVE_RADIO_REGION_EU;
	default:
		return region;
	}
}

/**
 * @brief Size of the FCS the radio appends at @p rate (G.9959 clauses 8.1.3.8, 8.1.3.9).
 *
 * @param rate Data rate.
 * @return 1 or 2.
 */
uint8_t zwave_mac_fcs_size(enum zwave_radio_rate rate);

/**
 * @brief aMacMaxMSDUSizeX (G.9959 Table 8-18), or what fits in a frame of Long Range.
 *
 * @param rate Data rate.
 * @param multicast Whether the MPDU is multicast.
 * @return Largest MSDU in bytes.
 */
uint8_t zwave_mac_max_msdu(enum zwave_radio_rate rate, bool multicast);

/**
 * @brief The node a frame came from over the air: its source, or the repeater that passed it on.
 *
 * In the network layer, whose headers tell.
 *
 * @param f The received MPDU.
 * @return NodeID.
 */
uint8_t zwave_nwk_transmitter(const struct zwave_mac_frame *f);

/**
 * @brief Whether a frame comes over the link that CONFIG_ZWAVE_NWK_TEST_LINK_CUT cuts.
 *
 * @param f The received MPDU.
 * @return true to drop it.
 */
bool zwave_nwk_test_link_is_cut(const struct zwave_mac_frame *f);

#endif /* ZEPHYR_SUBSYS_ZWAVE_MAC_MAC_INTERNAL_H_ */
