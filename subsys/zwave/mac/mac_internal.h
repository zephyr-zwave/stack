/*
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

/**
 * @brief Size of the FCS the radio appends at @p rate (G.9959 clauses 8.1.3.8, 8.1.3.9).
 *
 * @param rate Data rate.
 * @return 1 or 2.
 */
uint8_t zwave_mac_fcs_size(enum zwave_radio_rate rate);

/**
 * @brief aMacMaxMSDUSizeX (G.9959 Table 8-18).
 *
 * @param rate Data rate.
 * @param multicast Whether the MPDU is multicast.
 * @return Largest MSDU in bytes.
 */
uint8_t zwave_mac_max_msdu(enum zwave_radio_rate rate, bool multicast);

#endif /* ZEPHYR_SUBSYS_ZWAVE_MAC_MAC_INTERNAL_H_ */
