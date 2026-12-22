/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test controls of the simulated Z-Wave radio.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_SIM_H_
#define ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_SIM_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Cut or restore the link between two simulated radios, in both directions.
 *
 * @param a A simulated radio.
 * @param b Another one.
 * @param blocked Whether frames between them are lost.
 */
void zwave_radio_sim_block(const struct device *a, const struct device *b, bool blocked);

/**
 * @brief Send a beam from a simulated radio; returns at once, with the beam on air.
 *
 * @param from The sending radio.
 * @param node_id NodeID to wake, or 0xFF.
 * @param home_id_hash HomeID hash.
 * @param duration_ms How long it lasts.
 */
void zwave_radio_sim_beam(const struct device *from, uint8_t node_id, uint8_t home_id_hash,
			  uint32_t duration_ms);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_SIM_H_ */
