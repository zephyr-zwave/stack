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

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_ZWAVE_RADIO_SIM_H_ */
