/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test controls of the remote Z-Wave radios.
 */

#ifndef ZWAVE_TESTS_BSIM_ZWAVE_RADIO_REMOTE_H_
#define ZWAVE_TESTS_BSIM_ZWAVE_RADIO_REMOTE_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

/**
 * @brief Cut or restore the link between two remote radios, in both directions.
 *
 * shortcut: a frame is dropped when it equals the last one the other radio sent, so a third
 * radio must not send that same frame; move this to the channel model if a test needs it.
 *
 * @param a A remote radio; not the local one, which has no such link.
 * @param b Another one.
 * @param blocked Whether frames between them are lost.
 */
void zwave_radio_remote_block(const struct device *a, const struct device *b, bool blocked);

/**
 * @brief Make a remote radio find channels busy: frames after a CCA and beams return -EBUSY.
 *
 * @param dev A remote radio.
 * @param channels Bit mask of the busy channels; 0 for none.
 */
void zwave_radio_remote_set_busy(const struct device *dev, uint8_t channels);

#endif /* ZWAVE_TESTS_BSIM_ZWAVE_RADIO_REMOTE_H_ */
