/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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

/**
 * @brief Make a remote radio lose the frames of some data rates, as over a weak link.
 *
 * @param dev A remote radio.
 * @param rates Bit mask of @ref zwave_radio_rate; 0 for none.
 */
void zwave_radio_remote_set_deaf(const struct device *dev, uint8_t rates);

/**
 * @brief Set the noise a remote radio measures on its channels.
 *
 * @param dev A remote radio.
 * @param dbm The noise, in dBm; 0 for a radio that cannot measure it.
 */
void zwave_radio_remote_set_noise(const struct device *dev, int8_t dbm);

/**
 * @brief Send the next frame of a remote radio with a wrong FCS.
 *
 * @param dev The radio.
 */
void zwave_radio_remote_corrupt_fcs(const struct device *dev);

#endif /* ZWAVE_TESTS_BSIM_ZWAVE_RADIO_REMOTE_H_ */
