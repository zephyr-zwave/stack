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
 * @param a A remote radio.
 * @param b Another one.
 * @param blocked Whether frames between them are lost.
 */
void zwave_radio_remote_block(const struct device *a, const struct device *b, bool blocked);

/**
 * @brief Send a beam from a remote radio and wait for it to end.
 *
 * The radio must be started.
 *
 * @param from The sending radio.
 * @param node_id NodeID to wake, or 0xFF.
 * @param home_id_hash HomeID hash.
 * @param duration_ms How long it lasts, at most; it ends within one fragment of that.
 * @retval 0 Sent.
 * @retval -EIO The radio failed.
 */
int zwave_radio_remote_beam(const struct device *from, uint8_t node_id, uint8_t home_id_hash,
			    uint32_t duration_ms);

#endif /* ZWAVE_TESTS_BSIM_ZWAVE_RADIO_REMOTE_H_ */
