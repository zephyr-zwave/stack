/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What every Z-Wave node sample does: starting, inclusion, Identify on led1, learn mode
 *	  on a press of sw1, factory reset on holding it for 5 s, the ``zwave`` shell command.
 */

#ifndef ZWAVE_SAMPLES_COMMON_NODE_H_
#define ZWAVE_SAMPLES_COMMON_NODE_H_

#include <stdbool.h>
#include <zephyr/zwave/app.h>

/**
 * @brief Start the node with the network state in flash; out of a network, in SmartStart Learn
 *	  Mode. Confirms new firmware.
 *
 * @param info What the node is; must stay valid.
 * @param cb Callbacks, with @ref node_event and @ref node_identify; must stay valid.
 * @return 0, or a negative errno.
 */
int node_start(const struct zwave_app_info *info, const struct zwave_app_cb *cb);

/** The @c event callback: print it, and return to SmartStart Learn Mode out of a network. */
void node_event(enum zwave_nwk_event event);

/** The @c identify callback: led1. */
void node_identify(bool on);

/** Measure the battery now and then every hour, and report it. Needs CONFIG_ZWAVE_APP_BATTERY. */
void battery_start(void);

#endif /* ZWAVE_SAMPLES_COMMON_NODE_H_ */
