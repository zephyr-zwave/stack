/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of app*.c share.
 */

#ifndef ZWAVE_TESTS_BSIM_APP_COMMON_H_
#define ZWAVE_TESTS_BSIM_APP_COMMON_H_

#include <string.h>
#include <bootutil/image.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include "zwave_test.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/zwave/app.h>
#include "harness.h"
#include "zwave_radio_remote.h"

/** Generic Device Class: Binary Switch (5046 clause 7.3.5.9.1). */
#define GENERIC_SWITCH 0x10

static const struct zwave_app_info info = {
	.generic = GENERIC_SWITCH,
	.specific = 0x00,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	.installer_icon = 0x0701,
	.user_icon = 0x0700,
	.manufacturer_id = 0x1234,
	.product_type_id = 0x0001,
	.product_id = 0x0002,
	.firmware_id = 0x5678,
	.fw_version = 1,
	.fw_sub_version = 2,
	.hw_version = 3,
};

/** Switch state set by the stack, or -1. */
extern int switch_cb_state;

/** Times the Identify indicator was turned on. */
extern int identify_ons;

/** Whether it is on. */
extern bool identify_on;

/** Uptime at which it was turned on last, and how long it was on last, in ms. */
extern int64_t identify_since, identify_ms;

void on_switch(bool on);

void on_identify(bool on);

static const struct zwave_app_cb cb = {.switch_set = on_switch, .identify = on_identify};

void before(void);

/** Transport Service FCS initial value (G.9959 Table 10-1). */
#define TS_FCS_INIT 0x1D0F

/** Reboot the node under test: initialize it again and resume from storage. */
void reboot(void);

/** Bootstrap the node with S2 Unauthenticated. */
void s2_bootstrap(void);

#endif /* ZWAVE_TESTS_BSIM_APP_COMMON_H_ */
