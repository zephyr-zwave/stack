/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of app*.c share.
 */

#include "app_common.h"

int switch_cb_state;

int identify_ons;

bool identify_on;

int64_t identify_since, identify_ms;

void on_switch(bool on)
{
	switch_cb_state = on;
}

void on_identify(bool on)
{
	identify_ons += on;
	if (on) {
		identify_since = k_uptime_get();
	} else if (identify_on) {
		identify_ms = k_uptime_get() - identify_since;
	}
	identify_on = on;
}

void before(void)
{
	harness_start(&info, &cb);
	switch_cb_state = -1;
	identify_ons = 0;
}

void reboot(void)
{
	int err;
	zwave_radio_stop(radio_b);
	k_sleep(SETTLE);
	err = zwave_app_init(radio_b, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = settings_load();
	TEST_ASSERT(err == 0, "settings_load failed (err %d)", err);
	err = zwave_app_resume();
	TEST_ASSERT(err == 0, "zwave_app_resume failed (err %d)", err);
}

void s2_bootstrap(void)
{
	s2_bootstrap_keys(0x01);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_UNAUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_UNAUTH");
}
