/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A test of the Z-Wave stack, selected with -testid.
 */

#ifndef ZWAVE_TESTS_BSIM_ZWAVE_TEST_H_
#define ZWAVE_TESTS_BSIM_ZWAVE_TEST_H_

#include <string.h>
#include <zephyr/kernel.h>

#include <babblekit/testcase.h>

/**
 * @brief Mark the test passed, and end the simulation.
 *
 * The device waits 1 ms first, which the PHY only grants once every device is in the simulation
 * and has reached that time: a test that takes no time would else end it while the others still
 * join, and they die of a broken pipe.
 */
#define ZWAVE_TEST_PASS_AND_EXIT(...)                                                              \
	do {                                                                                       \
		TEST_PASS(__VA_ARGS__);                                                            \
		k_sleep(K_MSEC(1));                                                                \
		bs_trace_silent_exit(0);                                                           \
	} while (false)

#endif /* ZWAVE_TESTS_BSIM_ZWAVE_TEST_H_ */
