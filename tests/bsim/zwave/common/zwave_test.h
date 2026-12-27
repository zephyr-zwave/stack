/*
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
 * @brief Define the test @p name, whose body follows, with @p before run ahead of it and
 *	  @p after behind it.
 *
 * The device that returns first ends the simulation. It waits 1 ms before, which the PHY only
 * grants once every device is in the simulation and has reached that time: a test that takes no
 * time would else end it while the others still join, and they die of a broken pipe.
 */
#define ZWAVE_TEST(name, before, after)                                                            \
	static void name##_body(void);                                                             \
	static void name(void)                                                                     \
	{                                                                                          \
		before();                                                                          \
		name##_body();                                                                     \
		after();                                                                           \
		TEST_PASS(#name);                                                                  \
		k_sleep(K_MSEC(1));                                                                \
		bs_trace_silent_exit(0);                                                           \
	}                                                                                          \
	static void name##_body(void)

/** For a test with nothing to run before or after it. */
static inline void zwave_no_fixture(void)
{
}

#endif /* ZWAVE_TESTS_BSIM_ZWAVE_TEST_H_ */
