/*
 * Copyright (c) 2017 Oticon A/S
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Busy waits of the POSIX architecture, in which only simulated time passes.
 */

#include <posix_board_if.h>
#include <posix_soc.h>
#include <zephyr/arch/posix/posix_soc_if.h>

#include "fake_timer.h"
#include "nsi_hw_scheduler.h"

/** Return after @p usec_to_wait or later: interrupts and other threads may run meanwhile. */
void arch_busy_wait(uint32_t usec_to_wait)
{
	bs_time_t time_end = nsi_hws_get_time() + usec_to_wait;

	while (nsi_hws_get_time() < time_end) {
		/* Other interrupts, or k_busy_wait() in their handlers, may wake the CPU */
		rhw_fake_timer_wake_in_time(0, time_end);
		posix_halt_cpu();
	}
}

/** Spend @p usec_to_waste in this context, whatever time interrupts and other threads take. */
void posix_cpu_hold(uint32_t usec_to_waste)
{
	int64_t to_wait = usec_to_waste;

	while (to_wait > 0) {
		bs_time_t time_start = nsi_hws_get_time();

		rhw_fake_timer_wake_in_time(0, time_start + to_wait);
		posix_change_cpu_state_and_wait(true);
		to_wait -= nsi_hws_get_time() - time_start;

		posix_irq_handler();
	}
}
