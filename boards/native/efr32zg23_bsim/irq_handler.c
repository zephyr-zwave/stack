/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief CPU side of the interrupts: that of Zephyr's nRF BabbleSim boards, with our interrupts.
 */

#include "board_soc.h"

/** Keeps the nRF boards' board_soc.h, and its nrfx, out. */
#define BOARDS_POSIX_NRF_BSIM_BOARD_SOC_H

/** The nRF boards model the ARM exclusive monitor; nothing here uses it. */
static inline void nrfbsim_clear_excl_access(void)
{
}

void nrfbsim_WFE_model(void);
void nrfbsim_SEV_model(void);

#include <../boards/native/nrf_bsim/irq_handler.c>
