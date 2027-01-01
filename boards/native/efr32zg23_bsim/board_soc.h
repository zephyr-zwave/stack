/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the board adds to soc.h: the interrupt lines of the RAIL HW models.
 */

#ifndef BOARDS_NATIVE_EFR32ZG23_BSIM_BOARD_SOC_H
#define BOARDS_NATIVE_EFR32ZG23_BSIM_BOARD_SOC_H

#include <zephyr/irq.h>

#include "RHW_config.h"

/** Interrupt of the system timer. */
#define TIMER_TICK_IRQ RHW_TIMER_IRQ

/** Interrupt used by irq_offload(). */
#define OFFLOAD_SW_IRQ RHW_FIRST_SW_IRQ

#endif /* BOARDS_NATIVE_EFR32ZG23_BSIM_BOARD_SOC_H */
