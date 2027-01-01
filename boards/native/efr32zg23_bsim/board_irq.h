/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Interrupt definitions of the board, for the POSIX architecture.
 */

#ifndef BOARDS_NATIVE_EFR32ZG23_BSIM_BOARD_IRQ_H
#define BOARDS_NATIVE_EFR32ZG23_BSIM_BOARD_IRQ_H

#include <../boards/native/common/irq/board_irq.h>
#include <zephyr/types.h>

/** Unused in this board. */
#define IRQ_ZERO_LATENCY BIT(1)

/** Lowest interrupt priority. */
#define IRQ_PRIO_LOWEST UINT8_MAX

#endif /* BOARDS_NATIVE_EFR32ZG23_BSIM_BOARD_IRQ_H */
