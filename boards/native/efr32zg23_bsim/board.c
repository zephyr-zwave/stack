/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Connects the radio's interrupt to the RAIL model, as the SoC code does on the hardware.
 */

#include <zephyr/init.h>
#include <zephyr/irq.h>

#include <sl_rail_model.h>

#include "board_soc.h"

/** Priority of the radio interrupt. */
#define RAIL_IRQ_PRIO 1

/** Connect and enable the radio interrupt. */
static int board_init(void)
{
	IRQ_CONNECT(RHW_RAIL_IRQ, RAIL_IRQ_PRIO, sl_rail_model_isr, NULL, 0);
	irq_enable(RHW_RAIL_IRQ);

	return 0;
}

SYS_INIT(board_init, PRE_KERNEL_1, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
