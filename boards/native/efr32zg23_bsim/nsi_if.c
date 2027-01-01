/*
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the native simulator's runner calls in the embedded side.
 */

#include <posix_native_task.h>
#include <posix_soc.h>
#include <soc.h>
#include <zephyr/arch/posix/posix_soc_if.h>

#include <nsi_cpu_ctrl.h>
#include <nsi_cpu_if.h>

#include "bsim_args_runner.h"
#include "bstests.h"

NATIVE_SIMULATOR_IF void nsif_cpu0_pre_cmdline_hooks(void)
{
	run_native_tasks(_NATIVE_PRE_BOOT_1_LEVEL);
	nsi_cpu_set_auto_start(0, true);
}

NATIVE_SIMULATOR_IF void nsif_cpu0_pre_hw_init_hooks(void)
{
	run_native_tasks(_NATIVE_PRE_BOOT_2_LEVEL);
	bsim_phy_connect();
}

NATIVE_SIMULATOR_IF void nsif_cpu0_boot(void)
{
	run_native_tasks(_NATIVE_PRE_BOOT_3_LEVEL);
	posix_boot_cpu();
	run_native_tasks(_NATIVE_FIRST_SLEEP_LEVEL);
}

NATIVE_SIMULATOR_IF int nsif_cpu0_cleanup(void)
{
	/* It may not return, in which case it is called again */
	posix_soc_clean_up();

	return bst_result;
}

NATIVE_SIMULATOR_IF void nsif_cpu0_irq_raised(void)
{
	posix_interrupt_raised();
}

NATIVE_SIMULATOR_IF void nsif_cpu0_irq_raised_from_sw(void)
{
	void posix_irq_handler_im_from_sw(void);

	posix_irq_handler_im_from_sw();
}
