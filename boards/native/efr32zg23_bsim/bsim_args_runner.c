/*
 * Copyright (c) 2017 Oticon A/S
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Runner side of the board: command line, connection to the phy, tracing and exit.
 */

#include <limits.h>
#include <stdbool.h>

#include "bs_cmd_line.h"
#include "bs_cmd_line_typical.h"
#include "bs_dynargs.h"
#include "bs_pc_backchannel.h"
#include "bs_rand_main.h"
#include "bs_tracing.h"
#include "bs_types.h"
#include "nsi_hw_scheduler.h"
#include "nsi_hws_models_if.h"
#include "nsi_main.h"
#include "nsi_tasks.h"

#include "RHW_HWLowL.h"
#include "bsim_args_runner.h"

/** Trace level without a -v option. */
#define DEFAULT_TRACE_LEVEL       2
/** Trace level of the messages about the connection to the phy. */
#define CONNECT_TRACE_LEVEL       9
/** The random seed is by default this plus the device number. */
#define DEFAULT_SEED              0x1000
/** By default the phy is told the time of this device at least this often, in microseconds. */
#define DEFAULT_MAX_RESYNC_OFFSET 1000000
/** A resynchronization more frequent than this, in microseconds, slows the simulation. */
#define LOW_RESYNC_OFFSET         500

/** Values of the typical BabbleSim options. */
static struct {
	BS_BASIC_DEVICE_OPTIONS_FIELDS
} options;

/** All command line options. */
static bs_args_struct_t *args_struct;
/** Do not connect to any phy. */
static bool nosim;
/** Leave the simulation on exit, instead of ending it. */
static bool disconnect_on_exit;
/** Value of the -mro option, in microseconds. */
static double max_resync_offset = DEFAULT_MAX_RESYNC_OFFSET;
/** When to tell the phy which time it is. */
static bs_time_t phy_sync_timer = TIME_NEVER;
/** Exit code after an error. */
static uint8_t trace_exit_code;

/** @brief Set the trace level as soon as it is known. */
static void cmd_trace_lvl_found(char *argv, int offset)
{
	(void)argv;
	(void)offset;
	bs_trace_set_level(options.verb);
}

/** @brief Warn about a very low -mro. */
static void cmd_max_resync_offset_found(char *argv, int offset)
{
	(void)argv;
	(void)offset;
	if (max_resync_offset < LOW_RESYNC_OFFSET) {
		bs_trace_warning("A phy resynchronization every %.0f us slows the simulation\n",
				 max_resync_offset);
	}
}

/** @brief Register the board's options, before those of the embedded side. */
static void register_args(void)
{
/* BabbleSim's definitions of the typical options need a pointer with this name. */
#define args (&options)
	static bs_args_struct_t args_struct_toadd[] = {
		ARG_TABLE_S_ID,
		ARG_TABLE_P_ID_2G4,
		ARG_TABLE_DEV_NBR,
		ARG_TABLE_VERB,
		ARG_TABLE_SEED,
		ARG_TABLE_COLOR,
		ARG_TABLE_NOCOLOR,
		ARG_TABLE_FORCECOLOR,
		{
			.is_switch = true,
			.option = "nosim",
			.type = 'b',
			.dest = (void *)&nosim,
			.descript = "Do not connect to the phy",
		},
		{
			.option = "mro",
			.name = "max_resync_offset",
			.type = 'd',
			.dest = (void *)&max_resync_offset,
			.call_when_found = cmd_max_resync_offset_found,
			.descript = "How far the device's time may be from the phy's before it "
				    "resynchronizes, in us (by default 1e6)",
		},
		{
			.option = "disconnect_on_exit",
			.name = "term",
			.type = 'b',
			.dest = (void *)&disconnect_on_exit,
			.descript = "If 1, on exit only leave the simulation; by default end it",
		},
		ARG_TABLE_ENDMARKER,
	};
#undef args

	bs_add_dynargs(&args_struct, args_struct_toadd);
}

NSI_TASK(register_args, PRE_BOOT_1, 0);

void bs_add_extra_dynargs(bs_args_struct_t *args)
{
	bs_add_dynargs(&args_struct, args);
}

void nsi_handle_cmd_line(int argc, char *argv[])
{
	bs_args_set_defaults(args_struct);
	options.verb = DEFAULT_TRACE_LEVEL;
	bs_trace_set_level(options.verb);
	bs_args_parse_all_cmd_line(argc - 1, &argv[1], args_struct);
}

/** @brief Check the options, and fill in those which were not given. */
static void check_args(void)
{
	if (!nosim && options.s_id == NULL && options.device_nbr == UINT_MAX) {
		bs_trace_warning("No simulation id (-s) nor device number (-d): running without "
				 "a phy (-nosim)\n");
		nosim = true;
	}
	if (nosim) {
		if (options.s_id == NULL) {
			options.s_id = "bogus";
		}
		if (options.device_nbr == UINT_MAX) {
			options.device_nbr = 0;
		}
		hwll_set_nosim(true);
	}
	if (options.s_id == NULL || options.device_nbr == UINT_MAX) {
		bs_args_print_switches_help(args_struct);
		bs_trace_error_line("The simulation id (-s) and the device number (-d) must be "
				    "set\n");
	}
	if (options.p_id == NULL) {
		options.p_id = "SubG";
	}
	bs_trace_set_prefix_dev(options.device_nbr);
	bs_random_init(options.rseed == UINT_MAX ? DEFAULT_SEED + options.device_nbr
						 : options.rseed);
}

NSI_TASK(check_args, PRE_BOOT_2, 0);

unsigned int get_device_nbr(void)
{
	return options.device_nbr;
}

void bsim_phy_connect(void)
{
	bs_trace_raw(CONNECT_TRACE_LEVEL, "Connecting to the phy\n");
	hwll_connect_to_phy(options.device_nbr, options.s_id, options.p_id);
	bs_trace_raw(CONNECT_TRACE_LEVEL, "Connected\n");
}

/** @brief Called by the RAIL models whenever they tell the phy the time. */
void phy_sync_ctrl_set_last_phy_sync_time(bs_time_t time)
{
	phy_sync_timer = BS_MAX(time + (bs_time_t)max_resync_offset, nsi_hws_get_time());
	nsi_hws_find_next_event();
}

/** @brief Tell the phy which time it is, lest the other devices wait for this one. */
static void phy_sync(void)
{
	bs_time_t now = nsi_hws_get_time();

	hwll_sync_time_with_phy(now);
	phy_sync_ctrl_set_last_phy_sync_time(now);
}

NSI_HW_EVENT(phy_sync_timer, phy_sync, 900);

/** @brief Start to synchronize with the phy. */
static void phy_sync_init(void)
{
	phy_sync_ctrl_set_last_phy_sync_time(nsi_hws_get_time());
}

NSI_TASK(phy_sync_init, HW_INIT, 100);

/** @brief Record the exit code of an error, which trace_hook.c is about to trace. */
void bsim_set_trace_error(uint8_t code)
{
	trace_exit_code = code;
}

/** @brief Clean up after an error has been traced. */
static uint8_t clean_up_after_error(void)
{
	return nsi_exit_inner(trace_exit_code);
}

/** @brief Set up tracing. */
static void trace_init(void)
{
	bs_trace_register_cleanup_function(clean_up_after_error);
	bs_trace_register_time_function(nsi_hws_get_time);
}

NSI_TASK(trace_init, PRE_BOOT_1, 0);

/** @brief Leave or end the simulation. */
static void exit_hook(void)
{
	if (disconnect_on_exit) {
		hwll_disconnect_phy();
	} else {
		hwll_terminate_simulation();
	}
	bs_clean_back_channels();
}

NSI_TASK(exit_hook, ON_EXIT_PRE, 500);

/** @brief Free the command line options. */
static void free_args(void)
{
	bs_cleanup_dynargs(&args_struct);
}

NSI_TASK(free_args, ON_EXIT_POST, 0);

/** @brief Exit of the POSIX architecture. */
void posix_exit(int exit_code)
{
	nsi_exit(exit_code);
}
