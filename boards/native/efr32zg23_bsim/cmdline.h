/*
 * Copyright (c) 2019 Oticon A/S
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Command line options of native_sim's drivers and of ztest, on this board.
 *
 * Their options are described as BabbleSim's libUtil describes them, with other names.
 */

#ifndef BOARDS_NATIVE_EFR32ZG23_BSIM_CMDLINE_H
#define BOARDS_NATIVE_EFR32ZG23_BSIM_CMDLINE_H

#include "../../../native/src/include/nsi_cmdline.h"

/** @brief Add the options in @p args, ended by ARG_TABLE_ENDMARKER, to the command line. */
static inline void native_add_command_line_opts(struct args_struct_t *args)
{
	void bs_add_extra_dynargs(struct args_struct_t * args);

	bs_add_extra_dynargs(args);
}

#endif /* BOARDS_NATIVE_EFR32ZG23_BSIM_CMDLINE_H */
