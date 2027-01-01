/*
 * Copyright (c) 2017 Oticon A/S
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the runner side of the board offers to the embedded side.
 */

#ifndef BOARDS_NATIVE_EFR32ZG23_BSIM_BSIM_ARGS_RUNNER_H
#define BOARDS_NATIVE_EFR32ZG23_BSIM_BSIM_ARGS_RUNNER_H

#include "bs_cmd_line.h"

/** @brief Add the options in @p args, ended by ARG_TABLE_ENDMARKER, to the command line. */
void bs_add_extra_dynargs(bs_args_struct_t *args);

/** @brief Number of this device in the simulation, that of the -d option. */
unsigned int get_device_nbr(void);

/** @brief Connect to the phy as the command line options say. */
void bsim_phy_connect(void);

#endif /* BOARDS_NATIVE_EFR32ZG23_BSIM_BSIM_ARGS_RUNNER_H */
