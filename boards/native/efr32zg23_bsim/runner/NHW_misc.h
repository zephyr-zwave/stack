/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Names of the CPUs, for the nRF glue's -cpu_print_info option.
 */

#ifndef EFR32ZG23_BSIM_NHW_MISC_H
#define EFR32ZG23_BSIM_NHW_MISC_H

/** Name of CPU @p n; there is one. */
static inline const char *nhw_get_core_name(unsigned int n)
{
	(void)n;

	return "EFR32ZG23";
}

#endif /* EFR32ZG23_BSIM_NHW_MISC_H */
