/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The clock model the nRF glue's -start_offset option sets.
 */

#ifndef EFR32ZG23_BSIM_XO_IF_H
#define EFR32ZG23_BSIM_XO_IF_H

#include "bs_tracing.h"

/**
 * @brief Set how much later than the simulation this device starts.
 *
 * shortcut: the RAIL models have no clock model, so only 0 is possible; add one when a test needs
 * clock drift or an offset.
 */
static inline void xo_model_set_toffset(double offset)
{
	if (offset != 0) {
		bs_trace_error_line("This board does not support a start offset\n");
	}
}

#endif /* EFR32ZG23_BSIM_XO_IF_H */
