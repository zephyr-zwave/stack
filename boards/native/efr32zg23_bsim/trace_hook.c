/*
 * Copyright (c) 2017 Oticon A/S
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Printing of the POSIX architecture and of the native simulator, through bs_tracing.
 *
 * It works also when the kernel does not. It is built for both sides.
 */

#include <stdarg.h>
#include <stdint.h>

#include "bs_tracing.h"

/** Exit code of a program which ends because of an error. */
#define EXIT_ERROR        255
/** Trace level of the messages which are not errors or warnings. */
#define PRINT_TRACE_LEVEL 2

/** In bsim_args_runner.c. */
void bsim_set_trace_error(uint8_t code);

/** Trace an error, which ends the program. */
void posix_vprint_error_and_exit(const char *format, va_list vargs)
{
	bsim_set_trace_error(EXIT_ERROR);
	bs_trace_vprint(BS_TRACE_ERROR, NULL, 0, 0, BS_TRACE_AUTOTIME, 0, format, vargs);
}

/** Trace a warning. */
void posix_vprint_warning(const char *format, va_list vargs)
{
	bs_trace_vprint(BS_TRACE_WARNING, NULL, 0, 0, BS_TRACE_AUTOTIME, 0, format, vargs);
}

/** Trace a message. */
void posix_vprint_trace(const char *format, va_list vargs)
{
	bs_trace_vprint(BS_TRACE_RAW, NULL, 0, PRINT_TRACE_LEVEL, BS_TRACE_AUTOTIME, 0, format,
			vargs);
}

/** As posix_vprint_error_and_exit(). */
void posix_print_error_and_exit(const char *format, ...)
{
	va_list vargs;

	va_start(vargs, format);
	posix_vprint_error_and_exit(format, vargs);
	va_end(vargs);
}

/** As posix_vprint_warning(). */
void posix_print_warning(const char *format, ...)
{
	va_list vargs;

	va_start(vargs, format);
	posix_vprint_warning(format, vargs);
	va_end(vargs);
}

/** As posix_vprint_trace(). */
void posix_print_trace(const char *format, ...)
{
	va_list vargs;

	va_start(vargs, format);
	posix_vprint_trace(format, vargs);
	va_end(vargs);
}

/** Whether the traces of a file descriptor go to a terminal. */
int posix_trace_over_tty(int file_number)
{
	return bs_trace_is_tty(file_number);
}

/** The native simulator's name of posix_vprint_error_and_exit(). */
void nsi_vprint_error_and_exit(const char *format, va_list vargs)
{
	posix_vprint_error_and_exit(format, vargs);
}

/** The native simulator's name of posix_vprint_warning(). */
void nsi_vprint_warning(const char *format, va_list vargs)
{
	posix_vprint_warning(format, vargs);
}

/** The native simulator's name of posix_vprint_trace(). */
void nsi_vprint_trace(const char *format, va_list vargs)
{
	posix_vprint_trace(format, vargs);
}
