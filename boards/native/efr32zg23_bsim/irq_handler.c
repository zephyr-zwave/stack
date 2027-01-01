/*
 * Copyright (c) 2017 Oticon A/S
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief CPU side of the interrupts, on the interrupt controller model.
 */

#include <stdint.h>

#include <zephyr/irq_offload.h>
#include <zephyr/kernel_structs.h>
#include <zephyr/sw_isr_table.h>
#include <zephyr/tracing/tracing.h>

#include "board_soc.h"
#include "bs_tracing.h"
#include "irq_ctrl.h"
#include "kernel_internal.h"
#include "kswap.h"
#include "posix_core.h"
#include "soc.h"

/** The one CPU, and its interrupt controller. */
#define CPU_N            0
/** Current priority of the interrupt controller in thread context. */
#define THREAD_PRIO      256
/** Trace level of the start of an interrupt. */
#define VECTOR_TRACE     6
/** Trace level of the end of an interrupt. */
#define VECTOR_END_TRACE 7

/** Handlers of the interrupts. */
static struct _isr_list irq_vector_table[RHW_INTCTRL_MAX_INTLINES];
/** Interrupt being handled, or -1. */
static int currently_running_irq = -1;

/** Call the handler of an interrupt, and set @p may_swap if threads may have to be swapped. */
static void vector_to_irq(int irq_nbr, int *may_swap)
{
	bs_trace_raw_time(VECTOR_TRACE, "Vectoring to irq %i (%s)\n", irq_nbr,
			  hw_irq_ctrl_get_name(CPU_N, irq_nbr));

	sys_trace_isr_enter();

	if (irq_vector_table[irq_nbr].func == NULL) {
		posix_print_error_and_exit("Received irq %i without a registered handler\n",
					   irq_nbr);
	} else if (irq_vector_table[irq_nbr].flags & ISR_FLAG_DIRECT) {
		*may_swap |= ((int (*)(void))irq_vector_table[irq_nbr].func)();
	} else {
		((void (*)(const void *))irq_vector_table[irq_nbr].func)(
			irq_vector_table[irq_nbr].param);
		*may_swap = 1;
	}

	sys_trace_isr_exit();

	bs_trace_raw_time(VECTOR_END_TRACE, "Irq %i (%s) ended\n", irq_nbr,
			  hw_irq_ctrl_get_name(CPU_N, irq_nbr));
}

/**
 * Handle the pending interrupts, and swap to a thread they made ready. It runs in a Zephyr thread,
 * but acts as the interrupt controller which passes the CPU to the handlers, by priority.
 */
void posix_irq_handler(void)
{
	static int may_swap;
	uint64_t irq_lock = hw_irq_ctrl_get_current_lock(CPU_N);
	int irq_nbr;

	if (irq_lock) {
		/* "spurious" wakes can happen with interrupts locked */
		return;
	}

	irq_nbr = hw_irq_ctrl_get_highest_prio_irq(CPU_N);
	if (irq_nbr == -1) {
		/* This is a phony interrupt during a busy wait, no need for more */
		return;
	}

	if (_kernel.cpus[0].nested == 0) {
		may_swap = 0;
	}

	_kernel.cpus[0].nested++;

	do {
		int last_current_running_prio = hw_irq_ctrl_get_cur_prio(CPU_N);
		int last_running_irq = currently_running_irq;

		hw_irq_ctrl_set_cur_prio(CPU_N, hw_irq_ctrl_get_prio(CPU_N, irq_nbr));
		hw_irq_ctrl_clear_irq(CPU_N, irq_nbr);

		currently_running_irq = irq_nbr;
		vector_to_irq(irq_nbr, &may_swap);
		currently_running_irq = last_running_irq;

		hw_irq_ctrl_reeval_level_irq(CPU_N, irq_nbr);

		hw_irq_ctrl_set_cur_prio(CPU_N, last_current_running_prio);
	} while ((irq_nbr = hw_irq_ctrl_get_highest_prio_irq(CPU_N)) != -1);

	_kernel.cpus[0].nested--;

	/* Swap if a handler may have readied another thread, and this is not a nested interrupt */
	if (may_swap && (hw_irq_ctrl_get_cur_prio(CPU_N) == THREAD_PRIO) &&
	    (_kernel.ready_q.cache) && (_kernel.ready_q.cache != _current)) {
		z_swap_irqlock(irq_lock);
	}
}

/** An interrupt raised by the software itself: handle it at once. */
void posix_irq_handler_im_from_sw(void)
{
	if (hw_irq_ctrl_get_highest_prio_irq(CPU_N) != -1) {
		if (!posix_is_cpu_running()) {
			posix_print_error_and_exit("programming error: %s called from a HW model "
						   "thread\n",
						   __func__);
		}
		posix_irq_handler();
	}
}

/** Lock the interrupts, and return the previous state for posix_irq_unlock(). */
unsigned int posix_irq_lock(void)
{
	return hw_irq_ctrl_change_lock(CPU_N, true);
}

/** Restore the lock state which posix_irq_lock() returned. */
void posix_irq_unlock(unsigned int key)
{
	hw_irq_ctrl_change_lock(CPU_N, key);
}

/** Unlock the interrupts. */
void posix_irq_full_unlock(void)
{
	hw_irq_ctrl_change_lock(CPU_N, false);
}

/** Enable an interrupt line. */
void posix_irq_enable(unsigned int irq)
{
	hw_irq_ctrl_enable_irq(CPU_N, irq);
}

/** Disable an interrupt line. */
void posix_irq_disable(unsigned int irq)
{
	hw_irq_ctrl_disable_irq(CPU_N, irq);
}

/** Whether an interrupt line is enabled. */
int posix_irq_is_enabled(unsigned int irq)
{
	return hw_irq_ctrl_is_irq_enabled(CPU_N, irq);
}

/** Whether an interrupt is pending. */
int posix_irq_is_pending(unsigned int irq)
{
	return hw_irq_ctrl_is_irq_pending(CPU_N, irq);
}

/** Interrupt being handled, or -1. */
int posix_get_current_irq(void)
{
	return currently_running_irq;
}

/** Register the handler of an interrupt line. */
void posix_isr_declare(unsigned int irq_p, int flags, void isr_p(const void *),
		       const void *isr_param_p)
{
	if (irq_p >= RHW_INTCTRL_MAX_INTLINES) {
		bs_trace_error_time_line("Attempted to configure not existent interrupt %u\n",
					 irq_p);
		return;
	}
	irq_vector_table[irq_p].irq = irq_p;
	irq_vector_table[irq_p].func = isr_p;
	irq_vector_table[irq_p].param = isr_param_p;
	irq_vector_table[irq_p].flags = flags;
}

/** Set the priority of an interrupt; lower values take priority. */
void posix_irq_priority_set(unsigned int irq, unsigned int prio, uint32_t flags)
{
	ARG_UNUSED(flags);

	if (irq >= RHW_INTCTRL_MAX_INTLINES) {
		bs_trace_error_time_line("Attempted to configure not existent interrupt %u\n", irq);
		return;
	}
	hw_irq_ctrl_prio_set(CPU_N, irq, prio);
}

/** Pend an interrupt from the software; it is handled at once if it can be. */
void posix_sw_set_pending_IRQ(unsigned int irq)
{
	hw_irq_ctrl_raise_im_from_sw(CPU_N, irq);
}

/** Clear a pending interrupt from the software. */
void posix_sw_clear_pending_IRQ(unsigned int irq)
{
	hw_irq_ctrl_clear_irq(CPU_N, irq);
}

#ifdef CONFIG_IRQ_OFFLOAD
/** Function offloaded to interrupt context. */
static void (*off_routine)(const void *);
/** Its argument. */
static const void *off_parameter;

/** Handler of the interrupt of irq_offload(). */
static void offload_sw_irq_handler(const void *a)
{
	ARG_UNUSED(a);
	off_routine(off_parameter);
}

/** Run a function in interrupt context. */
void posix_irq_offload(void (*routine)(const void *), const void *parameter)
{
	off_routine = routine;
	off_parameter = parameter;
	posix_isr_declare(OFFLOAD_SW_IRQ, 0, offload_sw_irq_handler, NULL);
	posix_irq_enable(OFFLOAD_SW_IRQ);
	posix_sw_set_pending_IRQ(OFFLOAD_SW_IRQ);
	posix_irq_disable(OFFLOAD_SW_IRQ);
}
#endif
