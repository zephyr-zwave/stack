/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The -testid option, and the tests that it selects from.
 */

#include <posix_native_task.h>

#include <bs_cmd_line.h>
#include <bs_tracing.h>
#include <nsi_host_trampolines.h>
#include <string.h>

#include "bsim_args_runner.h"
#include "bstests.h"

/** One installed list. */
struct bst_test_list {
	const struct bst_test_instance *defs;
	struct bst_test_list *next;
};

enum bst_result_t bst_result;

/** The installers of an image without tests. */
__weak bst_test_install_t test_installers[] = {NULL};

/** Value of -testid. */
static char *testid;
/** The test it selects. */
static const struct bst_test_instance *current;

struct bst_test_list *bst_add_tests(struct bst_test_list *tests,
				    const struct bst_test_instance *defs)
{
	struct bst_test_list *list = nsi_host_malloc(sizeof(*list));

	/* Kept until the device exits, with the host's memory. */
	list->defs = defs;
	list->next = tests;

	return list;
}

/** @brief Select the test as the command line is read, before the CPU boots. */
static void cmd_testid_found(char *argv, int offset)
{
	struct bst_test_list *tests = NULL;

	ARG_UNUSED(argv);
	ARG_UNUSED(offset);

	for (size_t i = 0; test_installers[i] != NULL; i++) {
		tests = test_installers[i](tests);
	}
	for (; tests != NULL; tests = tests->next) {
		for (const struct bst_test_instance *t = tests->defs; t->test_id != NULL; t++) {
			if (strcmp(t->test_id, testid) == 0) {
				current = t;
				bst_result = In_progress;
				return;
			}
		}
	}
	bs_trace_error_line("No test has the id %s\n", testid);
}

/** @brief Register -testid. */
static void register_testid(void)
{
	static bs_args_struct_t args[] = {
		{
			.option = "testid",
			.name = "testid",
			.type = 's',
			.dest = (void *)&testid,
			.call_when_found = cmd_testid_found,
			.descript = "Which test to run",
		},
		ARG_TABLE_ENDMARKER,
	};

	bs_add_extra_dynargs(args);
}

NATIVE_TASK(register_testid, PRE_BOOT_1, 100);

void bst_main(void)
{
	if (current != NULL) {
		current->test_main_f();
	}
}
