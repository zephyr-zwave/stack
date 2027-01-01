/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The board's side of BabbleSim tests: the part of the nrf_bsim "bstests" interface
 *	  that tests and babblekit use, with the same names.
 */

#ifndef BOARDS_NATIVE_EFR32ZG23_BSIM_BSTESTS_H
#define BOARDS_NATIVE_EFR32ZG23_BSIM_BSTESTS_H

#include <stddef.h>

/** Result of a test, which is also the exit code of the device. */
enum bst_result_t {
	Passed = 0,
	In_progress = 1,
	Failed = 2,
};

/** Result of the test that runs; @ref Passed when none was selected. */
extern enum bst_result_t bst_result;

/** A test that the -testid option selects. */
struct bst_test_instance {
	/** Value of -testid. */
	const char *test_id;
	/** What bst_main() runs. */
	void (*test_main_f)(void);
};

/** Last entry of a test list. */
#define BSTEST_END_MARKER {NULL, NULL}

/** The installed test lists. */
struct bst_test_list;

/** @brief Adds a file's tests to @p tests. */
typedef struct bst_test_list *(*bst_test_install_t)(struct bst_test_list *tests);

/** The image's installers, ended by NULL: each image with tests defines it. */
extern bst_test_install_t test_installers[];

/** @brief Add @p defs, ended by @ref BSTEST_END_MARKER, to @p tests; for an installer. */
struct bst_test_list *bst_add_tests(struct bst_test_list *tests,
				    const struct bst_test_instance *defs);

/** @brief Run the test that -testid selected, if any: call from main(). */
void bst_main(void);

#endif /* BOARDS_NATIVE_EFR32ZG23_BSIM_BSTESTS_H */
