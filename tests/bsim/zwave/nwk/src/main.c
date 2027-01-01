/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The tests of the network layer, and the bridge of its radios.
 */

#include "zwave_bridge.h"

struct bst_test_list *test_frames_install(struct bst_test_list *tests);
struct bst_test_list *test_nwk_install(struct bst_test_list *tests);
struct bst_test_list *test_nwk_inclusion_install(struct bst_test_list *tests);
struct bst_test_list *test_nwk_route_install(struct bst_test_list *tests);
struct bst_test_list *test_nwk_explore_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install,
	test_frames_install,
	test_nwk_install,
	test_nwk_inclusion_install,
	test_nwk_route_install,
	test_nwk_explore_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
