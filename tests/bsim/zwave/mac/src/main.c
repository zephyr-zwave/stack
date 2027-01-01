/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The tests of the MAC layer, and the bridge of its radios.
 */

#include "zwave_bridge.h"

struct bst_test_list *test_mac_install(struct bst_test_list *tests);
struct bst_test_list *test_mac_cca_install(struct bst_test_list *tests);
struct bst_test_list *test_mac_beam_install(struct bst_test_list *tests);
struct bst_test_list *test_mpdu_install(struct bst_test_list *tests);
struct bst_test_list *test_lr_install(struct bst_test_list *tests);
struct bst_test_list *test_lr_beam_install(struct bst_test_list *tests);
struct bst_test_list *test_lr_mpdu_install(struct bst_test_list *tests);
struct bst_test_list *test_tc5011_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install, test_mac_install,
	test_mac_cca_install, test_mac_beam_install,
	test_mpdu_install,    test_lr_install,
	test_lr_beam_install, test_lr_mpdu_install,
	test_tc5011_install,  NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
