/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The tests of the MAC layer, and the bridge of its radios.
 */

#include "zwave_bridge.h"

struct bst_test_list *mac_tests_install(struct bst_test_list *tests);
struct bst_test_list *mpdu_tests_install(struct bst_test_list *tests);
struct bst_test_list *lr_tests_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install, mac_tests_install, mpdu_tests_install, lr_tests_install, NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
