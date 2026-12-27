/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The tests of the network layer, and the bridge of its radios.
 */

#include "zwave_bridge.h"

struct bst_test_list *frames_tests_install(struct bst_test_list *tests);
struct bst_test_list *nwk_tests_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install,
	frames_tests_install,
	nwk_tests_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
