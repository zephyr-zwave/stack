/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The tests of the application layer, and the bridge of its radios: those of the image's
 *	  kind of device.
 */

#include "zwave_bridge.h"

struct bst_test_list *app_tests_install(struct bst_test_list *tests);
struct bst_test_list *door_lock_tests_install(struct bst_test_list *tests);
struct bst_test_list *lr_tests_install(struct bst_test_list *tests);
struct bst_test_list *s0_tests_install(struct bst_test_list *tests);
struct bst_test_list *s2_crypto_tests_install(struct bst_test_list *tests);
struct bst_test_list *sensor_tests_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install,
#if defined(CONFIG_ZWAVE_APP_DOOR_LOCK)
	door_lock_tests_install,
	s0_tests_install,
#elif defined(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
	sensor_tests_install,
#else
	app_tests_install,
	lr_tests_install,
	s2_crypto_tests_install,
#endif
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
