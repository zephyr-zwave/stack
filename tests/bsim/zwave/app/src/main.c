/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The tests of the application layer, and the bridge of its radios: those of the image's
 *	  kind of device.
 */

#include "zwave_bridge.h"

struct bst_test_list *test_app_install(struct bst_test_list *tests);
struct bst_test_list *test_app_inclusion_install(struct bst_test_list *tests);
struct bst_test_list *test_app_s2_install(struct bst_test_list *tests);
struct bst_test_list *test_app_transport_service_install(struct bst_test_list *tests);
struct bst_test_list *test_app_firmware_install(struct bst_test_list *tests);
struct bst_test_list *test_door_lock_install(struct bst_test_list *tests);
struct bst_test_list *test_lr_install(struct bst_test_list *tests);
struct bst_test_list *test_s0_install(struct bst_test_list *tests);
struct bst_test_list *test_s2_crypto_install(struct bst_test_list *tests);
struct bst_test_list *test_sensor_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install,
#if defined(CONFIG_ZWAVE_APP_DOOR_LOCK)
	test_door_lock_install,
	test_s0_install,
#elif defined(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
	test_sensor_install,
#else
	test_app_install,
	test_app_inclusion_install,
	test_app_s2_install,
	test_app_transport_service_install,
	test_app_firmware_install,
	test_lr_install,
	test_s2_crypto_install,
#endif
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
