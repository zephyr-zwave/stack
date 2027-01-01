/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The test "bridge", of the devices that lend the test their radio.
 */

#ifndef ZWAVE_TESTS_BSIM_ZWAVE_BRIDGE_H_
#define ZWAVE_TESTS_BSIM_ZWAVE_BRIDGE_H_

#include <bstests.h>

/** @brief Installer of the test "bridge", for test_installers. */
struct bst_test_list *zwave_bridge_install(struct bst_test_list *tests);

#endif /* ZWAVE_TESTS_BSIM_ZWAVE_BRIDGE_H_ */
