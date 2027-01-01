/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The state of harness.h, one for every file of an image.
 */

#include "harness.h"

struct peer ctl, other;
uint16_t dut = DUT;
bool on_lr;
uint8_t requested = 0x03;
struct harness_cs cs;
