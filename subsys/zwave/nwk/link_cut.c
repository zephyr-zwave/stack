/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test only: cut the link from one node, to test routes on one bench.
 */

#include <zephyr/logging/log.h>
#include <zephyr/zwave/mac.h>

#include "../mac/mac_internal.h"

LOG_MODULE_REGISTER(zwave_link_cut, CONFIG_ZWAVE_NWK_LOG_LEVEL);

/**
 * NodeID that is out of range, and so is a node with none yet, which is to become that one; 0, the
 * default, for no cut. A debugger writes it.
 */
volatile uint8_t zwave_nwk_test_link_cut;

bool zwave_nwk_test_link_is_cut(const struct zwave_mac_frame *f)
{
	const uint8_t from = zwave_nwk_transmitter(f);
	const bool cut = zwave_nwk_test_link_cut != 0 &&
			 (from == zwave_nwk_test_link_cut || from == ZWAVE_NODE_ID_UNINIT);

	LOG_HEXDUMP_DBG(f->payload, f->payload_len, "payload");
	LOG_DBG("%08x %u->%u from %u type %u%s seq %u rate %u%s", f->home_id, f->src, f->dst, from,
		f->header_type, f->routed ? " routed" : "", f->seq, f->rate, cut ? ", cut" : "");

	return cut;
}
