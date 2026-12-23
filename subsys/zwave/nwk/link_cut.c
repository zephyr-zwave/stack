/*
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

/** NodeID that is out of range; 0, the default, for none. A debugger writes it. */
volatile uint8_t zwave_nwk_test_link_cut;

bool zwave_nwk_test_link_is_cut(const struct zwave_mac_frame *f)
{
	const uint8_t from = zwave_nwk_transmitter(f);
	const bool cut = from != ZWAVE_NODE_ID_UNINIT && from == zwave_nwk_test_link_cut;

	LOG_HEXDUMP_DBG(f->payload, f->payload_len, "payload");
	LOG_DBG("%08x %u->%u from %u type %u%s seq %u rate %u%s", f->home_id, f->src, f->dst, from,
		f->header_type, f->routed ? " routed" : "", f->seq, f->rate, cut ? ", cut" : "");

	return cut;
}
