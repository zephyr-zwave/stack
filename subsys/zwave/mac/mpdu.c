/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave MPDU encoding and decoding (G.9959 clause 8.1.3, 5009 clause 6.3).
 */

#include <errno.h>
#include <string.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/mac.h>

#include "mac_internal.h"

/** Offset of the HomeID (G.9959 Figure 8-5). */
#define OFF_HOME_ID    0
/** Offset of the source NodeID. */
#define OFF_SRC        4
/** Offset of the first frame control byte (G.9959 Figure 8-11). */
#define OFF_FC0        5
/** Offset of the second frame control byte. */
#define OFF_FC1        6
/** Offset of the Length field. */
#define OFF_LEN        7
/** Offset of the destination NodeID, or of the multicast control field. */
#define OFF_DST        8
/** Offset of the multicast bit mask (G.9959 Figure 8-14). */
#define OFF_MCAST_MASK 9
/** Channel configuration 3: offset of the sequence number (G.9959 Figure 8-6)... */
#define OFF_CH3_SEQ    8
/** ...which moves everything after the Length field by one byte. */
#define CH3_SEQ_SIZE   1

/** Frame control byte 0: Routed. */
#define FC0_ROUTED         BIT(7)
/** Frame control byte 0: ACK Req. */
#define FC0_ACK_REQ        BIT(6)
/** Frame control byte 0: Low power. */
#define FC0_LOW_POWER      BIT(5)
/** Frame control byte 0: Speed modified. */
#define FC0_SPEED_MODIFIED BIT(4)
/** Frame control byte 0: Header type. */
#define FC0_HDR_TYPE       GENMASK(3, 0)
/** Frame control byte 1: Beaming information. */
#define FC1_BEAM_INFO      GENMASK(6, 5)
/** Frame control byte 1: Sequence number. */
#define FC1_SEQ            GENMASK(3, 0)

/** Channel configuration 3, frame control byte 0: ACK Req (G.9959 Figure 8-12). */
#define CH3_FC0_ACK_REQ     BIT(7)
/** Channel configuration 3, frame control byte 0: Low power. */
#define CH3_FC0_LOW_POWER   BIT(6)
/** Channel configuration 3, frame control byte 1: Beaming information. */
#define CH3_FC1_BEAM_INFO   GENMASK(6, 4)
/** Channel configuration 3: header type of a routed singlecast MPDU (5006 Table 4.3). */
#define CH3_HDR_TYPE_ROUTED 0x8

/** Long Range: offset of the high bits of the source NodeID (5009 clause 6.3.1)... */
#define OFF_LR_SRC      4
/** ...of its low bits and the high ones of the destination NodeID... */
#define OFF_LR_SRC_DST  5
/** ...of the low bits of the latter... */
#define OFF_LR_DST      6
/** ...of the frame control byte... */
#define OFF_LR_FC       8
/** ...of the sequence number... */
#define OFF_LR_SEQ      9
/** ...of the noise floor... */
#define OFF_LR_NOISE    10
/** ...of the transmit power... */
#define OFF_LR_TX_POWER 11
/** ...and of the Received RSSI of an ACK, or of the control byte of a header extension. */
#define OFF_LR_EXTRA    12
/** Bits of the source NodeID in the byte it shares. */
#define LR_SRC_LOW      GENMASK(7, 4)
/** Bits of the destination NodeID in it. */
#define LR_DST_HIGH     GENMASK(3, 0)
/** Bits in either. */
#define LR_NIBBLE       4

/** Long Range, frame control: Ack Req. */
#define LR_FC_ACK_REQ  BIT(7)
/** Long Range, frame control: Extended. */
#define LR_FC_EXTENDED BIT(6)
/** Long Range, frame control: Header type. */
#define LR_FC_HDR_TYPE GENMASK(2, 0)
/** Long Range, extension control: Discard unknown. */
#define LR_EXT_DISCARD BIT(3)
/** Long Range, extension control: length of what follows. */
#define LR_EXT_LEN     GENMASK(2, 0)

/** Multicast control: Address offset code (G.9959 Figure 8-14). */
#define MCAST_CTRL_OFFSET     GENMASK(7, 5)
/** Multicast control: Number of mask bytes. */
#define MCAST_CTRL_MASK_BYTES GENMASK(4, 0)
/** Bit address offset per Address offset code (G.9959 Table 8-16). */
#define MCAST_OFFSET_STEP     32

/** MHR length of a singlecast or ACK MPDU. */
#define MHR_LEN_SINGLECAST (OFF_DST + 1)
/** Smallest Length field accepted (G.9959 clause 8.1.5.1.3.1). */
#define MIN_LENGTH_FIELD   9

/** aMacMaxMSDUSizeR1/R2 (G.9959 Table 8-18). */
#define MAX_MSDU_R1_R2       54
/** aMacMaxMSDUSizeMultiR1/R2. */
#define MAX_MSDU_MULTI_R1_R2 25
/** aMacMaxMSDUSizeR3. */
#define MAX_MSDU_R3          158
/** aMacMaxMSDUSizeMultiR3. */
#define MAX_MSDU_MULTI_R3    129
/** The largest frame of Long Range less its header and FCS. */
#define MAX_MSDU_LR1 (ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - OFF_LR_EXTRA - ZWAVE_RADIO_FCS_SIZE_R3)

uint8_t zwave_mac_fcs_size(enum zwave_radio_rate rate)
{
	return rate >= ZWAVE_RADIO_RATE_R3 ? ZWAVE_RADIO_FCS_SIZE_R3 : ZWAVE_RADIO_FCS_SIZE_R1_R2;
}

uint8_t zwave_mac_max_msdu(enum zwave_radio_rate rate, bool multicast)
{
	if (rate == ZWAVE_RADIO_RATE_LR1) {
		return MAX_MSDU_LR1;
	}
	if (rate == ZWAVE_RADIO_RATE_R3) {
		return multicast ? MAX_MSDU_MULTI_R3 : MAX_MSDU_R3;
	}

	return multicast ? MAX_MSDU_MULTI_R1_R2 : MAX_MSDU_R1_R2;
}

/** @ref zwave_mac_encode for Long Range. */
static int encode_lr(const struct zwave_mac_frame *frame, uint8_t *buf, size_t size)
{
	const bool ack = frame->header_type == ZWAVE_MAC_HDR_ACK;
	const size_t mhr = OFF_LR_EXTRA + (ack ? 1 : 0);
	const size_t len = mhr + frame->payload_len;

	if (frame->payload_len > MAX_MSDU_LR1 || len > size) {
		return -EMSGSIZE;
	}
	sys_put_be32(frame->home_id, &buf[OFF_HOME_ID]);
	buf[OFF_LR_SRC] = frame->src >> LR_NIBBLE;
	buf[OFF_LR_SRC_DST] = FIELD_PREP(LR_SRC_LOW, frame->src) |
			      FIELD_PREP(LR_DST_HIGH, frame->dst >> BITS_PER_BYTE);
	buf[OFF_LR_DST] = (uint8_t)frame->dst;
	buf[OFF_LEN] = len + ZWAVE_RADIO_FCS_SIZE_R3;
	buf[OFF_LR_FC] = (frame->ack_req ? LR_FC_ACK_REQ : 0) |
			 FIELD_PREP(LR_FC_HDR_TYPE, frame->header_type);
	buf[OFF_LR_SEQ] = frame->seq;
	buf[OFF_LR_NOISE] = (uint8_t)frame->noise_dbm;
	buf[OFF_LR_TX_POWER] = (uint8_t)frame->tx_power_dbm;
	if (ack) {
		buf[OFF_LR_EXTRA] = (uint8_t)frame->acked_rssi_dbm;
	}
	memcpy(&buf[mhr], frame->payload, frame->payload_len);

	return len;
}

/** @ref zwave_mac_decode for Long Range. */
static int decode_lr(const uint8_t *psdu, uint8_t len, struct zwave_mac_frame *frame)
{
	size_t mhr = OFF_LR_EXTRA;

	if (len < mhr || len > ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - ZWAVE_RADIO_FCS_SIZE_R3 ||
	    psdu[OFF_LEN] != len + ZWAVE_RADIO_FCS_SIZE_R3) {
		return -EBADMSG;
	}
	*frame = (struct zwave_mac_frame){
		.home_id = sys_get_be32(&psdu[OFF_HOME_ID]),
		.src = psdu[OFF_LR_SRC] << LR_NIBBLE | FIELD_GET(LR_SRC_LOW, psdu[OFF_LR_SRC_DST]),
		.dst = FIELD_GET(LR_DST_HIGH, psdu[OFF_LR_SRC_DST]) << BITS_PER_BYTE |
		       psdu[OFF_LR_DST],
		.header_type = FIELD_GET(LR_FC_HDR_TYPE, psdu[OFF_LR_FC]),
		.ack_req = (psdu[OFF_LR_FC] & LR_FC_ACK_REQ) != 0,
		.seq = psdu[OFF_LR_SEQ],
		.rate = ZWAVE_RADIO_RATE_LR1,
		.noise_dbm = (int8_t)psdu[OFF_LR_NOISE],
		.tx_power_dbm = (int8_t)psdu[OFF_LR_TX_POWER],
		.acked_rssi_dbm = ZWAVE_MAC_DBM_UNKNOWN,
	};
	if (frame->header_type == ZWAVE_MAC_HDR_ACK) {
		if (len <= OFF_LR_EXTRA) {
			return -EBADMSG;
		}
		frame->acked_rssi_dbm = (int8_t)psdu[OFF_LR_EXTRA];
		mhr++;
	} else if (frame->header_type != ZWAVE_MAC_HDR_SINGLECAST) {
		/* Reserved (5009 Table 6.20). */
		return -EBADMSG;
	} else if ((psdu[OFF_LR_FC] & LR_FC_EXTENDED) != 0) {
		/* Every type is unknown (5009 Table 6.29). */
		if (len <= OFF_LR_EXTRA || (psdu[OFF_LR_EXTRA] & LR_EXT_DISCARD) != 0) {
			return -EBADMSG;
		}
		mhr += 1 + FIELD_GET(LR_EXT_LEN, psdu[OFF_LR_EXTRA]);
	}
	if (len < mhr) {
		return -EBADMSG;
	}
	frame->payload = &psdu[mhr];
	frame->payload_len = len - mhr;

	return 0;
}

int zwave_mac_encode(const struct zwave_mac_frame *frame, enum zwave_radio_rate rate, uint8_t *buf,
		     size_t size)
{
	bool multicast = frame->mcast_mask != NULL;
	size_t shift = frame->ch3 ? CH3_SEQ_SIZE : 0;
	size_t mhr = shift +
		     (multicast ? OFF_MCAST_MASK + ZWAVE_MAC_MCAST_MASK_SIZE : MHR_LEN_SINGLECAST);
	size_t len = mhr + frame->payload_len;

	if (rate == ZWAVE_RADIO_RATE_LR1) {
		return encode_lr(frame, buf, size);
	}
	if (frame->payload_len > zwave_mac_max_msdu(rate, multicast) || len > size) {
		return -EMSGSIZE;
	}

	sys_put_be32(frame->home_id, &buf[OFF_HOME_ID]);
	buf[OFF_SRC] = frame->src;
	if (frame->ch3) {
		buf[OFF_FC0] = (frame->ack_req ? CH3_FC0_ACK_REQ : 0) |
			       (frame->low_power ? CH3_FC0_LOW_POWER : 0) |
			       FIELD_PREP(FC0_HDR_TYPE,
					  frame->routed ? CH3_HDR_TYPE_ROUTED : frame->header_type);
		buf[OFF_FC1] = FIELD_PREP(CH3_FC1_BEAM_INFO, frame->beam_info);
		buf[OFF_CH3_SEQ] = frame->seq;
	} else {
		buf[OFF_FC0] = (frame->routed ? FC0_ROUTED : 0) |
			       (frame->ack_req ? FC0_ACK_REQ : 0) |
			       (frame->low_power ? FC0_LOW_POWER : 0) |
			       (frame->speed_modified ? FC0_SPEED_MODIFIED : 0) |
			       FIELD_PREP(FC0_HDR_TYPE, frame->header_type);
		buf[OFF_FC1] = FIELD_PREP(FC1_BEAM_INFO, frame->beam_info) |
			       FIELD_PREP(FC1_SEQ, frame->seq);
	}
	buf[OFF_LEN] = len + zwave_mac_fcs_size(rate);
	if (multicast) {
		/* A sender uses offset 0 and all 29 mask bytes (G.9959 clause 8.1.3.6.1). */
		buf[shift + OFF_DST] = FIELD_PREP(MCAST_CTRL_MASK_BYTES, ZWAVE_MAC_MCAST_MASK_SIZE);
		memcpy(&buf[shift + OFF_MCAST_MASK], frame->mcast_mask, ZWAVE_MAC_MCAST_MASK_SIZE);
	} else {
		buf[shift + OFF_DST] = frame->dst;
	}
	memcpy(&buf[mhr], frame->payload, frame->payload_len);

	return len;
}

int zwave_mac_decode(const uint8_t *psdu, uint8_t len, enum zwave_radio_rate rate, bool ch3,
		     struct zwave_mac_frame *frame)
{
	size_t shift = ch3 ? CH3_SEQ_SIZE : 0;
	size_t mhr = shift + MHR_LEN_SINGLECAST;

	if (rate == ZWAVE_RADIO_RATE_LR1) {
		return decode_lr(psdu, len, frame);
	}
	if (len < mhr || psdu[OFF_LEN] < MIN_LENGTH_FIELD ||
	    psdu[OFF_LEN] != len + zwave_mac_fcs_size(rate)) {
		return -EBADMSG;
	}

	memset(frame, 0, sizeof(*frame));
	frame->home_id = sys_get_be32(&psdu[OFF_HOME_ID]);
	frame->src = psdu[OFF_SRC];
	frame->header_type = FIELD_GET(FC0_HDR_TYPE, psdu[OFF_FC0]);
	if (ch3) {
		frame->routed = frame->header_type == CH3_HDR_TYPE_ROUTED;
		if (frame->routed) {
			frame->header_type = ZWAVE_MAC_HDR_SINGLECAST;
		}
		frame->ack_req = (psdu[OFF_FC0] & CH3_FC0_ACK_REQ) != 0;
		frame->low_power = (psdu[OFF_FC0] & CH3_FC0_LOW_POWER) != 0;
		frame->beam_info = FIELD_GET(CH3_FC1_BEAM_INFO, psdu[OFF_FC1]);
		frame->seq = psdu[OFF_CH3_SEQ];
	} else {
		frame->routed = (psdu[OFF_FC0] & FC0_ROUTED) != 0;
		frame->ack_req = (psdu[OFF_FC0] & FC0_ACK_REQ) != 0;
		frame->low_power = (psdu[OFF_FC0] & FC0_LOW_POWER) != 0;
		frame->speed_modified = (psdu[OFF_FC0] & FC0_SPEED_MODIFIED) != 0;
		frame->beam_info = FIELD_GET(FC1_BEAM_INFO, psdu[OFF_FC1]);
		frame->seq = FIELD_GET(FC1_SEQ, psdu[OFF_FC1]);
	}
	frame->ch3 = ch3;
	frame->rate = rate;

	switch (frame->header_type) {
	case ZWAVE_MAC_HDR_SINGLECAST:
	case ZWAVE_MAC_HDR_MULTICAST:
	case ZWAVE_MAC_HDR_ACK:
	case ZWAVE_MAC_HDR_EXPLORE:
		break;
	default:
		/* Reserved (G.9959 Table 8-14). */
		return -EBADMSG;
	}

	if (frame->header_type == ZWAVE_MAC_HDR_MULTICAST) {
		frame->mcast_mask_len = FIELD_GET(MCAST_CTRL_MASK_BYTES, psdu[shift + OFF_DST]);
		frame->mcast_offset =
			FIELD_GET(MCAST_CTRL_OFFSET, psdu[shift + OFF_DST]) * MCAST_OFFSET_STEP;
		mhr = shift + OFF_MCAST_MASK + frame->mcast_mask_len;
		if (frame->mcast_mask_len == 0 ||
		    frame->mcast_mask_len > ZWAVE_MAC_MCAST_MASK_SIZE || len < mhr) {
			return -EBADMSG;
		}
		frame->mcast_mask = &psdu[shift + OFF_MCAST_MASK];
	} else {
		frame->dst = psdu[shift + OFF_DST];
	}

	frame->payload = &psdu[mhr];
	frame->payload_len = len - mhr;
	if (frame->payload_len >
	    zwave_mac_max_msdu(rate, frame->header_type == ZWAVE_MAC_HDR_MULTICAST)) {
		return -EBADMSG;
	}

	return 0;
}

bool zwave_mac_mcast_has(const struct zwave_mac_frame *frame, uint16_t node_id)
{
	/* Dst NodeID = bit address offset + mask byte number * 8 + mask bit number + 1 */
	int bit = (int)node_id - 1 - frame->mcast_offset;

	if (frame->mcast_mask == NULL || node_id == ZWAVE_NODE_ID_UNINIT || bit < 0 ||
	    bit >= frame->mcast_mask_len * BITS_PER_BYTE) {
		return false;
	}

	return (frame->mcast_mask[bit / BITS_PER_BYTE] & BIT(bit % BITS_PER_BYTE)) != 0;
}
