/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Security 2 Command Class, version 1 (5046 clause 4.2.6), joining node side: SPAN
 *	  management, singlecast message encapsulation and S2 bootstrapping.
 *
 * Received frames are handled in the network layer's thread, timers on the application work
 * queue; @ref zwave_s2_lock serializes them and the senders.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "app_internal.h"
#include "s2_crypto.h"

LOG_MODULE_DECLARE(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** Security 2 commands (5046 clauses 4.2.6.5 and 4.2.6.7). */
enum s2_cmd {
	S2_NONCE_GET = 0x01,
	S2_NONCE_REPORT = 0x02,
	S2_MSG_ENCAP = 0x03,
	S2_KEX_GET = 0x04,
	S2_KEX_REPORT = 0x05,
	S2_KEX_SET = 0x06,
	S2_KEX_FAIL = 0x07,
	S2_PUBLIC_KEY_REPORT = 0x08,
	S2_NETWORK_KEY_GET = 0x09,
	S2_NETWORK_KEY_REPORT = 0x0A,
	S2_NETWORK_KEY_VERIFY = 0x0B,
	S2_TRANSFER_END = 0x0C,
	S2_COMMANDS_SUPPORTED_GET = 0x0D,
	S2_COMMANDS_SUPPORTED_REPORT = 0x0E,
	S2_NLS_STATE_GET = 0x11,
	S2_NLS_STATE_REPORT = 0x12,
	S2_NLS_STATE_SET = ZWAVE_S2_NLS_STATE_SET,
};

/** KEX Fail Types (5046 Table 4.20). */
enum kex_fail {
	KEX_FAIL_KEX_KEY = 0x01,
	KEX_FAIL_KEX_SCHEME = 0x02,
	KEX_FAIL_KEX_CURVES = 0x03,
	KEX_FAIL_DECRYPT = 0x05,
	KEX_FAIL_AUTH = 0x07,
	KEX_FAIL_KEY_REPORT = 0x0A,
};

/** Nonce Report: SPAN Out of Sync. */
#define NONCE_SOS           BIT(0)
/** Nonce Report: MPAN Out of Sync. */
#define NONCE_MOS           BIT(1)
/** Message Encapsulation: unencrypted extensions follow. */
#define ENCAP_EXT           BIT(0)
/** Message Encapsulation: encrypted extensions follow. */
#define ENCAP_ENC_EXT       BIT(1)
/** Message Encapsulation header: Command Class, Command, Sequence Number, flags. */
#define ENCAP_HDR_LEN       4
/** Extension: More to follow. */
#define EXT_MORE            BIT(7)
/** Extension: Critical. */
#define EXT_CRITICAL        BIT(6)
/** Extension: Type. */
#define EXT_TYPE            GENMASK(5, 0)
/** Extension types (5046 Table 4.12). */
#define EXT_SPAN            0x01
#define EXT_MPAN            0x02
#define EXT_MGRP            0x03
#define EXT_MOS             0x04
/** SPAN Extension length: Length, Type, Sender's Entropy Input. */
#define EXT_SPAN_LEN        (2 + S2_EI_LEN)
/** MPAN Extension length: Length, Type, Group ID, inner MPAN state. */
#define EXT_MPAN_LEN        (3 + S2_KEY_LEN)
/** MGRP Extension length: Length, Type, Group ID. */
#define EXT_MGRP_LEN        3
/** MOS Extension length: Length, Type. */
#define EXT_MOS_LEN         2
/** Supervision Get, to put a MOS Extension in its report. */
#define SUPERVISION_GET     0x01
/** MPAN table entries: at least 5 for an always listening node (5046 clause 4.2.6.5.3). */
#define MPAN_ENTRIES        5
/** MPANs tried ahead before giving up: exactly 5 (5046 clause 4.2.6.5.3). */
#define MPAN_TRIES          5
/** Smallest extension: Length and Type. */
#define EXT_MIN_LEN         2
/** AAD: Sender, Destination Tag, HomeID, Message Length, Sequence Number, flags; at most. */
#define AAD_FIXED_LEN       12
/** KEX Report and KEX Set: Echo flag. */
#define KEX_ECHO            BIT(0)
/** KEX Report and KEX Set: Request CSA flag. */
#define KEX_CSA             BIT(1)
/** KEX Report: NLS Support (5046 Table 4.27). */
#define KEX_NLS_SUPPORT     BIT(2)
/** NLS State Report: Capability. */
#define NLS_CAPABILITY      BIT(0)
/** NLS State Report: NLS State. */
#define NLS_ENABLED         BIT(1)
/** NLS State Set: enable, the only value allowed. */
#define NLS_STATE_ENABLE    0x01
/** KEX Scheme 1 (5046 Table 4.17). */
#define KEX_SCHEME_1        BIT(1)
/** ECDH profile Curve25519 (5046 Table 4.18). */
#define KEX_CURVE_25519     BIT(0)
/** KEX Report and KEX Set length. */
#define KEX_LEN             6
/** Public Key Report: Including Node flag. */
#define PUBKEY_INCLUDING    BIT(0)
/** DSK bytes obfuscated in the Public Key Report when authentication is used. */
#define PUBKEY_OBFUSCATED   2
/** Transfer End: Key Request Complete. */
#define TE_KEY_REQ_COMPLETE BIT(0)
/** Transfer End: Key Verified. */
#define TE_KEY_VERIFIED     BIT(1)
/** Security Classes that need authentication (5046 Table 4.19). */
#define AUTH_KEYS           (BIT(ZWAVE_SEC_S2_AUTH - 1) | BIT(ZWAVE_SEC_S2_ACCESS - 1))
/** Requested Keys bits that are not reserved: the S2 classes and S0 (5046 Table 4.19). */
#define KNOWN_KEYS          (S2_KEYS | BIT(7))
/** Keys this node can be granted: the S2 classes. */
#define S2_KEYS             GENMASK(ZWAVE_SEC_S2_ACCESS - 1, 0)
/** SPAN table entries: at least 5 for an always listening node (5046 clause 4.2.6.5.2). */
#define SPAN_ENTRIES        8
/** Nonces tried ahead of the SPAN state before giving up (1..5 allowed). */
#define SPAN_TRIES          2
/** Longest command encapsulated. */
#define PAYLOAD_MAX         96
/** How long a frame waits for a Nonce Report: 250 ms plus a round trip. */
#define NONCE_WAIT_MS       1000
/** Poll period of zwave_s2_flush(). */
#define FLUSH_POLL_MS       10
/** TB1, for a node supporting S2 only. */
#define TB1                 K_SECONDS(30)
/** TB2. */
#define TB2                 K_SECONDS(240)
/** TB3, TB4 and TB5. */
#define TB_SHORT            K_SECONDS(10)
/** KEX Set (Echo) is repeated this often... */
#define ECHO_INTERVAL       K_SECONDS(10)
/** ...this many times (240 s in total, 5046 clause 4.2.6.6.4 step 16). */
#define ECHO_REPEATS        24

/** What a SPAN table entry holds (5046 Table 4.8). */
enum span_type {
	SPAN_FREE,
	/** Our Receiver's Entropy Input, awaiting the peer's SPAN Extension. */
	SPAN_LOCAL_REI,
	/** The peer's Receiver's Entropy Input, for our next frame to it. */
	SPAN_PEER_REI,
	/** An established SPAN. */
	SPAN_ESTABLISHED,
};

/** A SPAN table entry. One per peer and Security Class once established. */
struct span {
	enum span_type type;
	uint8_t peer;
	/** Security Class, for an established SPAN. */
	uint8_t sec;
	uint8_t rei[S2_EI_LEN];
	struct s2_drbg drbg;
	/** Last use, for replacing the least recently used entry. */
	uint32_t used;
};

/** S2 bootstrapping state of the joining node (5046 Figure 4.19). */
enum boot_state {
	BOOT_IDLE,
	BOOT_WAIT_KEX_GET,
	BOOT_WAIT_KEX_SET,
	BOOT_WAIT_PUBKEY,
	BOOT_WAIT_KEX_ECHO,
	BOOT_WAIT_KEY_REPORT,
	BOOT_WAIT_TRANSFER_END,
};

/** An MPAN table entry (5046 Table 4.11). */
struct mpan {
	/** The entry is used. */
	bool in_table;
	uint8_t owner;
	uint8_t group;
	/** Security Class the MPAN came with. */
	uint8_t sec;
	/** The inner state is known. */
	bool synced;
	/** Out of sync, to report at the next singlecast follow-up. */
	bool mos;
	/** MOS was reported for this (owner, group). */
	bool mos_reported;
	uint8_t state[S2_KEY_LEN];
	uint32_t lru;
};

K_MUTEX_DEFINE(zwave_s2_lock);

/** What is kept across reboots. */
static struct zwave_s2_stored st;
/* With another size, stored state is not loaded and an update would change the DSK. */
BUILD_ASSERT(sizeof(struct zwave_s2_stored) == 81);
/* Without one, no Long Range inclusion can succeed (5006 clause 6.5.4.1.4). */
BUILD_ASSERT(!IS_ENABLED(CONFIG_ZWAVE_NWK_LR) || (CONFIG_ZWAVE_APP_S2_KEYS & AUTH_KEYS) != 0,
	     "Long Range needs S2 Authenticated or Access Control");
/** Network Layer Security enabled (5046 clause 4.2.7.1). */
static uint8_t nls;
/** Keys derived per Security Class, by enum zwave_sec; ZWAVE_SEC_TEMP holds the temporary keys. */
static struct s2_keys keys[ZWAVE_SEC_TEMP + 1];
/** Classes whose keys are in @ref keys. */
static uint8_t have_keys;
/** The PRNG (5046 clause 4.2.6.4.8). */
static struct s2_drbg prng;
static bool started;
/** Our public key, computed once: Curve25519 needs much stack. */
static uint8_t pub_key[S2_X25519_LEN];
static struct span spans[SPAN_ENTRIES];
static struct mpan mpans[MPAN_ENTRIES];
/** Peer whose next frame from us carries the MOS Extension, or 0. */
static uint8_t mos_reply_peer;
static uint32_t span_clock;
/** Our Sequence Number, random at start (5046 clause 4.2.6.5.17). */
static uint8_t tx_seq;
/** Last Sequence Number from each node, plus one; 0 for none. */
static uint16_t rx_seq[ZWAVE_NODE_ID_MAX + 1];

/** A frame held back until the peer's Nonce Report comes (5046 clause 4.2.6.5.1 step 1.c). */
static struct {
	uint8_t data[PAYLOAD_MAX];
	uint8_t len;
	uint8_t dst;
	uint8_t sec;
	int64_t since;
	bool busy;
} pending;

static struct {
	enum boot_state state;
	uint8_t includer;
	/** Our KEX Report, to compare with its echo. */
	uint8_t report[KEX_LEN];
	/** The KEX Set we got, to echo. */
	uint8_t set[KEX_LEN];
	uint8_t granted;
	/** Keys received and verified. */
	uint8_t done;
	/** Class of the key being exchanged. */
	uint8_t current;
	uint8_t echoes;
} boot;

static void boot_timeout(struct k_work *work);

/** Bootstrapping timer. */
static K_WORK_DELAYABLE_DEFINE(boot_work, boot_timeout);

/** Key bit of a Security Class (5046 Table 4.19). */
static uint8_t key_bit(uint8_t sec)
{
	return BIT(sec - ZWAVE_SEC_S2_UNAUTH);
}

/** Whether the node is in a Long Range network. */
static bool on_lr(void)
{
	return zwave_nwk_node_id(zwave_app_nwk()) >= ZWAVE_NODE_ID_LR_MIN;
}

static void random_bytes(uint8_t *out, size_t len)
{
	uint8_t block[S2_KEY_LEN];

	while (len > 0) {
		size_t n = MIN(len, sizeof(block));

		(void)s2_drbg_generate(&prng, block);
		memcpy(out, block, n);
		out += n;
		len -= n;
	}
}

uint8_t zwave_s2_highest(void)
{
	for (uint8_t sec = ZWAVE_SEC_S2_ACCESS; sec >= ZWAVE_SEC_S2_UNAUTH; sec--) {
		if (st.granted & key_bit(sec)) {
			return sec;
		}
	}

	return ZWAVE_SEC_NONE;
}

/** Derive the keys of a class from its network key. Lock held. */
static int derive(uint8_t sec)
{
	int ret = s2_network_key_expand(st.keys[sec - ZWAVE_SEC_S2_UNAUTH], &keys[sec]);

	if (ret == 0) {
		have_keys |= BIT(sec);
	}

	return ret;
}

/* SPAN table, lock held. */

static struct span *span_find(uint8_t peer, enum span_type type, uint8_t sec)
{
	for (size_t i = 0; i < ARRAY_SIZE(spans); i++) {
		struct span *s = &spans[i];

		if (s->type == type && s->peer == peer &&
		    (type != SPAN_ESTABLISHED || s->sec == sec)) {
			return s;
		}
	}

	return NULL;
}

/** A free entry, or the least recently used one. */
static struct span *span_alloc(void)
{
	struct span *lru = &spans[0];

	for (size_t i = 0; i < ARRAY_SIZE(spans); i++) {
		if (spans[i].type == SPAN_FREE) {
			lru = &spans[i];
			break;
		}
		if (spans[i].used < lru->used) {
			lru = &spans[i];
		}
	}
	memset(lru, 0, sizeof(*lru));
	lru->used = ++span_clock;

	return lru;
}

/** Forget everything about a peer except, optionally, one entry. */
static void span_forget(uint8_t peer, const struct span *keep)
{
	for (size_t i = 0; i < ARRAY_SIZE(spans); i++) {
		if (spans[i].peer == peer && &spans[i] != keep) {
			memset(&spans[i], 0, sizeof(spans[i]));
		}
	}
}

/** Fill the AAD (5046 clause 4.2.6.4.6); @p ext is the unencrypted extension data. */
static size_t build_aad(uint8_t *aad, uint16_t src, uint16_t dst, uint16_t msg_len, uint8_t seq,
			uint8_t flags, const uint8_t *ext, size_t ext_len)
{
	uint8_t *p = aad;

	/* Both take two bytes if one needs them, as in Long Range. */
	if (src > UINT8_MAX || dst > UINT8_MAX) {
		sys_put_be16(src, p);
		p += sizeof(uint16_t);
		sys_put_be16(dst, p);
		p += sizeof(uint16_t);
	} else {
		*p++ = src;
		*p++ = dst;
	}
	sys_put_be32(zwave_nwk_home_id(zwave_app_nwk()), p);
	p += sizeof(uint32_t);
	sys_put_be16(msg_len, p);
	p += sizeof(uint16_t);
	*p++ = seq;
	*p++ = flags;
	memcpy(p, ext, ext_len);

	return p + ext_len - aad;
}

/** Send a non-secure Security 2 command. Lock held. */
static void send_plain(uint8_t dst, const uint8_t *data, uint8_t len)
{
	int ret = zwave_ts_send(dst, data, len);

	if (ret != 0) {
		LOG_WRN("S2 command %02x to %u failed: %d", data[1], dst, ret);
	}
}

/** Nonce Report with SOS and a fresh REI, replacing what we had with @p peer. Lock held. */
static void send_nonce_report(uint8_t peer)
{
	struct span *s;
	uint8_t rsp[4 + S2_EI_LEN] = {ZWAVE_CC_SECURITY_2, S2_NONCE_REPORT, ++tx_seq, NONCE_SOS};

	span_forget(peer, NULL);
	s = span_alloc();
	s->type = SPAN_LOCAL_REI;
	s->peer = peer;
	random_bytes(s->rei, S2_EI_LEN);
	memcpy(&rsp[4], s->rei, S2_EI_LEN);
	send_plain(peer, rsp, sizeof(rsp));
}

/** Encrypt and send now; a SPAN or the peer's REI exists. Lock held. */
static int encap_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len)
{
	uint8_t f[ENCAP_HDR_LEN + EXT_SPAN_LEN + EXT_MOS_LEN + PAYLOAD_MAX + S2_TAG_LEN];
	uint8_t aad[AAD_FIXED_LEN + EXT_SPAN_LEN + EXT_MOS_LEN];
	uint8_t nonce[S2_KEY_LEN];
	struct span *s = span_find(dst, SPAN_PEER_REI, 0);
	uint8_t n = ENCAP_HDR_LEN;
	size_t aad_len;
	int ret;

	f[0] = ZWAVE_CC_SECURITY_2;
	f[1] = S2_MSG_ENCAP;
	f[2] = ++tx_seq;
	f[3] = 0;
	if (s != NULL) {
		/* Start a SPAN with the peer's REI and ours (5046 clause 4.2.6.5.1 step 1.b). */
		uint8_t sei[S2_EI_LEN], mei[S2_SEED_LEN];

		random_bytes(sei, sizeof(sei));
		ret = s2_mei(sei, s->rei, mei);
		if (ret == 0) {
			ret = s2_drbg_init(&s->drbg, mei, keys[sec].pers);
		}
		if (ret != 0) {
			return ret;
		}
		span_forget(dst, s);
		s->type = SPAN_ESTABLISHED;
		s->sec = sec;
		f[3] |= ENCAP_EXT;
		f[n++] = EXT_SPAN_LEN;
		f[n++] = EXT_CRITICAL | EXT_SPAN;
		memcpy(&f[n], sei, S2_EI_LEN);
		n += S2_EI_LEN;
	} else {
		s = span_find(dst, SPAN_ESTABLISHED, sec);
	}
	s->used = ++span_clock;
	if (mos_reply_peer == dst) {
		/* MOS Extension in the answer to a supervised follow-up (5046 4.2.6.5.3). */
		if (f[3] & ENCAP_EXT) {
			f[ENCAP_HDR_LEN + 1] |= EXT_MORE;
		}
		f[3] |= ENCAP_EXT;
		f[n++] = EXT_MOS_LEN;
		f[n++] = EXT_MOS;
		mos_reply_peer = 0;
	}

	memcpy(&f[n], data, len);
	aad_len = build_aad(aad, zwave_nwk_node_id(zwave_app_nwk()), dst, n + len + S2_TAG_LEN,
			    f[2], f[3], &f[ENCAP_HDR_LEN], n - ENCAP_HDR_LEN);
	ret = s2_drbg_generate(&s->drbg, nonce);
	if (ret == 0) {
		ret = s2_ccm_encrypt(keys[sec].ccm, nonce, aad, aad_len, &f[n], len);
	}
	if (ret != 0) {
		return ret;
	}

	return zwave_ts_send(dst, f, n + len + S2_TAG_LEN);
}

int zwave_s2_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len)
{
	int ret;

	if (len > PAYLOAD_MAX || dst == ZWAVE_NODE_ID_BROADCAST) {
		/* shortcut: S2 Multicast is received, not sent. */
		return -EMSGSIZE;
	}

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	if (!(have_keys & BIT(sec))) {
		ret = -EACCES;
	} else if (span_find(dst, SPAN_PEER_REI, 0) != NULL ||
		   span_find(dst, SPAN_ESTABLISHED, sec) != NULL) {
		ret = encap_send(dst, sec, data, len);
	} else if (pending.busy && k_uptime_get() - pending.since < NONCE_WAIT_MS) {
		ret = -EBUSY;
	} else {
		/* Hold the frame back and ask for a nonce (5046 clause 4.2.6.5.1 step 1.c). */
		const uint8_t get[] = {ZWAVE_CC_SECURITY_2, S2_NONCE_GET, ++tx_seq};

		memcpy(pending.data, data, len);
		pending.len = len;
		pending.dst = dst;
		pending.sec = sec;
		pending.since = k_uptime_get();
		pending.busy = true;
		ret = zwave_ts_send(dst, get, sizeof(get));
	}
	k_mutex_unlock(&zwave_s2_lock);

	return ret;
}

/** Whether a Sequence Number from @p src is new; remembers it. Lock held. */
static bool new_seq(uint8_t src, uint8_t seq)
{
	if (rx_seq[src] == seq + 1U) {
		return false;
	}
	rx_seq[src] = seq + 1U;

	return true;
}

/** Try to decrypt with the next nonces of @p d; on success, @p d is advanced. */
static bool try_span(struct s2_drbg *d, uint8_t sec, const uint8_t *aad, size_t aad_len,
		     const uint8_t *ct, size_t ct_len, uint8_t *out, int tries)
{
	for (int i = 0; i < tries; i++) {
		uint8_t nonce[S2_KEY_LEN];

		if (s2_drbg_generate(d, nonce) != 0) {
			return false;
		}
		if (s2_ccm_decrypt(keys[sec].ccm, nonce, aad, aad_len, ct, ct_len, out) == 0) {
			return true;
		}
	}

	return false;
}

/** The MPAN entry of (@p owner, @p group), or NULL. Lock held. */
static struct mpan *mpan_find(uint8_t owner, uint8_t group)
{
	for (size_t i = 0; i < ARRAY_SIZE(mpans); i++) {
		if (mpans[i].in_table && mpans[i].owner == owner && mpans[i].group == group) {
			return &mpans[i];
		}
	}

	return NULL;
}

/** A new MPAN entry, replacing the least recently used one. Lock held. */
static struct mpan *mpan_add(uint8_t owner, uint8_t group)
{
	struct mpan *e = &mpans[0];

	for (size_t i = 0; i < ARRAY_SIZE(mpans); i++) {
		if (!mpans[i].in_table) {
			e = &mpans[i];
			break;
		}
		if (mpans[i].lru < e->lru) {
			e = &mpans[i];
		}
	}
	memset(e, 0, sizeof(*e));
	e->in_table = true;
	e->owner = owner;
	e->group = group;
	e->lru = ++span_clock;

	return e;
}

/** Inner MPAN state + 1, as a 16-byte unsigned integer (5046 clause 4.2.6.4.23). */
static void mpan_increment(uint8_t state[S2_KEY_LEN])
{
	for (int i = S2_KEY_LEN - 1; i >= 0 && ++state[i] == 0; i--) {
	}
}

/** Out of sync for (@p owner, @p group): say so at the next singlecast follow-up. Lock held. */
static void mpan_out_of_sync(uint8_t owner, uint8_t group)
{
	struct mpan *e = mpan_find(owner, group);

	if (e == NULL) {
		e = mpan_add(owner, group);
	}
	if (!e->mos) {
		e->mos = true;
		e->mos_reported = false;
	}
}

/**
 * @brief A singlecast follow-up for (@p owner, @p group): advance the MPAN (5046 Table 4.10).
 *
 * @return Whether to report MOS: the group is unknown or out of sync, not yet reported.
 */
static bool mpan_follow_up(uint8_t owner, uint8_t group)
{
	struct mpan *e = mpan_find(owner, group);

	if (e != NULL && e->synced && !e->mos) {
		mpan_increment(e->state);
		return false;
	}
	mpan_out_of_sync(owner, group);
	e = mpan_find(owner, group);
	if (e->mos_reported) {
		/* MOS only once per (owner, group) (5046 clause 4.2.6.5.10). */
		return false;
	}
	e->mos_reported = true;

	return true;
}

/**
 * @brief After a frame from @p owner, forget its groups reported MOS that got no MPAN with it,
 *	  so that they can be joined again (5046 clause 4.2.6.5.6). Lock held.
 *
 * @param owner The sender.
 * @param just_reported Group reported for this very frame, or -1.
 */
static void mpan_forget(uint8_t owner, int just_reported)
{
	ARRAY_FOR_EACH_PTR(mpans, e) {
		if (e->in_table && e->owner == owner && e->mos_reported &&
		    e->group != just_reported) {
			memset(e, 0, sizeof(*e));
		}
	}
}

/** S2 Multicast frame: decrypt with the group's MPAN and dispatch (5046 4.2.6.5.3). */
static void mc_decap(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len, uint8_t off,
		     uint8_t group)
{
	uint8_t aad[AAD_FIXED_LEN + UINT8_MAX];
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_cc_ctx inner = *ctx;
	struct mpan *e = mpan_find(ctx->src, group);
	uint8_t state[S2_KEY_LEN];
	size_t aad_len, pt_len = len - off - S2_TAG_LEN;
	bool ok = false;

	if (e == NULL) {
		/* Often another node's group: it must not take the place of one of ours. */
		return;
	}
	if (!e->synced || e->mos || !(have_keys & BIT(e->sec)) || (data[3] & ENCAP_ENC_EXT)) {
		mpan_out_of_sync(ctx->src, group);
		return;
	}
	/* The Destination Tag is the Group ID (5046 clause 4.2.6.4.6). */
	aad_len = build_aad(aad, ctx->src, group, len, data[2], data[3], &data[ENCAP_HDR_LEN],
			    off - ENCAP_HDR_LEN);
	memcpy(state, e->state, sizeof(state));
	for (int i = 0; i < MPAN_TRIES && !ok; i++) {
		uint8_t nonce[S2_KEY_LEN];

		ok = s2_aes(keys[e->sec].mpan, state, nonce) == 0 &&
		     s2_ccm_decrypt(keys[e->sec].ccm, nonce, aad, aad_len, &data[off], len - off,
				    pt) == 0;
		mpan_increment(state);
	}
	if (!ok) {
		mpan_out_of_sync(ctx->src, group);
		return;
	}
	memcpy(e->state, state, sizeof(state));
	e->lru = ++span_clock;
	if (pt_len < 2) {
		return;
	}

	inner.sec = e->sec;
	k_mutex_unlock(&zwave_s2_lock);
	(void)zwave_cc_dispatch(&inner, pt, pt_len);
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
}

/**
 * @brief Message Encapsulation: authenticate, decrypt and dispatch (5046 clause 4.2.6.5.1
 *	  step 4); S2 Multicast and singlecast follow-ups update the MPANs.
 */
static void decap(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t aad[AAD_FIXED_LEN + UINT8_MAX];
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE + UINT8_MAX];
	const uint8_t *sei = NULL;
	struct zwave_cc_ctx inner = *ctx;
	uint8_t off = ENCAP_HDR_LEN;
	uint8_t sec = ZWAVE_SEC_NONE;
	size_t aad_len, pt_len;
	bool more = data[3] & ENCAP_EXT;
	bool has_group = false, mos, supervised;
	uint8_t group = 0;

	/* Unencrypted extensions. */
	while (more) {
		uint8_t elen, type;

		if (off + EXT_MIN_LEN > len || data[off] < EXT_MIN_LEN || off + data[off] > len) {
			return;
		}
		elen = data[off];
		type = FIELD_GET(EXT_TYPE, data[off + 1]);
		more = data[off + 1] & EXT_MORE;
		if (type == EXT_SPAN && elen == EXT_SPAN_LEN) {
			sei = &data[off + 2];
		} else if (type == EXT_MGRP && elen == EXT_MGRP_LEN) {
			group = data[off + 2];
			has_group = true;
		} else if (type != EXT_MOS && (data[off + 1] & EXT_CRITICAL)) {
			return;
		}
		off += elen;
	}
	if (off + S2_TAG_LEN > len) {
		return;
	}
	if (ctx->group) {
		if (has_group && sei == NULL) {
			mc_decap(ctx, data, len, off, group);
		}
		return;
	}
	/*
	 * Before decrypting: the SPAN is past a repeated frame, and another nonce would make the
	 * sender's next frame unreadable too (5046 clause 4.2.6.5).
	 */
	if (!new_seq(ctx->src, data[2])) {
		return;
	}
	aad_len = build_aad(aad, ctx->src, zwave_nwk_node_id(zwave_app_nwk()), len, data[2],
			    data[3], &data[ENCAP_HDR_LEN], off - ENCAP_HDR_LEN);
	pt_len = len - off - S2_TAG_LEN;

	if (sei != NULL) {
		struct span *s = span_find(ctx->src, SPAN_LOCAL_REI, 0);
		uint8_t mei[S2_SEED_LEN];

		/* The class is not said: try each key we have (5046 clause 4.2.6.5.1 step 4.b). */
		if (s != NULL && s2_mei(sei, s->rei, mei) == 0) {
			for (uint8_t c = ZWAVE_SEC_S2_UNAUTH; c <= ZWAVE_SEC_TEMP; c++) {
				struct s2_drbg d;

				if (!(have_keys & BIT(c)) ||
				    s2_drbg_init(&d, mei, keys[c].pers) != 0 ||
				    !try_span(&d, c, aad, aad_len, &data[off], len - off, pt, 1)) {
					continue;
				}
				span_forget(ctx->src, s);
				s->type = SPAN_ESTABLISHED;
				s->sec = c;
				s->drbg = d;
				s->used = ++span_clock;
				sec = c;
				break;
			}
		}
	} else {
		for (size_t i = 0; i < ARRAY_SIZE(spans) && sec == ZWAVE_SEC_NONE; i++) {
			struct span *s = &spans[i];
			struct s2_drbg d = s->drbg;

			if (s->type != SPAN_ESTABLISHED || s->peer != ctx->src ||
			    !try_span(&d, s->sec, aad, aad_len, &data[off], len - off, pt,
				      SPAN_TRIES)) {
				continue;
			}
			s->drbg = d;
			s->used = ++span_clock;
			sec = s->sec;
		}
	}

	if (sec == ZWAVE_SEC_NONE) {
		LOG_DBG("S2 frame from %u not authentic", ctx->src);
		send_nonce_report(ctx->src);
		return;
	}

	/* Encrypted extensions. */
	off = 0;
	more = data[3] & ENCAP_ENC_EXT;
	while (more) {
		if (off + EXT_MIN_LEN > pt_len || pt[off] < EXT_MIN_LEN || off + pt[off] > pt_len) {
			return;
		}
		if (FIELD_GET(EXT_TYPE, pt[off + 1]) == EXT_MPAN && pt[off] == EXT_MPAN_LEN &&
		    !has_group) {
			struct mpan *e = mpan_find(ctx->src, pt[off + 2]);

			if (e == NULL) {
				e = mpan_add(ctx->src, pt[off + 2]);
			}
			memcpy(e->state, &pt[off + 3], S2_KEY_LEN);
			e->sec = sec;
			e->synced = true;
			e->mos = false;
			e->mos_reported = false;
		} else if (pt[off + 1] & EXT_CRITICAL) {
			return;
		}
		more = pt[off + 1] & EXT_MORE;
		off += pt[off];
	}

	/* A singlecast follow-up; MOS goes in the Supervision Report if there is one. */
	mos = has_group && mpan_follow_up(ctx->src, group);
	mpan_forget(ctx->src, mos ? group : -1);
	supervised = pt_len - off >= 2 && pt[off] == ZWAVE_CC_SUPERVISION &&
		     pt[off + 1] == SUPERVISION_GET;
	if (mos && supervised) {
		mos_reply_peer = ctx->src;
	}
	if (pt_len - off >= 2) {
		inner.sec = sec;
		k_mutex_unlock(&zwave_s2_lock);
		(void)zwave_cc_dispatch(&inner, &pt[off], pt_len - off);
		k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	}
	mos_reply_peer = 0;
	if (mos && !supervised) {
		const uint8_t rsp[] = {ZWAVE_CC_SECURITY_2, S2_NONCE_REPORT, ++tx_seq, NONCE_MOS};

		send_plain(ctx->src, rsp, sizeof(rsp));
	}
}

/* Bootstrapping, lock held. */

/** End bootstrapping: forget the temporary key and keys not granted. */
static void boot_cleanup(void)
{
	k_work_cancel_delayable(&boot_work);
	boot.state = BOOT_IDLE;
	zwave_nwk_keep_awake(zwave_app_nwk(), false);
	have_keys &= ~BIT(ZWAVE_SEC_TEMP);
	for (uint8_t c = ZWAVE_SEC_S2_UNAUTH; c <= ZWAVE_SEC_S2_ACCESS; c++) {
		if (!(st.granted & key_bit(c))) {
			have_keys &= ~BIT(c);
		}
	}
}

/** Bootstrapping failed or did not start; the node keeps no key of this attempt. */
static void boot_abort(void)
{
	bool running = boot.state != BOOT_IDLE;

	boot_cleanup();
	if (running) {
		zwave_app_s2_result(false);
	}
}

static void kex_fail(uint8_t type, uint8_t sec)
{
	const uint8_t fail[] = {ZWAVE_CC_SECURITY_2, S2_KEX_FAIL, type};

	LOG_WRN("S2 bootstrapping failed: %u", type);
	if (sec == ZWAVE_SEC_NONE) {
		send_plain(boot.includer, fail, sizeof(fail));
	} else {
		(void)zwave_s2_send(boot.includer, sec, fail, sizeof(fail));
	}
	boot_abort();
}

static void boot_wait(enum boot_state state, k_timeout_t timeout)
{
	boot.state = state;
	k_work_reschedule_for_queue(&zwave_app_workq, &boot_work, timeout);
}

static void send_kex_echo(void)
{
	uint8_t echo[KEX_LEN];

	memcpy(echo, boot.set, sizeof(echo));
	echo[2] |= KEX_ECHO;
	(void)zwave_s2_send(boot.includer, ZWAVE_SEC_TEMP, echo, sizeof(echo));
}

/** Ask for the next granted key, highest first, or finish (5046 clause 4.2.6.6.4 step 20). */
static void request_next_key(void)
{
	for (uint8_t c = ZWAVE_SEC_S2_ACCESS; c >= ZWAVE_SEC_S2_UNAUTH; c--) {
		if ((boot.granted & key_bit(c)) && !(boot.done & key_bit(c))) {
			const uint8_t get[] = {ZWAVE_CC_SECURITY_2, S2_NETWORK_KEY_GET, key_bit(c)};

			boot.current = c;
			(void)zwave_s2_send(boot.includer, ZWAVE_SEC_TEMP, get, sizeof(get));
			boot_wait(BOOT_WAIT_KEY_REPORT, TB_SHORT);
			return;
		}
	}

	const uint8_t end[] = {ZWAVE_CC_SECURITY_2, S2_TRANSFER_END, TE_KEY_REQ_COMPLETE};

	(void)zwave_s2_send(boot.includer, ZWAVE_SEC_TEMP, end, sizeof(end));
	st.granted = boot.done;
	boot_cleanup();
	LOG_INF("S2 bootstrapping done, keys %02x", st.granted);
	zwave_store_s2();
	zwave_app_security_changed();
	/* In Long Range only keys that need authentication count (5006 clause 6.5.4.1.4). */
	zwave_app_s2_result(st.granted != 0 || !on_lr());
}

static void boot_timeout(struct k_work *work)
{
	ARG_UNUSED(work);

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	if (boot.state == BOOT_WAIT_KEX_ECHO && ++boot.echoes < ECHO_REPEATS) {
		send_kex_echo();
		k_work_reschedule_for_queue(&zwave_app_workq, &boot_work, ECHO_INTERVAL);
	} else if (boot.state != BOOT_IDLE) {
		/* Timeouts abort silently (5046 clause 4.2.6.6.4). */
		LOG_WRN("S2 bootstrapping timed out in state %d", boot.state);
		boot_abort();
	}
	k_mutex_unlock(&zwave_s2_lock);
}

/** KEX Set from the including node: check it, then send our public key (steps 6 and 7). */
static void kex_set(const uint8_t *data, uint8_t len)
{
	uint8_t rsp[3 + S2_X25519_LEN] = {ZWAVE_CC_SECURITY_2, S2_PUBLIC_KEY_REPORT, 0};
	uint8_t granted = data[5] & KNOWN_KEYS;

	if (data[2] & KEX_ECHO) {
		boot_abort();
		return;
	}
	if (data[3] != KEX_SCHEME_1) {
		kex_fail(KEX_FAIL_KEX_SCHEME, ZWAVE_SEC_NONE);
		return;
	}
	if (data[4] != KEX_CURVE_25519) {
		kex_fail(KEX_FAIL_KEX_CURVES, ZWAVE_SEC_NONE);
		return;
	}
	/* CSA was not requested; S0 is not supported. */
	if ((granted & ~boot.report[5]) || (data[2] & KEX_CSA)) {
		kex_fail(KEX_FAIL_KEX_KEY, ZWAVE_SEC_NONE);
		return;
	}
	memcpy(boot.set, data, KEX_LEN);
	boot.granted = granted;
	boot.done = 0;

	memcpy(&rsp[3], pub_key, S2_X25519_LEN);
	if (granted & AUTH_KEYS) {
		memset(&rsp[3], 0, PUBKEY_OBFUSCATED);
	}
	send_plain(boot.includer, rsp, sizeof(rsp));
	boot_wait(BOOT_WAIT_PUBKEY, TB_SHORT);
}

/** The including node's public key: derive the temporary keys (steps 11 to 16). */
static void public_key(const uint8_t *data, uint8_t len)
{
	uint8_t shared[S2_X25519_LEN];

	if (len < 3 + S2_X25519_LEN || !(data[2] & PUBKEY_INCLUDING)) {
		boot_abort();
		return;
	}
	if (s2_x25519_shared(st.priv, &data[3], shared) != 0 ||
	    s2_temp_keys(shared, &data[3], pub_key, &keys[ZWAVE_SEC_TEMP]) != 0) {
		boot_abort();
		return;
	}
	have_keys |= BIT(ZWAVE_SEC_TEMP);
	span_forget(boot.includer, NULL);
	boot.echoes = 0;
	boot.state = BOOT_WAIT_KEX_ECHO;
	send_kex_echo();
	k_work_reschedule_for_queue(&zwave_app_workq, &boot_work, ECHO_INTERVAL);
}

/** Security Class a bootstrapping command must come with, or UINT8_MAX for any. */
static uint8_t expected_sec(const uint8_t *data, uint8_t len)
{
	switch (data[1]) {
	case S2_KEX_GET:
	case S2_KEX_SET:
	case S2_PUBLIC_KEY_REPORT:
		return ZWAVE_SEC_NONE;
	case S2_KEX_REPORT:
		/* Only the echo concerns the joining node. */
		return len > 2 && (data[2] & KEX_ECHO) ? ZWAVE_SEC_TEMP : UINT8_MAX;
	case S2_NETWORK_KEY_REPORT:
	case S2_TRANSFER_END:
		/* The temporary channel (5046 clause 4.2.6.6.4 step 15). */
		return ZWAVE_SEC_TEMP;
	default:
		return UINT8_MAX;
	}
}

/** A bootstrapping command from the including node, at Security Class @p sec. */
static void bootstrap(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t cmd = data[1];

	if (boot.state == BOOT_IDLE || ctx->group ||
	    (boot.state != BOOT_WAIT_KEX_GET && ctx->src != boot.includer)) {
		/* No error indication outside bootstrapping (5046 clause 4.2.6.6.5). */
		return;
	}
	if (cmd == S2_KEX_FAIL) {
		LOG_WRN("S2 bootstrapping cancelled: %u", len > 2 ? data[2] : 0);
		boot_abort();
		return;
	}
	if (ctx->src == boot.includer && boot.state != BOOT_WAIT_KEX_GET &&
	    expected_sec(data, len) != UINT8_MAX && expected_sec(data, len) != ctx->sec) {
		/* Wrong Security Class: KEX Fail at the class it came with (5046 4.2.6.6.5). */
		kex_fail(KEX_FAIL_AUTH, ctx->sec);
		return;
	}

	switch (boot.state) {
	case BOOT_WAIT_KEX_GET:
	case BOOT_WAIT_KEX_SET:
		if (cmd == S2_KEX_GET && ctx->sec == ZWAVE_SEC_NONE) {
			/* No S0 once S2 bootstrapping began, even if it fails (5046 4.2.5.1). */
			zwave_s0_block();
			boot.includer = ctx->src;
			boot.report[0] = ZWAVE_CC_SECURITY_2;
			boot.report[1] = S2_KEX_REPORT;
			boot.report[2] = KEX_NLS_SUPPORT;
			boot.report[3] = KEX_SCHEME_1;
			boot.report[4] = KEX_CURVE_25519;
			/* Long Range has no other keys (5046 clause 7.2.9.1). */
			boot.report[5] = CONFIG_ZWAVE_APP_S2_KEYS & (on_lr() ? AUTH_KEYS : S2_KEYS);
			send_plain(ctx->src, boot.report, KEX_LEN);
			boot_wait(BOOT_WAIT_KEX_SET, TB2);
		} else if (cmd == S2_KEX_SET && boot.state == BOOT_WAIT_KEX_SET &&
			   ctx->sec == ZWAVE_SEC_NONE && len >= KEX_LEN) {
			kex_set(data, len);
		}
		break;
	case BOOT_WAIT_PUBKEY:
		if (cmd == S2_PUBLIC_KEY_REPORT && ctx->sec == ZWAVE_SEC_NONE) {
			public_key(data, len);
		}
		break;
	case BOOT_WAIT_KEX_ECHO:
		if (cmd != S2_KEX_REPORT || len < KEX_LEN || !(data[2] & KEX_ECHO)) {
			break;
		}
		if (ctx->sec != ZWAVE_SEC_TEMP || (data[2] & ~KEX_ECHO) != boot.report[2] ||
		    memcmp(&data[3], &boot.report[3], KEX_LEN - 3) != 0) {
			kex_fail(KEX_FAIL_AUTH, ZWAVE_SEC_TEMP);
			break;
		}
		request_next_key();
		break;
	case BOOT_WAIT_KEY_REPORT:
		if (cmd != S2_NETWORK_KEY_REPORT || ctx->sec != ZWAVE_SEC_TEMP) {
			break;
		}
		if (len < 3 + S2_KEY_LEN || data[2] != key_bit(boot.current)) {
			kex_fail(KEX_FAIL_KEY_REPORT, ZWAVE_SEC_TEMP);
			break;
		}
		memcpy(st.keys[boot.current - ZWAVE_SEC_S2_UNAUTH], &data[3], S2_KEY_LEN);
		if (derive(boot.current) != 0) {
			boot_abort();
			break;
		}
		{
			const uint8_t verify[] = {ZWAVE_CC_SECURITY_2, S2_NETWORK_KEY_VERIFY};

			(void)zwave_s2_send(boot.includer, boot.current, verify, sizeof(verify));
		}
		boot_wait(BOOT_WAIT_TRANSFER_END, TB_SHORT);
		break;
	case BOOT_WAIT_TRANSFER_END:
		if (cmd != S2_TRANSFER_END || ctx->sec != ZWAVE_SEC_TEMP || len < 3) {
			break;
		}
		if (!(data[2] & TE_KEY_VERIFIED)) {
			boot_abort();
			break;
		}
		boot.done |= key_bit(boot.current);
		request_next_key();
		break;
	default:
		break;
	}
}

/** Commands Supported Report: the secure command classes, at the highest class only. */
static void commands_supported(const struct zwave_cc_ctx *ctx)
{
	uint8_t rsp[2 + ZWAVE_NWK_MAX_NIF_CCS] = {ZWAVE_CC_SECURITY_2,
						  S2_COMMANDS_SUPPORTED_REPORT};
	uint8_t n = 2;

	if (zwave_cc_supported_at(ctx->sec)) {
		STRUCT_SECTION_FOREACH(zwave_cc, c) {
			if (c->in_nif && !c->insecure && n < sizeof(rsp)) {
				rsp[n++] = c->cc;
			}
		}
	}
	zwave_cc_reply(ctx, rsp, n);
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	enum zwave_cc_status status = ZWAVE_CC_SUCCESS;

	if (!started) {
		return ZWAVE_CC_NO_SUPPORT;
	}

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	switch (data[1]) {
	case S2_NONCE_GET:
		if (!ctx->group && ctx->sec == ZWAVE_SEC_NONE && len >= 3 &&
		    new_seq(ctx->src, data[2])) {
			send_nonce_report(ctx->src);
		}
		break;
	case S2_NONCE_REPORT:
		if (ctx->sec != ZWAVE_SEC_NONE || len < 4 || !new_seq(ctx->src, data[2]) ||
		    !(data[3] & NONCE_SOS) || len < 4 + S2_EI_LEN) {
			break;
		}
		{
			struct span *s;

			span_forget(ctx->src, NULL);
			s = span_alloc();
			s->type = SPAN_PEER_REI;
			s->peer = ctx->src;
			memcpy(s->rei, &data[4], S2_EI_LEN);
		}
		if (pending.busy && pending.dst == ctx->src) {
			pending.busy = false;
			(void)encap_send(pending.dst, pending.sec, pending.data, pending.len);
		}
		break;
	case S2_MSG_ENCAP:
		if (ctx->sec == ZWAVE_SEC_NONE && len >= ENCAP_HDR_LEN + S2_TAG_LEN) {
			decap(ctx, data, len);
		}
		break;
	case S2_NLS_STATE_GET:
		if (!ctx->group && ctx->sec != ZWAVE_SEC_NONE && ctx->sec == zwave_s2_highest()) {
			const uint8_t rsp[] = {ZWAVE_CC_SECURITY_2, S2_NLS_STATE_REPORT,
					       NLS_CAPABILITY | (nls ? NLS_ENABLED : 0)};

			zwave_cc_reply(ctx, rsp, sizeof(rsp));
		}
		break;
	case S2_NLS_STATE_SET:
		/* Once enabled it stays until the node leaves the network (5046 4.2.7.1). */
		if (ctx->sec == ZWAVE_SEC_NONE || ctx->sec != zwave_s2_highest()) {
			status = ZWAVE_CC_NO_SUPPORT;
		} else if (len < 3 || data[2] != NLS_STATE_ENABLE) {
			status = ZWAVE_CC_FAIL;
		} else if (!nls) {
			nls = 1;
			zwave_nwk_set_nls(zwave_app_nwk(), true);
			zwave_store_s2();
		}
		break;
	case S2_COMMANDS_SUPPORTED_GET:
		if (ctx->sec != ZWAVE_SEC_NONE && ctx->sec != ZWAVE_SEC_TEMP && !ctx->group) {
			commands_supported(ctx);
		}
		break;
	default:
		if (len >= 2) {
			bootstrap(ctx, data, len);
		}
		break;
	}
	k_mutex_unlock(&zwave_s2_lock);

	return status;
}

void zwave_s2_flush(void)
{
	int64_t end = k_uptime_get() + NONCE_WAIT_MS;

	while (pending.busy && k_uptime_get() < end) {
		k_sleep(K_MSEC(FLUSH_POLL_MS));
	}
}

void zwave_s2_resync(uint8_t peer)
{
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	span_forget(peer, NULL);
	k_mutex_unlock(&zwave_s2_lock);
}

void zwave_s2_cancel(void)
{
	if (boot.state == BOOT_WAIT_KEX_GET) {
		boot_abort();
	}
}

void zwave_s2_included(void)
{
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	boot_wait(BOOT_WAIT_KEX_GET, TB1);
	/* The user may take minutes to enter the PIN: an FL node must not sleep meanwhile. */
	zwave_nwk_keep_awake(zwave_app_nwk(), true);
	k_mutex_unlock(&zwave_s2_lock);
}

int zwave_s2_start(void)
{
	static const uint8_t zero[S2_SEED_LEN];
	uint8_t entropy[S2_SEED_LEN];
	int ret;

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	ret = s2_crypto_init();
	if (ret == 0 && !started) {
		/* No key without true randomness (5046 clause 4.2.6.4.8). */
		ret = sys_csrand_get(entropy, sizeof(entropy));
		if (ret == 0) {
			ret = s2_drbg_init(&prng, entropy, zero);
		}
	}
	if (ret == 0) {
		started = true;
		random_bytes(&tx_seq, 1);
		if (memcmp(st.priv, zero, sizeof(st.priv)) == 0) {
			/* The learn mode key pair, kept for life (5046 clause 4.2.6.6.2). */
			random_bytes(st.priv, sizeof(st.priv));
			zwave_store_s2();
		}
		ret = s2_x25519_public(st.priv, pub_key);
		zwave_nwk_set_nls(zwave_app_nwk(), nls != 0 && st.granted != 0);
		have_keys = 0;
		for (uint8_t c = ZWAVE_SEC_S2_UNAUTH; c <= ZWAVE_SEC_S2_ACCESS && ret == 0; c++) {
			if (st.granted & key_bit(c)) {
				ret = derive(c);
			}
		}
	}
	k_mutex_unlock(&zwave_s2_lock);

	return ret;
}

int zwave_app_dsk(uint8_t dsk[ZWAVE_DSK_LEN])
{
	int ret = started ? 0 : -EAGAIN;

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	if (ret == 0) {
		memcpy(dsk, pub_key, ZWAVE_DSK_LEN);
	}
	k_mutex_unlock(&zwave_s2_lock);

	return ret;
}

struct zwave_s2_stored *zwave_s2_stored(void)
{
	return &st;
}

uint8_t *zwave_s2_nls(void)
{
	return &nls;
}

/** Forget the network keys, SPANs and bootstrapping; the key pair stays. */
static void reset(void)
{
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	boot_cleanup();
	st.granted = 0;
	memset(st.keys, 0, sizeof(st.keys));
	have_keys = 0;
	nls = 0;
	zwave_nwk_set_nls(zwave_app_nwk(), false);
	memset(spans, 0, sizeof(spans));
	memset(mpans, 0, sizeof(mpans));
	memset(rx_seq, 0, sizeof(rx_seq));
	pending.busy = false;
	k_mutex_unlock(&zwave_s2_lock);
}

ZWAVE_CC_DEFINE(zwave_cc_security_2, .cc = ZWAVE_CC_SECURITY_2, .version = 2, .in_nif = true,
		.insecure = true, .handle = handle, .reset = reset);
