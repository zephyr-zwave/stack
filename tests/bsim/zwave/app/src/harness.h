/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The network around the node under test, for one test source per image.
 *
 * Radio B carries the node under test, included as NodeID 2. Radios A and C carry nodes
 * scripted by the test on bare MACs: the controller (NodeID 1) and another node (NodeID 3).
 * With @ref on_lr set, the network is one of Long Range, where the node has another NodeID.
 */

#ifndef ZWAVE_TESTS_APP_HARNESS_H_
#define ZWAVE_TESTS_APP_HARNESS_H_

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/zwave/app.h>
#include <zephyr/ztest.h>

#include "app_internal.h"
#include "s2_crypto.h"

/** HomeID of the network. */
#define HOME_ID     0xC0FFEE01
/** NodeID of the controller, on radio A. */
#define CTL         1
/** NodeID of the node under test, on radio B. */
#define DUT         2
/** NodeID of the other scripted node, on radio C. */
#define OTHER       3
/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2 1
/** How long the node may take to answer. */
#define SETTLE      K_MSEC(200)
/** Most frames a scripted node records. */
#define MAX_LOG     32

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));
static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));
static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** A frame a scripted node received, with a copy of its payload. */
struct logged {
	/** Source NodeID. */
	uint16_t src;
	/** Destination NodeID. */
	uint16_t dst;
	/** HomeID. */
	uint32_t home_id;
	/** Uptime at which it came, in ms. */
	int64_t time;
	/** Channel. */
	uint8_t channel;
	/** Data rate, an @ref zwave_radio_rate. */
	uint8_t rate;
	/** Whether it asks for an ACK. */
	bool ack_req;
	/** Payload length. */
	uint8_t len;
	/** Copy of the payload. */
	uint8_t data[ZWAVE_RADIO_MAX_FRAME_SIZE];
};

/** A scripted node on a bare MAC. */
struct peer {
	struct zwave_mac mac;
	struct logged log[MAX_LOG];
	size_t log_len;
	uint8_t seq;
};

static struct peer ctl, other;

/** NodeID of the node under test. */
static uint16_t dut = DUT;
/** Whether the network is one of Long Range. */
static bool on_lr;

/** Scripted node MAC callback: record everything. */
static inline void peer_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	struct peer *p = user_data;

	ARG_UNUSED(mac);

	if (p->log_len < MAX_LOG) {
		struct logged *l = &p->log[p->log_len++];

		l->src = f->src;
		l->dst = f->dst;
		l->home_id = f->home_id;
		l->time = k_uptime_get();
		l->channel = f->channel;
		l->rate = f->rate;
		l->ack_req = f->ack_req;
		l->len = f->payload_len;
		memcpy(l->data, f->payload, f->payload_len);
	}
}

/**
 * @brief Send a command from a scripted node to the node under test and let it answer.
 *
 * @param p Sender.
 * @param dst Destination: DUT or broadcast.
 * @param data The command.
 * @param len Its length.
 */
static inline void send_from(struct peer *p, uint16_t dst, const uint8_t *data, uint8_t len)
{
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = (p->seq++ % 0xF) + 1,
		.ack_req = dst != ZWAVE_NODE_ID_BROADCAST && dst != ZWAVE_NODE_ID_LR_BROADCAST,
		.channel = EU_CH_R1_R2,
		.rate = on_lr ? ZWAVE_RADIO_RATE_LR1 : ZWAVE_RADIO_RATE_R2,
		.payload = data,
		.payload_len = len,
	};

	p->log_len = 0;
	zassert_ok(zwave_mac_send(&p->mac, &tx));
	k_sleep(SETTLE);
}

/** Send from the controller. */
#define CTL_SEND(...)                                                                              \
	do {                                                                                       \
		const uint8_t cmd_[] = {__VA_ARGS__};                                              \
		send_from(&ctl, dut, cmd_, sizeof(cmd_));                                          \
	} while (0)

/**
 * @brief Find a frame a scripted node got from the node under test that starts with @p data.
 *
 * @param p The scripted node.
 * @param data Expected start.
 * @param len Its length.
 * @return The frame, or NULL.
 */
static inline const struct logged *find(const struct peer *p, const uint8_t *data, uint8_t len)
{
	for (size_t i = 0; i < p->log_len; i++) {
		const struct logged *l = &p->log[i];

		if (l->src == dut && l->len >= len && memcmp(l->data, data, len) == 0) {
			return l;
		}
	}

	return NULL;
}

/** Assert that a scripted node got exactly this frame. */
#define EXPECT(p, ...)                                                                             \
	do {                                                                                       \
		const uint8_t exp_[] = {__VA_ARGS__};                                              \
		const struct logged *l_ = find(p, exp_, sizeof(exp_));                             \
		zassert_not_null(l_, "no frame starting %02x %02x", exp_[0], exp_[1]);             \
		zassert_equal(l_->len, sizeof(exp_), "length %u", l_->len);                        \
	} while (0)

/** Assert that a scripted node got no frame starting with these bytes. */
#define EXPECT_NONE(p, ...)                                                                        \
	do {                                                                                       \
		const uint8_t exp_[] = {__VA_ARGS__};                                              \
		zassert_is_null(find(p, exp_, sizeof(exp_)));                                      \
	} while (0)

/** Start a scripted node. */
static inline void peer_start(struct peer *p, const struct device *radio, uint8_t node_id)
{
	p->log_len = 0;
	zassert_ok(zwave_mac_init(&p->mac, radio, peer_rx, p));
	zassert_ok(zwave_mac_set_address(&p->mac, HOME_ID, node_id));
	zassert_ok(zwave_mac_start(&p->mac));
}

/** What the node under test stores. */
static const char *const stored_keys[] = {"zwave/id",  "zwave/routes", "zwave/lifeline", "zwave/s2",
					  "zwave/nls", "zwave/s0",     "zwave/fw"};

/**
 * @brief Start the scripted nodes and the node under test, included and with nothing stored.
 *
 * @param info What the node under test is.
 * @param cb Its callbacks.
 */
static inline void harness_start(const struct zwave_app_info *info, const struct zwave_app_cb *cb)
{
	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	k_sleep(SETTLE);
	peer_start(&ctl, radio_a, CTL);
	peer_start(&other, radio_c, OTHER);
	zassert_ok(zwave_app_init(radio_b, info, cb));
	for (size_t i = 0; i < ARRAY_SIZE(stored_keys); i++) {
		(void)settings_delete(stored_keys[i]);
	}
	zassert_ok(zwave_app_start(HOME_ID, DUT));
}

/** Stop the node, whose work must not outlive a test. */
static inline void harness_stop(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)zwave_mac_stop(&zwave_app_nwk()->mac);
}

/** The controller's side of Security 2, scripted on the bare MAC. */
static struct {
	/** Keys by enum zwave_sec. */
	struct s2_keys keys[ZWAVE_SEC_TEMP + 1];
	/** The SPAN shared with the node under test. */
	struct s2_drbg span;
	/** Its Security Class, or ZWAVE_SEC_NONE for none. */
	uint8_t span_sec;
	/** Our REI, last given in a Nonce Report. */
	uint8_t rei[S2_EI_LEN];
	uint8_t seq;
	/** The last encapsulated frame, to repeat it. */
	uint8_t last[ZWAVE_RADIO_MAX_FRAME_SIZE];
	/** Its length. */
	uint8_t last_len;
} cs;

/** The network key the controller grants. */
static const uint8_t net_key[S2_KEY_LEN] = {0x10, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87,
					    0x98, 0xA9, 0xBA, 0xCB, 0xDC, 0xED, 0xFE, 0x0F};

static inline size_t cs_aad(uint8_t *aad, uint16_t src, uint16_t dst, const uint8_t *f, uint8_t len,
			    uint8_t hdr)
{
	size_t n = 0;

	/* 5046 clause 4.2.6.4.6: both NodeIDs in two bytes if one needs them. */
	if (on_lr) {
		sys_put_be16(src, &aad[0]);
		sys_put_be16(dst, &aad[2]);
		n = 4;
	} else {
		aad[n++] = src;
		aad[n++] = dst;
	}
	sys_put_be32(HOME_ID, &aad[n]);
	sys_put_be16(len, &aad[n + 4]);
	aad[n + 6] = f[2];
	aad[n + 7] = f[3];
	memcpy(&aad[n + 8], &f[4], hdr - 4);

	return n + 8 + hdr - 4;
}

/** Answer the node's Nonce Get with a fresh REI; our SPAN is then gone. */
static inline void cs_nonce_report(void)
{
	uint8_t rsp[4 + S2_EI_LEN] = {0x9F, 0x02, ++cs.seq, 0x01};

	for (size_t i = 0; i < S2_EI_LEN; i++) {
		cs.rei[i] = cs.seq + i;
	}
	memcpy(&rsp[4], cs.rei, S2_EI_LEN);
	cs.span_sec = ZWAVE_SEC_NONE;
	send_from(&ctl, dut, rsp, sizeof(rsp));
}

/**
 * @brief Decrypt the node's Message Encapsulation in the controller's log.
 *
 * @param sec Security Class expected.
 * @param out Plaintext.
 * @return Plaintext length.
 */
static inline size_t cs_decrypt(uint8_t sec, uint8_t *out)
{
	const struct logged *l = find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2);
	uint8_t aad[64], nonce[S2_KEY_LEN];
	uint8_t hdr = 4;
	size_t aad_len;

	zassert_not_null(l, "no S2 frame");
	for (bool more = l->data[3] & 0x01; more; hdr += l->data[hdr]) {
		more = l->data[hdr + 1] & 0x80;
		if ((l->data[hdr + 1] & 0x3F) == 0x01) {
			uint8_t mei[S2_SEED_LEN];

			zassert_equal(l->data[hdr], 18, "bad SPAN Extension");
			zassert_ok(s2_mei(&l->data[hdr + 2], cs.rei, mei));
			zassert_ok(s2_drbg_init(&cs.span, mei, cs.keys[sec].pers));
			cs.span_sec = sec;
		}
	}
	zassert_equal(cs.span_sec, sec, "no SPAN for this class");
	aad_len = cs_aad(aad, dut, CTL, l->data, l->len, hdr);
	zassert_ok(s2_drbg_generate(&cs.span, nonce));
	zassert_ok(s2_ccm_decrypt(cs.keys[sec].ccm, nonce, aad, aad_len, &l->data[hdr],
				  l->len - hdr, out),
		   "not authentic");

	return l->len - hdr - S2_TAG_LEN;
}

/** Assert the node's last S2 frame to the controller decrypts to these bytes. */
#define CS_EXPECT(sec, ...)                                                                        \
	do {                                                                                       \
		const uint8_t exp_[] = {__VA_ARGS__};                                              \
		uint8_t pt_[ZWAVE_RADIO_MAX_FRAME_SIZE];                                           \
		zassert_equal(cs_decrypt(sec, pt_), sizeof(exp_));                                 \
		zassert_mem_equal(pt_, exp_, sizeof(exp_));                                        \
	} while (0)

/**
 * @brief Decrypt the node's Supervision Get in the controller's log.
 *
 * @param sec Security Class expected.
 * @param cmd Command expected in it.
 * @param len Its length.
 * @return The Session ID.
 */
static inline uint8_t cs_supervised(uint8_t sec, const uint8_t *cmd, uint8_t len)
{
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	zassert_equal(cs_decrypt(sec, pt), 4 + len);
	zassert_equal(pt[0], 0x6C);
	zassert_equal(pt[1], 0x01);
	zassert_equal(pt[2] & 0xC0, 0, "no status updates, reserved bit clear");
	zassert_equal(pt[3], len);
	zassert_mem_equal(&pt[4], cmd, len);

	return pt[2];
}

/** Assert the node's last S2 frame is a Supervision Get of these bytes; gives the Session ID. */
#define CS_EXPECT_SUPERVISED(sec, ...)                                                             \
	cs_supervised(sec, (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

/**
 * @brief Send from the controller, S2 encapsulated; get a nonce first if needed.
 *
 * @param sec Security Class.
 * @param uext Unencrypted extensions, or NULL.
 * @param ulen Their length.
 * @param eext Encrypted extensions, or NULL.
 * @param elen Their length.
 * @param cmd The command.
 * @param len Its length.
 */
static inline void cs_send_ext(uint8_t sec, const uint8_t *uext, uint8_t ulen, const uint8_t *eext,
			       uint8_t elen, const uint8_t *cmd, uint8_t len)
{
	uint8_t f[ZWAVE_RADIO_MAX_FRAME_SIZE] = {0x9F, 0x03};
	uint8_t aad[64], nonce[S2_KEY_LEN];
	uint8_t n = 4;

	if (cs.span_sec != sec) {
		const uint8_t get[] = {0x9F, 0x01, ++cs.seq};
		static const uint8_t sei[S2_EI_LEN] = {0x5E, 0x15};
		uint8_t mei[S2_SEED_LEN];
		const struct logged *l;

		send_from(&ctl, dut, get, sizeof(get));
		l = find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2);
		zassert_not_null(l, "no Nonce Report");
		zassert_equal(l->data[3], 0x01, "no SOS");
		zassert_ok(s2_mei(sei, &l->data[4], mei));
		zassert_ok(s2_drbg_init(&cs.span, mei, cs.keys[sec].pers));
		cs.span_sec = sec;
		f[3] = 0x01;
		f[n++] = 18;
		f[n++] = ulen ? 0xC1 : 0x41;
		memcpy(&f[n], sei, S2_EI_LEN);
		n += S2_EI_LEN;
	}
	if (ulen) {
		f[3] |= 0x01;
		memcpy(&f[n], uext, ulen);
		n += ulen;
	}
	f[2] = ++cs.seq;
	if (elen) {
		f[3] |= 0x02;
		memcpy(&f[n], eext, elen);
	}
	memcpy(&f[n + elen], cmd, len);
	len += elen;
	zassert_ok(s2_drbg_generate(&cs.span, nonce));
	zassert_ok(s2_ccm_encrypt(cs.keys[sec].ccm, nonce, aad,
				  cs_aad(aad, CTL, dut, f, n + len + S2_TAG_LEN, n), &f[n], len));
	cs.last_len = n + len + S2_TAG_LEN;
	memcpy(cs.last, f, cs.last_len);
	send_from(&ctl, dut, f, cs.last_len);
}

static inline void cs_send(uint8_t sec, const uint8_t *cmd, uint8_t len)
{
	cs_send_ext(sec, NULL, 0, NULL, 0, cmd, len);
}

#define CS_SEND(sec, ...)                                                                          \
	do {                                                                                       \
		const uint8_t cmd_[] = {__VA_ARGS__};                                              \
		cs_send(sec, cmd_, sizeof(cmd_));                                                  \
	} while (0)

/** The network key the controller has for each S2 class. */
static inline void s2_net_key(uint8_t sec, uint8_t key[S2_KEY_LEN])
{
	memcpy(key, net_key, S2_KEY_LEN);
	key[0] ^= sec - ZWAVE_SEC_S2_UNAUTH;
}

/** Keys the node requests in its KEX Report. */
static uint8_t requested = 0x03;

/** Ask for the KEX Report and grant @p granted, up to the node's public key @p pub_b. */
static inline void s2_grant(uint8_t granted, uint8_t pub_b[S2_X25519_LEN])
{
	const struct logged *l;
	uint8_t dsk[ZWAVE_DSK_LEN];

	memset(&cs, 0, sizeof(cs));
	if (!on_lr) {
		zwave_s2_included();
	}
	CTL_SEND(0x9F, 0x04);                                  /* KEX Get */
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, requested); /* NLS supported */
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, granted);       /* KEX Set */
	l = find(&ctl, (const uint8_t[]){0x9F, 0x08, 0x00}, 3);
	zassert_not_null(l, "no Public Key Report");
	zassert_equal(l->len, 3 + S2_X25519_LEN);
	memcpy(pub_b, &l->data[3], S2_X25519_LEN);
	zassert_ok(zwave_app_dsk(dsk));
	if (granted & 0x06) {
		/* The user enters the PIN. */
		zassert_equal(sys_get_be16(pub_b), 0, "the PIN is not obfuscated");
		memcpy(pub_b, dsk, 2);
	}
	zassert_mem_equal(pub_b, dsk, ZWAVE_DSK_LEN, "public key is not the DSK");
}

/** Send the controller's public key for that of the node, @p pub_b. */
static inline void s2_public_key(const uint8_t pub_b[S2_X25519_LEN])
{
	uint8_t priv_a[S2_X25519_LEN], pub_a[S2_X25519_LEN], shared[S2_X25519_LEN];
	uint8_t pkr[3 + S2_X25519_LEN] = {0x9F, 0x08, 0x01};

	for (size_t i = 0; i < sizeof(priv_a); i++) {
		priv_a[i] = i + 1;
	}
	zassert_ok(s2_x25519_public(priv_a, pub_a));
	zassert_ok(s2_x25519_shared(priv_a, pub_b, shared));
	zassert_ok(s2_temp_keys(shared, pub_a, pub_b, &cs.keys[ZWAVE_SEC_TEMP]));
	memcpy(&pkr[3], pub_a, S2_X25519_LEN);
	send_from(&ctl, dut, pkr, sizeof(pkr));
}

/** Bootstrap up to the KEX Set (Echo) with @p granted. */
static inline void s2_temp_channel(uint8_t granted)
{
	uint8_t pub_b[S2_X25519_LEN];

	s2_grant(granted, pub_b);
	s2_public_key(pub_b);
	/* The node needs a nonce for the temporary key, then echoes KEX Set. */
	zassert_not_null(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2), "no Nonce Get");
	cs_nonce_report();
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x06, 0x01, 0x02, 0x01, granted);
}

/** Send the network key of @p sec, up to the node's Network Key Verify. */
static inline void s2_send_key(uint8_t sec)
{
	uint8_t nkr[3 + S2_KEY_LEN] = {0x9F, 0x0A, BIT(sec - ZWAVE_SEC_S2_UNAUTH)};

	s2_net_key(sec, &nkr[3]);
	zassert_ok(s2_network_key_expand(&nkr[3], &cs.keys[sec]));
	cs_send(ZWAVE_SEC_TEMP, nkr, sizeof(nkr));
	/* Network Key Verify with the new key, after a nonce for it. */
	zassert_not_null(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2), "no Nonce Get");
	cs_nonce_report();
	CS_EXPECT(sec, 0x9F, 0x0B);
}

/** Bootstrap the node with @p granted, as the including controller (5046 Figure 4.19). */
static inline void s2_bootstrap_keys(uint8_t granted)
{
	s2_temp_channel(granted);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, requested); /* KEX Report (Echo) */
	/* The keys one by one, highest first. */
	for (uint8_t sec = ZWAVE_SEC_S2_ACCESS; sec >= ZWAVE_SEC_S2_UNAUTH; sec--) {
		uint8_t bit = BIT(sec - ZWAVE_SEC_S2_UNAUTH);

		if (!(granted & bit)) {
			continue;
		}
		CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, bit); /* Network Key Get */
		s2_send_key(sec);
		CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x02); /* Transfer End: key verified */
	}
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x01); /* Transfer End: key request complete */
}

#endif /* ZWAVE_TESTS_APP_HARNESS_H_ */
