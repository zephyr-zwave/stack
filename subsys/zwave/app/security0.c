/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Security 0 Command Class, version 1 (5046 clause 4.2.5), for a joining node; its
 *	  cryptography is after SDS10865.
 *
 * Every encrypted frame needs a nonce from its receiver first, so commands to send wait in a
 * queue, one at a time. The lock is the one of Security 2: the two bootstrappings exclude each
 * other.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/util.h>

#include "app_internal.h"
#include "s2_crypto.h"

LOG_MODULE_DECLARE(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** Security 0 commands (5046 clause 4.2.5). */
enum s0_cmd {
	S0_COMMANDS_SUPPORTED_GET = 0x02,
	S0_COMMANDS_SUPPORTED_REPORT = 0x03,
	S0_SCHEME_GET = 0x04,
	S0_SCHEME_REPORT = 0x05,
	S0_NETWORK_KEY_SET = 0x06,
	S0_NETWORK_KEY_VERIFY = 0x07,
	S0_NONCE_GET = 0x40,
	S0_NONCE_REPORT = 0x80,
	S0_MSG_ENCAP = 0x81,
	S0_MSG_ENCAP_NONCE_GET = 0xC1,
};

/** Length of a sender's or receiver's nonce. */
#define NONCE_LEN      8
/** Length of the Message Authentication Code. */
#define MAC_LEN        8
/** Command Class and Command. */
#define CMD_HDR_LEN    2
/** Message Encapsulation around the encrypted payload. */
#define ENCAP_OVERHEAD (CMD_HDR_LEN + NONCE_LEN + 1 + MAC_LEN)
/**
 * Most encrypted octets of a frame sent, the sequencing octet included. SDS10865 allows 29, but
 * then the frame needs Transport Service, which a peer with S0 only may not know.
 */
#define ENC_MAX        27
/** Most command octets of a frame sent. */
#define PART_MAX       (ENC_MAX - 1)
/** Sequencing octet: Sequence Counter. */
#define SEQ_COUNTER    GENMASK(3, 0)
/** Sequencing octet: the command takes two frames. */
#define SEQ_SEQUENCED  BIT(4)
/** Sequencing octet: this is the second one. */
#define SEQ_SECOND     BIT(5)
/** Plaintext octet that gives the authentication key (SDS10865). */
#define KEY_AUTH_FILL  0x55
/** Plaintext octet that gives the encryption key. */
#define KEY_ENC_FILL   0xAA
/** Authenticated header: Security Header, sender, receiver and payload length. */
#define AUTH_HDR_LEN   4
/** Nonces given out at a time. */
#define NONCES         8
/** How long a nonce given out is valid, in ms (5046 clause 4.2.5.2: 3 to 20 s). */
#define NONCE_VALID_MS (10 * MSEC_PER_SEC)
/** Wait for the Nonce Report this long. */
#define NONCE_WAIT     K_SECONDS(3)
/** Commands that may wait to be sent. */
#define TX_QUEUE_LEN   4
/** Longest step of S0 bootstrapping (5046 clause 4.2.5.1). */
#define BOOT_TIMEOUT   K_SECONDS(10)
/** Poll interval of zwave_s0_flush(). */
#define FLUSH_POLL_MS  10
/** Longest wait of zwave_s0_flush(). */
#define FLUSH_MAX_MS   (4 * MSEC_PER_SEC)

/** S0 bootstrapping. */
enum boot_state {
	BOOT_IDLE,
	/** Included: a Scheme Get may come. */
	BOOT_WAIT_SCHEME_GET,
	/** The temporary key is in use until the Network Key Set. */
	BOOT_WAIT_KEY_SET,
};

/** A nonce given out. */
struct nonce {
	uint8_t value[NONCE_LEN];
	/** Who got it, or 0 for a free entry. */
	uint8_t node;
	int64_t expires;
};

/** A command to send. */
struct tx {
	uint8_t data[ZWAVE_S0_CMD_MAX];
	uint8_t len;
	/** Octets sent in the first frame. */
	uint8_t sent;
	uint8_t dst;
};

/** What is kept across reboots. */
static struct zwave_s0_stored st;
static struct nonce nonces[NONCES];
static enum boot_state boot;

static struct tx queue[TX_QUEUE_LEN];
static uint8_t queue_len;
/** A Nonce Get for the first in the queue is out. */
static bool nonce_asked;
/** Sequence Counter of the last command that took two frames. */
static uint8_t tx_counter;

/**
 * First half of a command that takes two frames.
 *
 * shortcut: one sender at a time; more would only matter to a node with several controllers.
 */
static struct {
	uint8_t data[ZWAVE_DATAGRAM_MAX];
	uint8_t len;
	uint8_t src;
	uint8_t counter;
	int64_t expires;
} half;

BUILD_ASSERT(ZWAVE_S0_CMD_MAX == 2 * PART_MAX);

static void boot_timeout(struct k_work *work);
static void tx_timeout(struct k_work *work);

static K_WORK_DELAYABLE_DEFINE(boot_work, boot_timeout);
static K_WORK_DELAYABLE_DEFINE(tx_work, tx_timeout);

/** Whether a timer was started again while its handler waited for the lock. */
static bool rescheduled(const struct k_work_delayable *work)
{
	return (k_work_delayable_busy_get(work) & (K_WORK_DELAYED | K_WORK_QUEUED)) != 0;
}

/** The network key in use: the temporary one, all zero, while bootstrapping. */
static const uint8_t *network_key(void)
{
	static const uint8_t temp[S2_KEY_LEN];

	return boot == BOOT_WAIT_KEY_SET ? temp : st.key;
}

static bool have_key(void)
{
	return st.granted || boot == BOOT_WAIT_KEY_SET;
}

/** Derive the authentication or the encryption key. */
static int derive(uint8_t fill, uint8_t key[S2_KEY_LEN])
{
	uint8_t in[S2_KEY_LEN];

	memset(in, fill, sizeof(in));

	return s2_aes(network_key(), in, key);
}

/** AES-128 OFB: encrypts and decrypts in place. */
static int ofb(const uint8_t iv[S2_KEY_LEN], uint8_t *data, uint8_t len)
{
	uint8_t key[S2_KEY_LEN], stream[S2_KEY_LEN];
	int ret = derive(KEY_ENC_FILL, key);

	memcpy(stream, iv, sizeof(stream));
	for (uint8_t i = 0; i < len && ret == 0; i++) {
		if (i % S2_KEY_LEN == 0) {
			ret = s2_aes(key, stream, stream);
		}
		data[i] ^= stream[i % S2_KEY_LEN];
	}

	return ret;
}

/** CBC-MAC over the nonces, the header and the encrypted payload, zero padded. */
static int cbc_mac(const uint8_t iv[S2_KEY_LEN], const uint8_t hdr[AUTH_HDR_LEN],
		   const uint8_t *enc, uint8_t mac[S2_KEY_LEN])
{
	uint8_t enc_len = hdr[AUTH_HDR_LEN - 1];
	size_t len = AUTH_HDR_LEN + enc_len;
	uint8_t key[S2_KEY_LEN];
	int ret = derive(KEY_AUTH_FILL, key);

	if (ret == 0) {
		ret = s2_aes(key, iv, mac);
	}
	for (size_t i = 0; i < len && ret == 0; i++) {
		mac[i % S2_KEY_LEN] ^= i < AUTH_HDR_LEN ? hdr[i] : enc[i - AUTH_HDR_LEN];
		if (i % S2_KEY_LEN == S2_KEY_LEN - 1 || i == len - 1) {
			ret = s2_aes(key, mac, mac);
		}
	}

	return ret;
}

/* Nonces given out, lock held. */

static struct nonce *nonce_find(uint8_t id)
{
	for (size_t i = 0; i < NONCES; i++) {
		if (nonces[i].node != 0 && nonces[i].expires <= k_uptime_get()) {
			nonces[i].node = 0;
		}
		if (nonces[i].node != 0 && nonces[i].value[0] == id) {
			return &nonces[i];
		}
	}

	return NULL;
}

/** Nonce Report with a new nonce; none if all are given out. */
static void send_nonce_report(uint8_t node)
{
	uint8_t rsp[CMD_HDR_LEN + NONCE_LEN] = {ZWAVE_CC_SECURITY_0, S0_NONCE_REPORT};
	struct nonce *n = NULL;

	/* The first octet names the nonce, so it is unique. */
	do {
		sys_csrand_get(&rsp[CMD_HDR_LEN], NONCE_LEN);
	} while (nonce_find(rsp[CMD_HDR_LEN]) != NULL);

	for (size_t i = 0; i < NONCES && n == NULL; i++) {
		n = nonces[i].node == 0 ? &nonces[i] : NULL;
	}
	if (n == NULL) {
		LOG_WRN("no S0 nonce left for %u", node);
		return;
	}
	memcpy(n->value, &rsp[CMD_HDR_LEN], NONCE_LEN);
	n->node = node;
	n->expires = k_uptime_get() + NONCE_VALID_MS;
	if (zwave_ts_send(node, rsp, sizeof(rsp)) != 0) {
		n->node = 0;
	}
}

/* Sending, lock held. */

static void tx_pop(void)
{
	queue_len--;
	memmove(&queue[0], &queue[1], queue_len * sizeof(queue[0]));
	nonce_asked = false;
	k_work_cancel_delayable(&tx_work);
}

/** Ask for a nonce for the first command in the queue; drops those whose node is gone. */
static int tx_start(void)
{
	static const uint8_t get[] = {ZWAVE_CC_SECURITY_0, S0_NONCE_GET};
	int ret = 0;

	while (queue_len > 0 && !nonce_asked) {
		ret = zwave_ts_send(queue[0].dst, get, sizeof(get));
		if (ret == 0) {
			nonce_asked = true;
			k_work_reschedule_for_queue(&zwave_app_workq, &tx_work, NONCE_WAIT);
		} else {
			LOG_WRN("S0 Nonce Get to %u failed: %d", queue[0].dst, ret);
			tx_pop();
		}
	}

	return ret;
}

static void tx_timeout(struct k_work *work)
{
	ARG_UNUSED(work);

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	if (nonce_asked && !rescheduled(&tx_work)) {
		LOG_WRN("no S0 nonce from %u", queue[0].dst);
		tx_pop();
		(void)tx_start();
	}
	k_mutex_unlock(&zwave_s2_lock);
}

/** Send the first command in the queue, or its next part, with the nonce its node gave. */
static void tx_encap(const uint8_t nonce[NONCE_LEN])
{
	uint8_t f[ENCAP_OVERHEAD + ENC_MAX] = {ZWAVE_CC_SECURITY_0, S0_MSG_ENCAP};
	uint8_t iv[S2_KEY_LEN], mac[S2_KEY_LEN], hdr[AUTH_HDR_LEN];
	uint8_t *enc = &f[CMD_HDR_LEN + NONCE_LEN];
	struct tx *t = &queue[0];
	uint8_t part = MIN(t->len - t->sent, PART_MAX);
	bool more = t->sent + part < t->len;
	int ret;

	if (more) {
		/* Asks for the nonce of the second frame at the same time. */
		f[1] = S0_MSG_ENCAP_NONCE_GET;
		tx_counter++;
	}
	if (more || t->sent > 0) {
		enc[0] = FIELD_PREP(SEQ_COUNTER, tx_counter) | SEQ_SEQUENCED |
			 (more ? 0 : SEQ_SECOND);
	}
	memcpy(&enc[1], &t->data[t->sent], part);

	sys_csrand_get(iv, NONCE_LEN);
	memcpy(&iv[NONCE_LEN], nonce, NONCE_LEN);
	memcpy(&f[CMD_HDR_LEN], iv, NONCE_LEN);
	hdr[0] = f[1];
	hdr[1] = zwave_nwk_node_id(zwave_app_nwk());
	hdr[2] = t->dst;
	hdr[3] = 1 + part;
	ret = ofb(iv, enc, hdr[3]);
	if (ret == 0) {
		ret = cbc_mac(iv, hdr, enc, mac);
	}
	if (ret == 0) {
		enc[hdr[3]] = nonce[0];
		memcpy(&enc[hdr[3] + 1], mac, MAC_LEN);
		ret = zwave_ts_send(t->dst, f, ENCAP_OVERHEAD + hdr[3]);
	}
	if (ret != 0) {
		LOG_WRN("S0 frame to %u failed: %d", t->dst, ret);
	}
	if (ret == 0 && more) {
		t->sent += part;
		k_work_reschedule_for_queue(&zwave_app_workq, &tx_work, NONCE_WAIT);
		return;
	}
	tx_pop();
	(void)tx_start();
}

int zwave_s0_send(uint8_t dst, const uint8_t *data, uint8_t len)
{
	int ret;

	if (len > ZWAVE_S0_CMD_MAX || dst == ZWAVE_NODE_ID_BROADCAST) {
		return -EMSGSIZE;
	}

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	if (!have_key()) {
		ret = -EACCES;
	} else if (queue_len == TX_QUEUE_LEN) {
		ret = -EBUSY;
	} else {
		struct tx *t = &queue[queue_len++];

		memcpy(t->data, data, len);
		t->len = len;
		t->sent = 0;
		t->dst = dst;
		ret = tx_start();
	}
	k_mutex_unlock(&zwave_s2_lock);

	return ret;
}

void zwave_s0_flush(void)
{
	int64_t end = k_uptime_get() + FLUSH_MAX_MS;

	while (queue_len > 0 && k_uptime_get() < end) {
		k_sleep(K_MSEC(FLUSH_POLL_MS));
	}
}

/* Bootstrapping, lock held. */

static void boot_wait(enum boot_state state)
{
	boot = state;
	k_work_reschedule_for_queue(&zwave_app_workq, &boot_work, BOOT_TIMEOUT);
}

/** End bootstrapping, successful or not. */
static void boot_end(void)
{
	k_work_cancel_delayable(&boot_work);
	if (boot == BOOT_WAIT_KEY_SET) {
		zwave_nwk_keep_awake(zwave_app_nwk(), false);
	}
	boot = BOOT_IDLE;
}

static void boot_timeout(struct k_work *work)
{
	ARG_UNUSED(work);

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	if (!rescheduled(&boot_work)) {
		if (boot == BOOT_WAIT_KEY_SET) {
			LOG_WRN("S0 bootstrapping timed out");
		}
		boot_end();
	}
	k_mutex_unlock(&zwave_s2_lock);
}

void zwave_s0_included(void)
{
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	boot_wait(BOOT_WAIT_SCHEME_GET);
	k_mutex_unlock(&zwave_s2_lock);
}

void zwave_s0_block(void)
{
	boot_end();
}

/** Security Scheme Get: S0 bootstrapping starts, with the temporary key. */
static void scheme_get(uint8_t src)
{
	/* The only scheme is 0, which has no bit of its own (5046 clause 4.2.5.3.4). */
	static const uint8_t rsp[] = {ZWAVE_CC_SECURITY_0, S0_SCHEME_REPORT, 0};

	if (boot == BOOT_IDLE) {
		/* Not newly included, or too late (5046 clause 4.2.5.1). */
		return;
	}
	zwave_s2_cancel();
	boot_wait(BOOT_WAIT_KEY_SET);
	zwave_nwk_keep_awake(zwave_app_nwk(), true);
	(void)zwave_ts_send(src, rsp, sizeof(rsp));
}

/** Network Key Set, with the temporary key: keep the key and prove it. */
static void network_key_set(uint8_t src, const uint8_t *data, uint8_t len)
{
	static const uint8_t verify[] = {ZWAVE_CC_SECURITY_0, S0_NETWORK_KEY_VERIFY};

	if (len < CMD_HDR_LEN + S2_KEY_LEN) {
		return;
	}
	memcpy(st.key, &data[CMD_HDR_LEN], S2_KEY_LEN);
	st.granted = 1;
	boot_end();
	LOG_INF("S0 bootstrapping done");
	zwave_store_s2();
	zwave_app_security_changed();
	(void)zwave_s0_send(src, verify, sizeof(verify));
}

/** Commands Supported Report: nothing unless S0 is the highest class granted. */
static void commands_supported(const struct zwave_cc_ctx *ctx)
{
	/* No Reports to Follow. */
	uint8_t rsp[CMD_HDR_LEN + 1 + ZWAVE_NWK_MAX_NIF_CCS] = {ZWAVE_CC_SECURITY_0,
								S0_COMMANDS_SUPPORTED_REPORT};
	uint8_t n = CMD_HDR_LEN + 1;

	if (zwave_cc_supported_at(ZWAVE_SEC_S0)) {
		STRUCT_SECTION_FOREACH(zwave_cc, c) {
			if (c->in_nif && !c->insecure && n < sizeof(rsp)) {
				rsp[n++] = c->cc;
			}
		}
	}
	zwave_cc_reply(ctx, rsp, n);
}

/**
 * @brief Check and decrypt a Message Encapsulation. Lock held.
 *
 * @param src Its sender.
 * @param data The frame.
 * @param len Its length.
 * @param out The sequencing octet and the command.
 * @return Length of @p out, or 0 if it is not authentic.
 */
static uint8_t decrypt(uint8_t src, const uint8_t *data, uint8_t len, uint8_t *out)
{
	const uint8_t *enc = &data[CMD_HDR_LEN + NONCE_LEN];
	uint8_t enc_len = len - ENCAP_OVERHEAD;
	const uint8_t *mac = &enc[enc_len + 1];
	const uint8_t hdr[AUTH_HDR_LEN] = {data[1], src, zwave_nwk_node_id(zwave_app_nwk()),
					   enc_len};
	const struct nonce *n = nonce_find(enc[enc_len]);
	uint8_t iv[S2_KEY_LEN], own[S2_KEY_LEN];
	bool known = n != NULL && n->node == src;
	uint8_t diff = 0;

	if (known) {
		memcpy(iv, &data[CMD_HDR_LEN], NONCE_LEN);
		memcpy(&iv[NONCE_LEN], n->value, NONCE_LEN);
	}
	/* Whether authentic or not, the sender's nonces are used up (5046 clause 4.2.5.2). */
	for (size_t i = 0; i < NONCES; i++) {
		if (nonces[i].node == src) {
			nonces[i].node = 0;
		}
	}
	if (!known || cbc_mac(iv, hdr, enc, own) != 0) {
		return 0;
	}
	for (size_t i = 0; i < MAC_LEN; i++) {
		diff |= mac[i] ^ own[i];
	}
	memcpy(out, enc, enc_len);
	if (diff != 0 || ofb(iv, out, enc_len) != 0) {
		return 0;
	}

	return enc_len;
}

/**
 * @brief Handle a Message Encapsulation. Lock held, but not while the command runs.
 *
 * @param ctx Where it came from.
 * @param data The frame.
 * @param len Its length.
 */
static void decap(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	const struct zwave_cc_ctx inner = {.src = ctx->src, .sec = ZWAVE_SEC_S0};
	uint8_t buf[ZWAVE_DATAGRAM_MAX];
	const uint8_t *cmd = &buf[1];
	uint8_t n;

	if (!have_key() || len <= ENCAP_OVERHEAD || len > sizeof(buf)) {
		return;
	}
	n = decrypt(ctx->src, data, len, buf);
	if (n == 0) {
		LOG_WRN("S0 frame from %u not authentic", ctx->src);
		return;
	}
	n--;
	if (boot == BOOT_WAIT_KEY_SET) {
		boot_wait(BOOT_WAIT_KEY_SET);
	}
	if (data[1] == S0_MSG_ENCAP_NONCE_GET) {
		send_nonce_report(ctx->src);
	}

	if (buf[0] & SEQ_SEQUENCED) {
		uint8_t counter = FIELD_GET(SEQ_COUNTER, buf[0]);

		if (!(buf[0] & SEQ_SECOND)) {
			memcpy(half.data, cmd, n);
			half.len = n;
			half.src = ctx->src;
			half.counter = counter;
			half.expires = k_uptime_get() + NONCE_VALID_MS;
			return;
		}
		if (half.src != ctx->src || half.counter != counter ||
		    half.expires <= k_uptime_get() || half.len + n > sizeof(half.data)) {
			return;
		}
		memmove(&buf[half.len], cmd, n);
		memcpy(buf, half.data, half.len);
		n += half.len;
		half.src = 0;
		cmd = buf;
	}
	if (n < CMD_HDR_LEN) {
		return;
	}

	if (boot == BOOT_WAIT_KEY_SET) {
		/* The temporary key is no secret: it is good for the network key only. */
		if (cmd[0] == ZWAVE_CC_SECURITY_0 && cmd[1] == S0_NETWORK_KEY_SET) {
			network_key_set(ctx->src, cmd, n);
		}
		return;
	}
	k_mutex_unlock(&zwave_s2_lock);
	(void)zwave_cc_dispatch(&inner, cmd, n);
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	bool plain = ctx->sec == ZWAVE_SEC_NONE;

	if (ctx->group) {
		return ZWAVE_CC_NO_SUPPORT;
	}

	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	switch (data[1]) {
	case S0_SCHEME_GET:
		if (plain) {
			scheme_get(ctx->src);
		}
		break;
	case S0_NONCE_GET:
		if (plain && have_key()) {
			send_nonce_report(ctx->src);
		}
		break;
	case S0_NONCE_REPORT:
		if (plain && len >= CMD_HDR_LEN + NONCE_LEN && nonce_asked &&
		    queue[0].dst == ctx->src) {
			tx_encap(&data[CMD_HDR_LEN]);
		}
		break;
	case S0_MSG_ENCAP:
	case S0_MSG_ENCAP_NONCE_GET:
		if (plain) {
			decap(ctx, data, len);
		}
		break;
	case S0_COMMANDS_SUPPORTED_GET:
		if (ctx->sec == ZWAVE_SEC_S0) {
			commands_supported(ctx);
		}
		break;
	default:
		break;
	}
	k_mutex_unlock(&zwave_s2_lock);

	return ZWAVE_CC_SUCCESS;
}

bool zwave_s0_granted(void)
{
	return st.granted != 0;
}

struct zwave_s0_stored *zwave_s0_stored(void)
{
	return &st;
}

/** Forget the network key and all that goes with it. */
static void reset(void)
{
	k_mutex_lock(&zwave_s2_lock, K_FOREVER);
	boot_end();
	k_work_cancel_delayable(&tx_work);
	queue_len = 0;
	nonce_asked = false;
	memset(&st, 0, sizeof(st));
	memset(nonces, 0, sizeof(nonces));
	memset(&half, 0, sizeof(half));
	k_mutex_unlock(&zwave_s2_lock);
}

ZWAVE_CC_DEFINE(zwave_cc_security_0, .cc = ZWAVE_CC_SECURITY_0, .version = 1, .in_nif = true,
		.insecure = true, .handle = handle, .reset = reset);
