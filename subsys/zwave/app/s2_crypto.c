/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Security 2 building blocks (5046 clause 4.2.6.4) on the PSA Crypto API.
 *
 * PSA provides AES, CMAC, CCM and Curve25519. The CTR_DRBG is built here on AES: S2 uses it
 * without a derivation function, which the library's DRBG does not offer.
 */

#include <errno.h>
#include <string.h>
#include <psa/crypto.h>
#include <zephyr/sys/util.h>

#include "s2_crypto.h"

/** CCM with an 8-byte tag. */
#define CCM_ALG     PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, S2_TAG_LEN)
/** Curve25519 key size in bits. */
#define X25519_BITS 255
/** CKDF-TempExtract ConstantPRK byte. */
#define CONST_PRK   0x33
/** CKDF-TempExpand ConstantTE and CKDF-MEI-Expand ConstEntropyInput byte. */
#define CONST_TE    0x88
/** CKDF-NetworkKeyExpand ConstantNK byte. */
#define CONST_NK    0x55
/** CKDF-MEI-Extract ConstNonce byte. */
#define CONST_NONCE 0x26
/** Length of the repeated constant in the expand steps. */
#define CONST_LEN   15

int s2_crypto_init(void)
{
	return psa_crypto_init() == PSA_SUCCESS ? 0 : -EIO;
}

/** Import an AES-128 key for one algorithm. */
static int import_aes(const uint8_t key[S2_KEY_LEN], psa_algorithm_t alg, psa_key_usage_t usage,
		      psa_key_id_t *id)
{
	psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;

	psa_set_key_usage_flags(&attr, usage);
	psa_set_key_algorithm(&attr, alg);
	psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
	psa_set_key_bits(&attr, S2_KEY_LEN * BITS_PER_BYTE);

	return psa_import_key(&attr, key, S2_KEY_LEN, id) == PSA_SUCCESS ? 0 : -EIO;
}

int s2_aes(const uint8_t key[S2_KEY_LEN], const uint8_t in[S2_KEY_LEN], uint8_t out[S2_KEY_LEN])
{
	psa_key_id_t id;
	size_t n;
	psa_status_t st;

	if (import_aes(key, PSA_ALG_ECB_NO_PADDING, PSA_KEY_USAGE_ENCRYPT, &id) != 0) {
		return -EIO;
	}
	st = psa_cipher_encrypt(id, PSA_ALG_ECB_NO_PADDING, in, S2_KEY_LEN, out, S2_KEY_LEN, &n);
	psa_destroy_key(id);

	return st == PSA_SUCCESS ? 0 : -EIO;
}

int s2_cmac(const uint8_t key[S2_KEY_LEN], const uint8_t *msg, size_t len, uint8_t mac[S2_KEY_LEN])
{
	psa_key_id_t id;
	size_t n;
	psa_status_t st;

	if (import_aes(key, PSA_ALG_CMAC, PSA_KEY_USAGE_SIGN_MESSAGE, &id) != 0) {
		return -EIO;
	}
	st = psa_mac_compute(id, PSA_ALG_CMAC, msg, len, mac, S2_KEY_LEN, &n);
	psa_destroy_key(id);

	return st == PSA_SUCCESS ? 0 : -EIO;
}

int s2_ccm_encrypt(const uint8_t key[S2_KEY_LEN], const uint8_t nonce[S2_NONCE_LEN],
		   const uint8_t *aad, size_t aad_len, uint8_t *buf, size_t len)
{
	psa_key_id_t id;
	size_t n;
	psa_status_t st;

	if (import_aes(key, CCM_ALG, PSA_KEY_USAGE_ENCRYPT, &id) != 0) {
		return -EIO;
	}
	/* PSA allows the output to overlap the input exactly. */
	st = psa_aead_encrypt(id, CCM_ALG, nonce, S2_NONCE_LEN, aad, aad_len, buf, len, buf,
			      len + S2_TAG_LEN, &n);
	psa_destroy_key(id);

	return st == PSA_SUCCESS ? 0 : -EIO;
}

int s2_ccm_decrypt(const uint8_t key[S2_KEY_LEN], const uint8_t nonce[S2_NONCE_LEN],
		   const uint8_t *aad, size_t aad_len, const uint8_t *in, size_t len, uint8_t *out)
{
	psa_key_id_t id;
	size_t n;
	psa_status_t st;

	if (len < S2_TAG_LEN) {
		return -EBADMSG;
	}
	if (import_aes(key, CCM_ALG, PSA_KEY_USAGE_DECRYPT, &id) != 0) {
		return -EIO;
	}
	st = psa_aead_decrypt(id, CCM_ALG, nonce, S2_NONCE_LEN, aad, aad_len, in, len, out,
			      len - S2_TAG_LEN, &n);
	psa_destroy_key(id);

	if (st == PSA_ERROR_INVALID_SIGNATURE) {
		return -EBADMSG;
	}

	return st == PSA_SUCCESS ? 0 : -EIO;
}

/** V = (V + 1) mod 2^128, big endian. */
static void increment(uint8_t v[S2_KEY_LEN])
{
	for (int i = S2_KEY_LEN - 1; i >= 0 && ++v[i] == 0; i--) {
	}
}

/** CTR_DRBG_Update (SP 800-90A clause 10.2.1.2). */
static int drbg_update(struct s2_drbg *d, const uint8_t data[S2_SEED_LEN])
{
	uint8_t temp[S2_SEED_LEN];
	int ret = 0;

	for (size_t i = 0; i < S2_SEED_LEN && ret == 0; i += S2_KEY_LEN) {
		increment(d->v);
		ret = s2_aes(d->key, d->v, &temp[i]);
	}
	for (size_t i = 0; i < S2_SEED_LEN; i++) {
		temp[i] ^= data[i];
	}
	memcpy(d->key, temp, S2_KEY_LEN);
	memcpy(d->v, &temp[S2_KEY_LEN], S2_KEY_LEN);

	return ret;
}

int s2_drbg_init(struct s2_drbg *d, const uint8_t entropy[S2_SEED_LEN],
		 const uint8_t pers[S2_SEED_LEN])
{
	uint8_t seed[S2_SEED_LEN];

	for (size_t i = 0; i < S2_SEED_LEN; i++) {
		seed[i] = entropy[i] ^ pers[i];
	}
	memset(d, 0, sizeof(*d));

	return drbg_update(d, seed);
}

int s2_drbg_generate(struct s2_drbg *d, uint8_t out[S2_KEY_LEN])
{
	static const uint8_t zero[S2_SEED_LEN];
	int ret;

	increment(d->v);
	ret = s2_aes(d->key, d->v, out);
	if (ret != 0) {
		return ret;
	}

	return drbg_update(d, zero);
}

/**
 * @brief The CKDF expand steps: T(i) = CMAC(prk, T(i-1) | constant | i), T(0) empty.
 *
 * @param prk Key.
 * @param c Constant byte, repeated 15 times.
 * @param t0 T(0) if not empty, else NULL (CKDF-MEI-Expand uses a non-empty one).
 * @param out T(1) | T(2) | ...
 * @param n Number of blocks.
 */
static int expand(const uint8_t prk[S2_KEY_LEN], uint8_t c, const uint8_t *t0, uint8_t *out,
		  size_t n)
{
	uint8_t msg[S2_KEY_LEN + CONST_LEN + 1];
	const uint8_t *prev = t0;
	int ret = 0;

	for (size_t i = 0; i < n && ret == 0; i++) {
		size_t len = 0;

		if (prev != NULL) {
			memcpy(msg, prev, S2_KEY_LEN);
			len = S2_KEY_LEN;
		}
		memset(&msg[len], c, CONST_LEN);
		len += CONST_LEN;
		msg[len++] = i + 1;
		ret = s2_cmac(prk, msg, len, &out[i * S2_KEY_LEN]);
		prev = &out[i * S2_KEY_LEN];
	}

	return ret;
}

int s2_network_key_expand(const uint8_t pnk[S2_KEY_LEN], struct s2_keys *k)
{
	uint8_t t[4 * S2_KEY_LEN];
	int ret = expand(pnk, CONST_NK, NULL, t, ARRAY_SIZE(t) / S2_KEY_LEN);

	memcpy(k->ccm, t, S2_KEY_LEN);
	memcpy(k->pers, &t[S2_KEY_LEN], S2_SEED_LEN);
	memcpy(k->mpan, &t[3 * S2_KEY_LEN], S2_KEY_LEN);

	return ret;
}

int s2_temp_keys(const uint8_t shared[S2_X25519_LEN], const uint8_t pub_a[S2_X25519_LEN],
		 const uint8_t pub_b[S2_X25519_LEN], struct s2_keys *k)
{
	uint8_t const_prk[S2_KEY_LEN];
	uint8_t msg[3 * S2_X25519_LEN];
	uint8_t prk[S2_KEY_LEN];
	uint8_t t[3 * S2_KEY_LEN];
	int ret;

	memset(const_prk, CONST_PRK, sizeof(const_prk));
	memcpy(msg, shared, S2_X25519_LEN);
	memcpy(&msg[S2_X25519_LEN], pub_a, S2_X25519_LEN);
	memcpy(&msg[2 * S2_X25519_LEN], pub_b, S2_X25519_LEN);
	ret = s2_cmac(const_prk, msg, sizeof(msg), prk);
	if (ret == 0) {
		ret = expand(prk, CONST_TE, NULL, t, ARRAY_SIZE(t) / S2_KEY_LEN);
	}
	memcpy(k->ccm, t, S2_KEY_LEN);
	memcpy(k->pers, &t[S2_KEY_LEN], S2_SEED_LEN);
	memset(k->mpan, 0, S2_KEY_LEN);

	return ret;
}

int s2_mei(const uint8_t sender_ei[S2_EI_LEN], const uint8_t receiver_ei[S2_EI_LEN],
	   uint8_t mei[S2_SEED_LEN])
{
	uint8_t const_nonce[S2_KEY_LEN];
	uint8_t msg[2 * S2_EI_LEN];
	uint8_t prk[S2_KEY_LEN];
	uint8_t t0[S2_KEY_LEN];
	int ret;

	memset(const_nonce, CONST_NONCE, sizeof(const_nonce));
	memcpy(msg, sender_ei, S2_EI_LEN);
	memcpy(&msg[S2_EI_LEN], receiver_ei, S2_EI_LEN);
	ret = s2_cmac(const_nonce, msg, sizeof(msg), prk);
	if (ret != 0) {
		return ret;
	}
	/* T0 = ConstEntropyInput | 0x00. */
	memset(t0, CONST_TE, CONST_LEN);
	t0[CONST_LEN] = 0;

	return expand(prk, CONST_TE, t0, mei, S2_SEED_LEN / S2_KEY_LEN);
}

/** Import a Curve25519 private key. */
static int import_x25519(const uint8_t priv[S2_X25519_LEN], psa_key_id_t *id)
{
	psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;

	psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_DERIVE);
	psa_set_key_algorithm(&attr, PSA_ALG_ECDH);
	psa_set_key_type(&attr, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_MONTGOMERY));
	psa_set_key_bits(&attr, X25519_BITS);

	return psa_import_key(&attr, priv, S2_X25519_LEN, id) == PSA_SUCCESS ? 0 : -EIO;
}

int s2_x25519_public(const uint8_t priv[S2_X25519_LEN], uint8_t pub[S2_X25519_LEN])
{
	psa_key_id_t id;
	size_t n;
	psa_status_t st;

	if (import_x25519(priv, &id) != 0) {
		return -EIO;
	}
	st = psa_export_public_key(id, pub, S2_X25519_LEN, &n);
	psa_destroy_key(id);

	return st == PSA_SUCCESS && n == S2_X25519_LEN ? 0 : -EIO;
}

int s2_x25519_shared(const uint8_t priv[S2_X25519_LEN], const uint8_t peer[S2_X25519_LEN],
		     uint8_t shared[S2_X25519_LEN])
{
	psa_key_id_t id;
	size_t n;
	psa_status_t st;

	if (import_x25519(priv, &id) != 0) {
		return -EIO;
	}
	st = psa_raw_key_agreement(PSA_ALG_ECDH, id, peer, S2_X25519_LEN, shared, S2_X25519_LEN,
				   &n);
	psa_destroy_key(id);

	return st == PSA_SUCCESS && n == S2_X25519_LEN ? 0 : -EIO;
}
