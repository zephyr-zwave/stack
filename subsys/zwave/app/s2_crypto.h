/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Security 2 building blocks (5046 clause 4.2.6.4) on the PSA Crypto API: AES-128,
 *	  CMAC, CCM, the CTR_DRBG profile, the CKDF key derivations and Curve25519.
 */

#ifndef ZEPHYR_SUBSYS_ZWAVE_APP_S2_CRYPTO_H_
#define ZEPHYR_SUBSYS_ZWAVE_APP_S2_CRYPTO_H_

#include <stddef.h>
#include <stdint.h>

/** AES-128 key and block size. */
#define S2_KEY_LEN    16
/** CTR_DRBG seed length, also the Personalization String and MEI length. */
#define S2_SEED_LEN   32
/** Curve25519 key length. */
#define S2_X25519_LEN 32
/** CCM nonce: the 13 most significant bytes of a SPAN or MPAN (5046 clause 4.2.6.4.5). */
#define S2_NONCE_LEN  13
/** CCM authentication tag. */
#define S2_TAG_LEN    8
/** Entropy input of one side of a SPAN. */
#define S2_EI_LEN     16

/** Keys derived from a network key or from the ECDH shared secret. */
struct s2_keys {
	/** Combined encryption and authentication key. */
	uint8_t ccm[S2_KEY_LEN];
	/** CTR_DRBG Personalization String for SPANs. */
	uint8_t pers[S2_SEED_LEN];
	/** Key for MPANs; unused for the temporary keys. */
	uint8_t mpan[S2_KEY_LEN];
};

/** AES-128 CTR_DRBG state (NIST SP 800-90A, no derivation function). */
struct s2_drbg {
	uint8_t key[S2_KEY_LEN];
	uint8_t v[S2_KEY_LEN];
};

/** Initialize PSA Crypto. */
int s2_crypto_init(void);

/** AES-128 encryption of one block. */
int s2_aes(const uint8_t key[S2_KEY_LEN], const uint8_t in[S2_KEY_LEN], uint8_t out[S2_KEY_LEN]);

/** AES-128 CMAC. */
int s2_cmac(const uint8_t key[S2_KEY_LEN], const uint8_t *msg, size_t len, uint8_t mac[S2_KEY_LEN]);

/**
 * @brief AES-128 CCM encryption, M = 8 and L = 2 (5046 clause 4.2.6.4.5).
 *
 * @param key KeyCCM.
 * @param nonce The nonce.
 * @param aad Additional authenticated data.
 * @param aad_len Its length.
 * @param buf Plaintext of @p len bytes in, ciphertext and tag (@p len + 8 bytes) out.
 * @param len Plaintext length.
 * @return 0, or a negative errno.
 */
int s2_ccm_encrypt(const uint8_t key[S2_KEY_LEN], const uint8_t nonce[S2_NONCE_LEN],
		   const uint8_t *aad, size_t aad_len, uint8_t *buf, size_t len);

/**
 * @brief AES-128 CCM decryption and authentication.
 *
 * @param key KeyCCM.
 * @param nonce The nonce.
 * @param aad Additional authenticated data.
 * @param aad_len Its length.
 * @param in Ciphertext and tag.
 * @param len Their length, at least 8.
 * @param out Plaintext, @p len - 8 bytes.
 * @retval 0 Authentic.
 * @retval -EBADMSG Not authentic.
 */
int s2_ccm_decrypt(const uint8_t key[S2_KEY_LEN], const uint8_t nonce[S2_NONCE_LEN],
		   const uint8_t *aad, size_t aad_len, const uint8_t *in, size_t len, uint8_t *out);

/** Instantiate a CTR_DRBG (5046 clauses 4.2.6.4.8 and 4.2.6.4.16). */
int s2_drbg_init(struct s2_drbg *d, const uint8_t entropy[S2_SEED_LEN],
		 const uint8_t pers[S2_SEED_LEN]);

/** Generate 16 bytes, no additional input (NextNonce, 5046 clause 4.2.6.4.21). */
int s2_drbg_generate(struct s2_drbg *d, uint8_t out[S2_KEY_LEN]);

/** CKDF-NetworkKeyExpand (5046 clause 4.2.6.4.13). */
int s2_network_key_expand(const uint8_t pnk[S2_KEY_LEN], struct s2_keys *k);

/** CKDF-TempExtract and CKDF-TempExpand (5046 clauses 4.2.6.4.10 and 4.2.6.4.11). */
int s2_temp_keys(const uint8_t shared[S2_X25519_LEN], const uint8_t pub_a[S2_X25519_LEN],
		 const uint8_t pub_b[S2_X25519_LEN], struct s2_keys *k);

/** CKDF-MEI-Extract and CKDF-MEI-Expand (5046 clauses 4.2.6.4.18 and 4.2.6.4.19). */
int s2_mei(const uint8_t sender_ei[S2_EI_LEN], const uint8_t receiver_ei[S2_EI_LEN],
	   uint8_t mei[S2_SEED_LEN]);

/** Curve25519 public key of a private key. */
int s2_x25519_public(const uint8_t priv[S2_X25519_LEN], uint8_t pub[S2_X25519_LEN]);

/** Curve25519 shared secret. */
int s2_x25519_shared(const uint8_t priv[S2_X25519_LEN], const uint8_t peer[S2_X25519_LEN],
		     uint8_t shared[S2_X25519_LEN]);

#endif /* ZEPHYR_SUBSYS_ZWAVE_APP_S2_CRYPTO_H_ */
