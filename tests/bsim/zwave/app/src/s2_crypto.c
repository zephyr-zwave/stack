/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Security 2 building blocks against published test vectors.
 */

#include "zwave_test.h"

#include "app_internal.h"
#include "s2_crypto.h"

static void setup(void)
{
	int err;
	err = s2_crypto_init();
	TEST_ASSERT(err == 0, "s2_crypto_init failed (err %d)", err);
}

/** FIPS-197 Appendix C.1. */
static void test_s2_crypto_aes(void)
{
	int err;
	TEST_START("s2_crypto_aes");
	setup();

	static const uint8_t key[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
				      0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f};
	static const uint8_t pt[] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
				     0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
	static const uint8_t ct[] = {0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30,
				     0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a};
	uint8_t out[16];

	err = s2_aes(key, pt, out);
	TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
	TEST_ASSERT(memcmp(out, ct, sizeof(ct)) == 0, "out differs from ct");

	ZWAVE_TEST_PASS_AND_EXIT("s2_crypto_aes");
}

/** RFC 4493 section 4, examples 1 and 2. */
static void test_s2_crypto_cmac(void)
{
	int err;
	TEST_START("s2_crypto_cmac");
	setup();

	static const uint8_t key[] = {0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
				      0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c};
	static const uint8_t msg[] = {0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
				      0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a};
	static const uint8_t mac0[] = {0xbb, 0x1d, 0x69, 0x29, 0xe9, 0x59, 0x37, 0x28,
				       0x7f, 0xa3, 0x7d, 0x12, 0x9b, 0x75, 0x67, 0x46};
	static const uint8_t mac16[] = {0x07, 0x0a, 0x16, 0xb4, 0x6b, 0x4d, 0x41, 0x44,
					0xf7, 0x9b, 0xdd, 0x9d, 0xd0, 0x4a, 0x28, 0x7c};
	uint8_t out[16];

	err = s2_cmac(key, msg, 0, out);
	TEST_ASSERT(err == 0, "s2_cmac failed (err %d)", err);
	TEST_ASSERT(memcmp(out, mac0, sizeof(mac0)) == 0, "out differs from mac0");
	err = s2_cmac(key, msg, sizeof(msg), out);
	TEST_ASSERT(err == 0, "s2_cmac failed (err %d)", err);
	TEST_ASSERT(memcmp(out, mac16, sizeof(mac16)) == 0, "out differs from mac16");

	ZWAVE_TEST_PASS_AND_EXIT("s2_crypto_cmac");
}

/** RFC 3610 packet vector #1: M = 8, L = 2, 13-byte nonce, as S2 uses. */
static void test_s2_crypto_ccm(void)
{
	int err;
	TEST_START("s2_crypto_ccm");
	setup();

	static const uint8_t key[] = {0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7,
				      0xc8, 0xc9, 0xca, 0xcb, 0xcc, 0xcd, 0xce, 0xcf};
	static const uint8_t nonce[] = {0x00, 0x00, 0x00, 0x03, 0x02, 0x01, 0x00,
					0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5};
	static const uint8_t aad[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
	static const uint8_t ct[] = {0x58, 0x8c, 0x97, 0x9a, 0x61, 0xc6, 0x63, 0xd2,
				     0xf0, 0x66, 0xd0, 0xc2, 0xc0, 0xf9, 0x89, 0x80,
				     0x6d, 0x5f, 0x6b, 0x61, 0xda, 0xc3, 0x84, 0x17,
				     0xe8, 0xd1, 0x2c, 0xfd, 0xf9, 0x26, 0xe0};
	uint8_t buf[sizeof(ct)];
	uint8_t pt[sizeof(ct) - 8];

	for (size_t i = 0; i < sizeof(pt); i++) {
		buf[i] = 0x08 + i;
	}
	memcpy(pt, buf, sizeof(pt));
	err = s2_ccm_encrypt(key, nonce, aad, sizeof(aad), buf, sizeof(pt));
	TEST_ASSERT(err == 0, "s2_ccm_encrypt failed (err %d)", err);
	TEST_ASSERT(memcmp(buf, ct, sizeof(ct)) == 0, "buf differs from ct");

	memset(buf, 0, sizeof(buf));
	err = s2_ccm_decrypt(key, nonce, aad, sizeof(aad), ct, sizeof(ct), buf);
	TEST_ASSERT(err == 0, "s2_ccm_decrypt failed (err %d)", err);
	TEST_ASSERT(memcmp(buf, pt, sizeof(pt)) == 0, "buf differs from pt");
	err = s2_ccm_decrypt(key, nonce, aad, sizeof(aad) - 1, ct, sizeof(ct), buf);
	TEST_ASSERT(err == -EBADMSG, "s2_ccm_decrypt returned %d, not -EBADMSG", err);

	ZWAVE_TEST_PASS_AND_EXIT("s2_crypto_ccm");
}

/** RFC 7748 section 6.1. */
static void test_s2_crypto_x25519(void)
{
	int err;
	TEST_START("s2_crypto_x25519");
	setup();

	static const uint8_t alice_priv[] = {0x77, 0x07, 0x6d, 0x0a, 0x73, 0x18, 0xa5, 0x7d,
					     0x3c, 0x16, 0xc1, 0x72, 0x51, 0xb2, 0x66, 0x45,
					     0xdf, 0x4c, 0x2f, 0x87, 0xeb, 0xc0, 0x99, 0x2a,
					     0xb1, 0x77, 0xfb, 0xa5, 0x1d, 0xb9, 0x2c, 0x2a};
	static const uint8_t alice_pub[] = {0x85, 0x20, 0xf0, 0x09, 0x89, 0x30, 0xa7, 0x54,
					    0x74, 0x8b, 0x7d, 0xdc, 0xb4, 0x3e, 0xf7, 0x5a,
					    0x0d, 0xbf, 0x3a, 0x0d, 0x26, 0x38, 0x1a, 0xf4,
					    0xeb, 0xa4, 0xa9, 0x8e, 0xaa, 0x9b, 0x4e, 0x6a};
	static const uint8_t bob_pub[] = {0xde, 0x9e, 0xdb, 0x7d, 0x7b, 0x7d, 0xc1, 0xb4,
					  0xd3, 0x5b, 0x61, 0xc2, 0xec, 0xe4, 0x35, 0x37,
					  0x3f, 0x83, 0x43, 0xc8, 0x5b, 0x78, 0x67, 0x4d,
					  0xad, 0xfc, 0x7e, 0x14, 0x6f, 0x88, 0x2b, 0x4f};
	static const uint8_t shared[] = {0x4a, 0x5d, 0x9d, 0x5b, 0xa4, 0xce, 0x2d, 0xe1,
					 0x72, 0x8e, 0x3b, 0xf4, 0x80, 0x35, 0x0f, 0x25,
					 0xe0, 0x7e, 0x21, 0xc9, 0x47, 0xd1, 0x9e, 0x33,
					 0x76, 0xf0, 0x9b, 0x3c, 0x1e, 0x16, 0x17, 0x42};
	uint8_t out[32];

	err = s2_x25519_public(alice_priv, out);
	TEST_ASSERT(err == 0, "s2_x25519_public failed (err %d)", err);
	TEST_ASSERT(memcmp(out, alice_pub, sizeof(out)) == 0, "out differs from alice_pub");
	err = s2_x25519_shared(alice_priv, bob_pub, out);
	TEST_ASSERT(err == 0, "s2_x25519_shared failed (err %d)", err);
	TEST_ASSERT(memcmp(out, shared, sizeof(out)) == 0, "out differs from shared");

	ZWAVE_TEST_PASS_AND_EXIT("s2_crypto_x25519");
}

/** Two DRBGs from the same seed agree, and successive outputs differ. */
static void test_s2_crypto_drbg(void)
{
	int err;
	TEST_START("s2_crypto_drbg");
	setup();

	uint8_t seed[32], pers[32], a[16], b[16], c[16];
	struct s2_drbg x, y;

	for (size_t i = 0; i < sizeof(seed); i++) {
		seed[i] = i;
		pers[i] = 0xA5;
	}
	err = s2_drbg_init(&x, seed, pers);
	TEST_ASSERT(err == 0, "s2_drbg_init failed (err %d)", err);
	err = s2_drbg_init(&y, seed, pers);
	TEST_ASSERT(err == 0, "s2_drbg_init failed (err %d)", err);
	err = s2_drbg_generate(&x, a);
	TEST_ASSERT(err == 0, "s2_drbg_generate failed (err %d)", err);
	err = s2_drbg_generate(&y, b);
	TEST_ASSERT(err == 0, "s2_drbg_generate failed (err %d)", err);
	TEST_ASSERT(memcmp(a, b, sizeof(a)) == 0, "a differs from b");
	err = s2_drbg_generate(&x, c);
	TEST_ASSERT(err == 0, "s2_drbg_generate failed (err %d)", err);
	TEST_ASSERT(memcmp(a, c, sizeof(a)) != 0, "a differs from c");

	ZWAVE_TEST_PASS_AND_EXIT("s2_crypto_drbg");
}

/**
 * The Acme Light Dimmer example of 5044 clause 3.3.1; with Long Range, the same with Supported
 * Protocols at its end.
 */
static void test_s2_crypto_qr_code(void)
{
	TEST_START("s2_crypto_qr_code");
	setup();

	static const uint8_t dsk[] = {0xC9, 0x45, 0x8A, 0x7F, 0xA1, 0xD0, 0x86, 0x8D,
				      0x7A, 0x5B, 0x82, 0x9B, 0x52, 0xE6, 0x7E, 0xA9};
	static const struct zwave_app_info acme = {
		.generic = 0x11,
		.specific = 0x01,
		.installer_icon = 0x0601,
		.manufacturer_id = 0xFFF0,
		.product_type_id = 0x0064,
		.product_id = 0x0003,
		.fw_version = 0x02,
		.fw_sub_version = 0x42,
	};
	static const char expected[] = "9001327820035152535455414243444531323334352122232425"
				       "00100435301537022065520001000000300578";
	static const char expected_lr[] = "9001233550035152535455414243444531323334352122232425"
					  "00100435301537022065520001000000300578080203";
	char qr[ZWAVE_QR_CODE_LEN + 1];

	TEST_ASSERT(zwave_qr_encode(dsk, 0x03, &acme, qr, sizeof(qr)) == ZWAVE_QR_CODE_LEN,
		    "zwave_qr_encode(dsk, 0x03, &acme, qr, sizeof(qr)) is not ZWAVE_QR_CODE_LEN");
	TEST_ASSERT(strcmp(qr, IS_ENABLED(CONFIG_ZWAVE_NWK_LR) ? expected_lr : expected) == 0,
		    "qr differs from IS_ENABLED(CONFIG_ZWAVE_NWK_LR) ? expected_lr : expected");

	ZWAVE_TEST_PASS_AND_EXIT("s2_crypto_qr_code");
}

static const struct bst_test_instance s2_crypto_tests[] = {
	{.test_id = "s2_crypto_aes", .test_main_f = test_s2_crypto_aes},
	{.test_id = "s2_crypto_cmac", .test_main_f = test_s2_crypto_cmac},
	{.test_id = "s2_crypto_ccm", .test_main_f = test_s2_crypto_ccm},
	{.test_id = "s2_crypto_x25519", .test_main_f = test_s2_crypto_x25519},
	{.test_id = "s2_crypto_drbg", .test_main_f = test_s2_crypto_drbg},
	{.test_id = "s2_crypto_qr_code", .test_main_f = test_s2_crypto_qr_code},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_s2_crypto_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, s2_crypto_tests);
}
