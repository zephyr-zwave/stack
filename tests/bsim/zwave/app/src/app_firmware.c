/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of firmware updates.
 */

#include <string.h>
#include <bootutil/image.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include "zwave_test.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/zwave/app.h>
#include "harness.h"
#include "zwave_radio_remote.h"

#include "app_common.h"

/** Firmware Update Meta Data. */
#define FW_CC 0x7A

/** Data bytes per Update Report in the tests: a report fits one frame. */
#define FW_FRAGMENT 40

/** Bytes of firmware in the test image. */
#define FW_BODY 130

/** The repeat interval of Update Get, and a bit. */
#define FW_RETRY K_MSEC(10100)

/** The time after which a transfer is given up, and a retry interval. */
#define FW_GIVE_UP K_SECONDS(131)

/** The time to the reboot, and a bit. */
#define FW_REBOOT K_MSEC(1200)

/** WaitTime of a successful Status Report. */
#define FW_WAIT CONFIG_ZWAVE_APP_FIRMWARE_UPDATE_WAIT_TIME

/** The upload slot. */
#define FW_SLOT PARTITION_ID(slot1_partition)

/** The running slot. */
#define FW_RUN_SLOT PARTITION_ID(slot0_partition)

/** MCUboot writes its magic at the end of a slot. */
#define FW_MAGIC_LEN 16

/** An MCUboot image: header, firmware, protected TLVs, and the start of the others. */
static struct fw_image {
	struct image_header hdr;
	uint8_t body[FW_BODY];
	struct image_tlv_info prot;
	/** One the node has to skip. */
	struct image_tlv other;
	uint8_t other_data[3];
	struct image_tlv id;
	uint8_t id_data[ZWAVE_FW_TLV_LEN];
	struct image_tlv_info tlvs;
} __packed fw_img;

/** Reports that carry @ref fw_img. */
#define FW_REPORTS DIV_ROUND_UP(sizeof(fw_img), FW_FRAGMENT)

/** Reboots the node under test asked for. */
static int reboots;

static K_THREAD_STACK_DEFINE(workq_stack, 4096);

/** Instead of rebooting, end the work queue's thread. */
FUNC_NORETURN void __wrap_sys_reboot(int type)
{
	ARG_UNUSED(type);

	reboots++;
	k_thread_abort(k_current_get());
	CODE_UNREACHABLE;
}

/** Wait for the reboot, and start the work queue again. */
static void expect_reboot(void)
{
	reboots = 0;
	k_sleep(FW_REBOOT);
	TEST_ASSERT(reboots == 1, "no reboot");
	memset(&zwave_app_workq, 0, sizeof(zwave_app_workq));
	k_work_queue_start(&zwave_app_workq, workq_stack, K_THREAD_STACK_SIZEOF(workq_stack),
			   CONFIG_ZWAVE_APP_THREAD_PRIORITY, NULL);
}

/** Make a good image, and nothing in the upload slot. */
static void fw_img_init(void)
{
	const struct flash_area *fa;

	memset(&fw_img, 0, sizeof(fw_img));
	fw_img.hdr.ih_magic = IMAGE_MAGIC;
	fw_img.hdr.ih_hdr_size = sizeof(fw_img.hdr);
	fw_img.hdr.ih_img_size = FW_BODY;
	fw_img.hdr.ih_protect_tlv_size =
		offsetof(struct fw_image, tlvs) - offsetof(struct fw_image, prot);
	for (size_t i = 0; i < FW_BODY; i++) {
		fw_img.body[i] = i * 7;
	}
	fw_img.prot.it_magic = IMAGE_TLV_PROT_INFO_MAGIC;
	fw_img.prot.it_tlv_tot = fw_img.hdr.ih_protect_tlv_size;
	fw_img.other.it_type = IMAGE_TLV_SEC_CNT;
	fw_img.other.it_len = sizeof(fw_img.other_data);
	fw_img.id.it_type = ZWAVE_FW_TLV_ID;
	fw_img.id.it_len = sizeof(fw_img.id_data);
	sys_put_be16(info.manufacturer_id, &fw_img.id_data[0]);
	sys_put_be16(info.firmware_id, &fw_img.id_data[2]);
	fw_img.tlvs.it_magic = IMAGE_TLV_INFO_MAGIC;

	TEST_ASSERT(flash_area_open(FW_SLOT, &fa) == 0, "flash_area_open(FW_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_erase(fa, 0, fa->fa_size) == 0,
		    "flash_area_erase(fa, 0, fa->fa_size) is not 0");
	flash_area_close(fa);
}

/** Request Get of version @p len for @ref fw_img; expect this status. */
static void fw_request(uint8_t len, bool delayed, uint8_t status)
{
	uint16_t crc = crc16_itu_t(TS_FCS_INIT, (const uint8_t *)&fw_img, sizeof(fw_img));
	const uint8_t cmd[] = {FW_CC,      0x03, 0x12, 0x34,        0x56,    0x78, crc >> 8,
			       crc & 0xFF, 0,    0,    FW_FRAGMENT, delayed, 3};

	send_from(&ctl, DUT, cmd, len);
	EXPECT(&ctl, FW_CC, 0x04, status, 0x00);
}

/** Send report @p n of @ref fw_img, its checksum changed by @p crc_error. */
static void fw_report(uint16_t n, uint16_t crc_error)
{
	uint8_t f[4 + FW_FRAGMENT + 2] = {FW_CC, 0x06};
	size_t off = (n - 1) * FW_FRAGMENT;
	uint8_t len = MIN(FW_FRAGMENT, sizeof(fw_img) - off);
	bool last = off + len == sizeof(fw_img);

	sys_put_be16(n | (last ? BIT(15) : 0), &f[2]);
	memcpy(&f[4], (const uint8_t *)&fw_img + off, len);
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, 4 + len) ^ crc_error, &f[4 + len]);
	send_from(&ctl, DUT, f, 4 + len + 2);
}

/** Answer every Update Get; expect this status at the end. */
static void fw_transfer(uint8_t status)
{
	uint8_t wait = status == 0xFF ? FW_WAIT : 0;

	for (uint16_t n = 1; n <= FW_REPORTS; n++) {
		EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, n);
		fw_report(n, 0);
	}
	EXPECT(&ctl, FW_CC, 0x07, status, 0x00, wait);
}

/** The upload slot holds @ref fw_img. */
static void fw_check_stored(void)
{
	static uint8_t buf[sizeof(fw_img)];
	const struct flash_area *fa;

	TEST_ASSERT(flash_area_open(FW_SLOT, &fa) == 0, "flash_area_open(FW_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_read(fa, boot_get_image_start_offset(FW_SLOT), buf, sizeof(buf)) ==
			    0,
		    "flash_area_read(...) is not 0");
	TEST_ASSERT(memcmp(buf, &fw_img, sizeof(buf)) == 0, "buf differs from &fw_img");
	flash_area_close(fa);
}

/** Meta data (5046 clause 3.2.22), and nothing by broadcast. */
static void test_fw_meta_data(void)
{
	TEST_START("fw_meta_data");
	before();

	static const uint8_t get[] = {FW_CC, 0x01};

	CTL_SEND(FW_CC, 0x01);
	EXPECT(&ctl, FW_CC, 0x02, 0x12, 0x34, 0x56, 0x78, 0, 0, 0xFF, 0, 0, 81, 3, 0x03);
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, get, sizeof(get));
	EXPECT_NONE(&ctl, FW_CC);
	CTL_SEND(FW_CC, 0x0A, 0x12, 0x34, 0x56, 0x78, 0, 0, FW_FRAGMENT, 3);
	EXPECT(&ctl, FW_CC, 0x0B, 0x03, 0x00, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_meta_data");
}

/** A good image is stored and boots next; a corrupted and a lost report are requested again. */
static void test_fw_update(void)
{
	TEST_START("fw_update");
	before();

	fw_img_init();
	fw_request(13, false, 0xFF);
	EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, 0x01);
	fw_report(1, 1);
	EXPECT_NONE(&ctl, FW_CC);
	fw_report(2, 0);
	EXPECT_NONE(&ctl, FW_CC);
	ctl.log_len = 0;
	k_sleep(FW_RETRY);
	fw_transfer(0xFF);
	fw_check_stored();
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_TEST,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_TEST");
	expect_reboot();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_update");
}

/** Version 1 controllers send neither target nor fragment size, and know two error codes. */
static void test_fw_update_v1(void)
{
	TEST_START("fw_update_v1");
	before();

	fw_img_init();
	fw_img.hdr.ih_magic = 0;
	fw_request(8, false, 0xFF);
	fw_transfer(0x01);
	fw_img_init();
	fw_request(8, false, 0xFF);
	fw_transfer(0xFF);
	expect_reboot();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_update_v1");
}

/** Activation Set for @ref fw_img, its checksum changed by @p crc_error; expect @p status. */
static void fw_activate(uint16_t crc_error, uint8_t status)
{
	uint16_t crc = crc16_itu_t(TS_FCS_INIT, (const uint8_t *)&fw_img, sizeof(fw_img));

	crc ^= crc_error;
	CTL_SEND(FW_CC, 0x08, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF, 0, 3);
	EXPECT(&ctl, FW_CC, 0x09, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF, 0, status, 3);
}

/** Delayed activation: only the right Activation Set boots the image. */
static void test_fw_activation(void)
{
	TEST_START("fw_activation");
	before();

	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");

	fw_activate(1, 0x00);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");
	fw_activate(0, 0xFF);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_TEST,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_TEST");
	expect_reboot();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_activation");
}

/** Reboot, back in the network: the tests start it without storing that. */
static void fw_reboot(void)
{
	int err;
	reboot();
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
}

/** An image waits for its activation over a reboot, but only while it may be activated. */
static void test_fw_activation_after_reboot(void)
{
	int err;
	TEST_START("fw_activation_after_reboot");
	before();

	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	fw_reboot();
	fw_activate(1, 0x00);
	fw_activate(0, 0xFF);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_TEST,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_TEST");
	expect_reboot();
	/* Activated once, it is not offered again. */
	fw_reboot();
	fw_activate(0, 0x00);

	/* A new transfer overwrites it. */
	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	fw_request(13, true, 0xFF);
	fw_reboot();
	fw_activate(0, 0x00);

	/* Leaving the network forgets it. */
	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	fw_reboot();
	fw_activate(0, 0x00);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_activation_after_reboot");
}

/** Requests the node must reject. */
static void test_fw_request_rejected(void)
{
	TEST_START("fw_request_rejected");
	before();

	static const uint8_t busy[] = {FW_CC, 0x03, 0x12, 0x34,        0x56, 0x78, 0,
				       0,     0,    0,    FW_FRAGMENT, 0,    3};
	static const uint8_t erased[FW_MAGIC_LEN] = {[0 ... FW_MAGIC_LEN - 1] = 0xFF};
	uint8_t magic[FW_MAGIC_LEN];
	const struct flash_area *fa;

	fw_img_init();
	CTL_SEND(FW_CC, 0x03, 0x12, 0x35, 0x56, 0x78, 0, 0, 0, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x00, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x79, 0, 0, 0, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x00, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 1, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x03, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, 82, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x02, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, FW_FRAGMENT, 0, 4);
	EXPECT(&ctl, FW_CC, 0x04, 0x04, 0x00);
	EXPECT_NONE(&ctl, FW_CC, 0x05);

	/* Another node may not disturb a transfer. */
	fw_request(13, false, 0xFF);
	send_from(&other, DUT, busy, sizeof(busy));
	EXPECT(&other, FW_CC, 0x04, 0x05, 0x00);
	fw_transfer(0xFF);
	expect_reboot();

	/* While the running image is unconfirmed, the upload slot holds the one to revert to. */
	TEST_ASSERT(flash_area_open(FW_SLOT, &fa) == 0, "flash_area_open(FW_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_read(fa, fa->fa_size - FW_MAGIC_LEN, magic, FW_MAGIC_LEN) == 0,
		    "flash_area_read(...) is not 0");
	TEST_ASSERT(memcmp(magic, erased, FW_MAGIC_LEN) != 0, "magic differs from erased");
	flash_area_close(fa);
	TEST_ASSERT(flash_area_open(FW_RUN_SLOT, &fa) == 0,
		    "flash_area_open(FW_RUN_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_write(fa, fa->fa_size - FW_MAGIC_LEN, magic, FW_MAGIC_LEN) == 0,
		    "flash_area_write(...) is not 0");
	fw_request(13, false, 0x03);
	TEST_ASSERT(boot_write_img_confirmed() == 0, "boot_write_img_confirmed() is not 0");
	fw_request(13, false, 0xFF);
	TEST_ASSERT(flash_area_erase(fa, 0, fa->fa_size) == 0,
		    "flash_area_erase(fa, 0, fa->fa_size) is not 0");
	flash_area_close(fa);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_request_rejected");
}

/** Images the node must not boot. */
static void test_fw_bad_image(void)
{
	TEST_START("fw_bad_image");
	before();

	/* The controller aborts by corrupting the last report's data. */
	fw_img_init();
	fw_request(13, false, 0xFF);
	fw_img.tlvs.it_magic = 0;
	fw_transfer(0x00);

	fw_img_init();
	fw_img.hdr.ih_magic = 0;
	fw_request(13, false, 0xFF);
	fw_transfer(0x06);

	fw_img_init();
	fw_img.hdr.ih_img_size = UINT32_MAX;
	fw_request(13, false, 0xFF);
	fw_transfer(0x05);

	fw_img_init();
	fw_img.other.it_len = UINT16_MAX;
	fw_request(13, false, 0xFF);
	fw_transfer(0x05);

	fw_img_init();
	fw_img.id_data[1] ^= 1;
	fw_request(13, false, 0xFF);
	fw_transfer(0x02);

	fw_img_init();
	fw_img.id_data[3] ^= 1;
	fw_request(13, false, 0xFF);
	fw_transfer(0x03);

	reboots = 0;
	k_sleep(FW_REBOOT);
	TEST_ASSERT(reboots == 0, "reboots is %lld, not 0", (long long)(reboots));
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_bad_image");
}

/** A transfer that stops is given up, and leaving the network ends one. */
static void test_fw_timeout(void)
{
	int err;
	TEST_START("fw_timeout");
	before();

	fw_img_init();
	fw_request(13, false, 0xFF);
	fw_report(1, 0);
	EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, 0x02);
	ctl.log_len = 0;
	k_sleep(FW_GIVE_UP);
	EXPECT(&ctl, FW_CC, 0x07, 0x01, 0x00, 0x00);

	fw_request(13, false, 0xFF);
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	ctl.log_len = 0;
	k_sleep(FW_RETRY);
	EXPECT_NONE(&ctl, FW_CC);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_timeout");
}

static const struct bst_test_instance app_firmware_tests[] = {
	{.test_id = "fw_meta_data", .test_main_f = test_fw_meta_data},
	{.test_id = "fw_update", .test_main_f = test_fw_update},
	{.test_id = "fw_update_v1", .test_main_f = test_fw_update_v1},
	{.test_id = "fw_activation", .test_main_f = test_fw_activation},
	{.test_id = "fw_activation_after_reboot", .test_main_f = test_fw_activation_after_reboot},
	{.test_id = "fw_request_rejected", .test_main_f = test_fw_request_rejected},
	{.test_id = "fw_bad_image", .test_main_f = test_fw_bad_image},
	{.test_id = "fw_timeout", .test_main_f = test_fw_timeout},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_app_firmware_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, app_firmware_tests);
}
