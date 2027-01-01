/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Firmware Update Meta Data Command Class, version 8 (5046 clause 3.2.22), storing the
 *	  image in MCUboot's upload slot.
 *
 * The node pulls the image one report at a time. Received reports are checked and written to
 * flash in the network layer's thread; everything the node sends on its own, its timers and the
 * reboot run on the application work queue.
 *
 * MCUboot checks the image's signature only when it swaps the images: an image with a bad
 * signature is reported as stored, and the running firmware stays.
 *
 * Activation may be delayed for any time: that an image waits for it is kept in settings.
 */

#include <string.h>
#include <bootutil/image.h>
#include <zephyr/dfu/flash_img.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/util.h>

#include "app_internal.h"

LOG_MODULE_DECLARE(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** Commands (5046 clause 3.2.22). */
enum fw_cmd {
	FW_MD_GET = 0x01,
	FW_MD_REPORT = 0x02,
	FW_REQUEST_GET = 0x03,
	FW_REQUEST_REPORT = 0x04,
	FW_UPDATE_GET = 0x05,
	FW_UPDATE_REPORT = 0x06,
	FW_STATUS_REPORT = 0x07,
	FW_ACTIVATION_SET = 0x08,
	FW_ACTIVATION_STATUS_REPORT = 0x09,
	FW_PREPARE_GET = 0x0A,
	FW_PREPARE_REPORT = 0x0B,
};

/** Status of a Request Report, and of a Prepare Report. */
enum fw_request_status {
	REQUEST_INVALID = 0x00,
	REQUEST_FRAGMENT_SIZE = 0x02,
	REQUEST_NOT_UPGRADABLE = 0x03,
	REQUEST_HW_VERSION = 0x04,
	REQUEST_BUSY = 0x05,
	REQUEST_OK = 0xFF,
};

/** Status of a Status Report. */
enum fw_status {
	STATUS_CHECKSUM = 0x00,
	STATUS_NOT_RECEIVED = 0x01,
	/** From here on, only for controllers of version 4 or newer. */
	STATUS_MANUFACTURER_ID = 0x02,
	STATUS_FIRMWARE_ID = 0x03,
	STATUS_HEADER_INFO = 0x05,
	STATUS_HEADER_FORMAT = 0x06,
	STATUS_NO_MEMORY = 0x07,
	STATUS_WAIT_ACTIVATION = 0xFD,
	STATUS_OK = 0xFF,
};

/** Status of an Activation Status Report. */
enum fw_activation_status {
	ACTIVATION_INVALID = 0x00,
	ACTIVATION_ERROR = 0x01,
	ACTIVATION_OK = 0xFF,
};

/** Firmware Upgradable: yes. */
#define UPGRADABLE          0xFF
/** Meta Data Report: every command class works during the transfer. */
#define MD_FLAG_CC          BIT(0)
/** Meta Data Report: delayed activation supported. */
#define MD_FLAG_ACTIVATION  BIT(1)
/** Request Get: activate later, on an Activation Set. */
#define REQ_FLAG_ACTIVATION BIT(0)
/** Length of a Request Get of a version 1 or 2 controller. */
#define REQ_LEN_V1          8
/** Version 3 adds Firmware Target and Fragment Size. */
#define REQ_LEN_V3          11
/** Version 4 adds the flags. */
#define REQ_LEN_V4          12
/** Version 5 adds the Hardware Version. */
#define REQ_LEN_V5          13
/** Length of an Activation Set of version 4; version 5 adds the Hardware Version. */
#define ACTIVATION_LEN_V4   9
/** Update Report and Update Get: Last flag of the 16-bit Report Number field. */
#define REPORT_LAST         BIT(15)
/** Update Report: Command Class, Command and Report Number. */
#define REPORT_HDR_LEN      4
/** Update Report: Checksum. */
#define REPORT_CRC_LEN      2
/** Checksums: CRC-16-CCITT initial value. */
#define CRC_INIT            0x1D0F
/** S2 encapsulation: header, SPAN extension and authentication tag (5046 clause 4.2.6). */
#define S2_OVERHEAD         (4 + 18 + 8)
/** Largest fragment that fits a datagram with S2 encapsulation. */
#define FRAGMENT_MAX        (ZWAVE_DATAGRAM_MAX - S2_OVERHEAD - REPORT_HDR_LEN - REPORT_CRC_LEN)
/** Largest fragment that fits a command in two S0 frames. */
#define FRAGMENT_MAX_S0     (ZWAVE_S0_CMD_MAX - REPORT_HDR_LEN - REPORT_CRC_LEN)
/** Repeat an unanswered Update Get (5046 clause 3.2.22.8). */
#define GET_INTERVAL        K_SECONDS(10)
/** Give up this long after the last good report, in ms (5046 clause 3.2.22.8). */
#define TRANSFER_TIMEOUT_MS (2 * SEC_PER_MIN * MSEC_PER_SEC)
/** Lets the last command reach the controller before the reboot. */
#define REBOOT_DELAY        K_SECONDS(1)

/** Where the update is. */
enum fw_state {
	FW_IDLE,
	/** Requesting reports. */
	FW_RECEIVING,
	/** The Status Report is to be sent. */
	FW_FINISHED,
	/** Stored; an Activation Set starts it. */
	FW_WAIT_ACTIVATION,
	/** About to reboot into the new image. */
	FW_REBOOT,
};

/** Guards @ref fw. */
static K_MUTEX_DEFINE(fw_lock);

/** The update. */
static struct {
	enum fw_state state;
	/** Who asked for it, and with which Security Class. */
	struct zwave_cc_ctx ctx;
	/** The controller knows the Status Report codes of version 4. */
	bool v4;
	/** Activate on an Activation Set only. */
	bool delayed;
	/** Checksum the image must have. */
	uint16_t checksum;
	/** Checksum of what was received. */
	uint16_t crc;
	/** Report requested. */
	uint16_t report;
	/** Data length of report 1, which all but the last share. */
	uint8_t fragment;
	/** The last report that came was corrupted. */
	bool corrupted;
	/** Bytes received. */
	uint32_t len;
	/** Uptime at which the transfer is given up. */
	int64_t deadline;
	/** Status to report. */
	uint8_t status;
	struct flash_img_context flash;
} fw;

static void fw_run(struct k_work *work);

/**
 * Sends Update Gets and the Status Report, and reboots. Never cancelled: that would make a
 * schedule fail while it runs. In any other state it does nothing.
 */
static K_WORK_DELAYABLE_DEFINE(fw_work, fw_run);

static void schedule(k_timeout_t delay)
{
	k_work_reschedule_for_queue(&zwave_app_workq, &fw_work, delay);
}

/** End the transfer with a Status Report. Lock held. */
static void finish(uint8_t status)
{
	/* Older controllers do not know the newer codes (5046 clause 3.2.22.10). */
	if (!fw.v4 && status != STATUS_CHECKSUM && status != STATUS_OK) {
		status = STATUS_NOT_RECEIVED;
	}
	LOG_INF("firmware update: %u bytes, status 0x%02x", fw.len, status);
	fw.status = status;
	fw.state = FW_FINISHED;
	schedule(K_NO_WAIT);
}

static void send_status(const struct zwave_cc_ctx *ctx, uint8_t status)
{
	uint16_t wait = status == STATUS_OK ? CONFIG_ZWAVE_APP_FIRMWARE_UPDATE_WAIT_TIME : 0;
	uint8_t cmd[] = {ZWAVE_CC_FIRMWARE_UPDATE_MD, FW_STATUS_REPORT, status, 0, 0};

	sys_put_be16(wait, &cmd[3]);
	zwave_s2_flush();
	zwave_cc_reply(ctx, cmd, sizeof(cmd));
}

static void fw_run(struct k_work *work)
{
	/* One report at a time.
	 * shortcut: no bursts, request several reports if transfers are too slow.
	 */
	uint8_t get[] = {ZWAVE_CC_FIRMWARE_UPDATE_MD, FW_UPDATE_GET, 1, 0, 0};
	struct zwave_cc_ctx ctx;
	uint8_t status;

	ARG_UNUSED(work);

	k_mutex_lock(&fw_lock, K_FOREVER);
	ctx = fw.ctx;
	switch (fw.state) {
	case FW_RECEIVING:
		if (k_uptime_get() >= fw.deadline) {
			finish(fw.corrupted ? STATUS_CHECKSUM : STATUS_NOT_RECEIVED);
			break;
		}
		sys_put_be16(fw.report, &get[3]);
		/* Before sending: the answer may come, and reschedule, before the send returns. */
		schedule(GET_INTERVAL);
		k_mutex_unlock(&fw_lock);
		zwave_cc_reply(&ctx, get, sizeof(get));
		return;
	case FW_FINISHED:
		status = fw.status;
		if (status == STATUS_OK) {
			fw.state = FW_REBOOT;
			schedule(REBOOT_DELAY);
		} else {
			fw.state = FW_IDLE;
			if (status == STATUS_WAIT_ACTIVATION) {
				fw.state = FW_WAIT_ACTIVATION;
				zwave_store_fw(&fw.checksum);
			}
		}
		k_mutex_unlock(&fw_lock);
		send_status(&ctx, status);
		return;
	case FW_REBOOT:
		fw.state = FW_IDLE;
		k_mutex_unlock(&fw_lock);
		zwave_s2_flush();
		LOG_INF("rebooting into the new firmware");
		LOG_PANIC();
		sys_reboot(SYS_REBOOT_COLD);
		return;
	default:
		break;
	}
	k_mutex_unlock(&fw_lock);
}

/**
 * @brief Check that the stored image is an MCUboot image for this product: its protected TLV
 *	  @ref ZWAVE_FW_TLV_ID holds this Manufacturer ID and Firmware ID. Lock held.
 *
 * @return STATUS_OK, or why not.
 */
static enum fw_status check_image(void)
{
	const struct zwave_app_info *info = zwave_app_get_info();
	uint8_t slot = flash_img_get_upload_slot();
	off_t base = boot_get_image_start_offset(slot);
	enum fw_status status = STATUS_HEADER_FORMAT;
	const struct flash_area *fa;
	struct image_header hdr;
	struct image_tlv_info tlvs;
	uint8_t id[ZWAVE_FW_TLV_LEN];
	uint64_t off, end;

	if (flash_area_open(slot, &fa) != 0) {
		return STATUS_NOT_RECEIVED;
	}
	if (fw.len < sizeof(hdr) || flash_area_read(fa, base, &hdr, sizeof(hdr)) != 0 ||
	    hdr.ih_magic != IMAGE_MAGIC) {
		goto out;
	}
	status = STATUS_HEADER_INFO;
	off = (uint64_t)hdr.ih_hdr_size + hdr.ih_img_size;
	end = off + hdr.ih_protect_tlv_size;
	if (hdr.ih_protect_tlv_size < sizeof(tlvs) || end > fw.len ||
	    flash_area_read(fa, base + off, &tlvs, sizeof(tlvs)) != 0 ||
	    tlvs.it_magic != IMAGE_TLV_PROT_INFO_MAGIC) {
		goto out;
	}
	off += sizeof(tlvs);
	while (off + sizeof(struct image_tlv) <= end) {
		struct image_tlv tlv;

		if (flash_area_read(fa, base + off, &tlv, sizeof(tlv)) != 0) {
			goto out;
		}
		off += sizeof(tlv);
		if (tlv.it_type != ZWAVE_FW_TLV_ID) {
			off += tlv.it_len;
			continue;
		}
		if (tlv.it_len != sizeof(id) || off + sizeof(id) > end ||
		    flash_area_read(fa, base + off, id, sizeof(id)) != 0) {
			goto out;
		}
		if (sys_get_be16(&id[0]) != info->manufacturer_id) {
			status = STATUS_MANUFACTURER_ID;
		} else if (sys_get_be16(&id[2]) != info->firmware_id) {
			status = STATUS_FIRMWARE_ID;
		} else {
			status = STATUS_OK;
		}
		goto out;
	}
out:
	flash_area_close(fa);

	return status;
}

/** Mark the stored image for a test boot: MCUboot reverts it unless the image confirms itself. */
static int activate(void)
{
	int ret = boot_request_upgrade(BOOT_UPGRADE_TEST);

	if (ret != 0) {
		LOG_ERR("upgrade request failed: %d", ret);
	}

	return ret;
}

/** The whole image was received: verify it, then activate it unless that is to wait. Lock held. */
static void complete(void)
{
	enum fw_status status;

	if (fw.crc != fw.checksum) {
		finish(STATUS_CHECKSUM);
		return;
	}
	status = check_image();
	if (status == STATUS_OK) {
		if (fw.delayed) {
			status = STATUS_WAIT_ACTIVATION;
		} else if (activate() != 0) {
			status = STATUS_NOT_RECEIVED;
		}
	}
	finish(status);
}

/** Update Report: store the fragment if it is the one requested. */
static enum zwave_cc_status update_report(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					  uint8_t len)
{
	enum zwave_cc_status ret = ZWAVE_CC_FAIL;
	uint16_t number;
	uint8_t n;
	bool last;
	int err;

	if (len < REPORT_HDR_LEN + REPORT_CRC_LEN) {
		return ZWAVE_CC_FAIL;
	}
	n = len - REPORT_HDR_LEN - REPORT_CRC_LEN;
	number = sys_get_be16(&data[2]);
	last = (number & REPORT_LAST) != 0;
	number &= ~REPORT_LAST;

	k_mutex_lock(&fw_lock, K_FOREVER);
	if (fw.state != FW_RECEIVING || ctx->src != fw.ctx.src || ctx->sec != fw.ctx.sec) {
		goto out;
	}
	/* Anything unusable is dropped; the timer requests the report again. */
	if (crc16_itu_t(CRC_INIT, data, len - REPORT_CRC_LEN) !=
	    sys_get_be16(&data[len - REPORT_CRC_LEN])) {
		fw.corrupted = true;
		goto out;
	}
	if (number != fw.report) {
		goto out;
	}
	if (number == 1) {
		fw.fragment = n;
	}
	if (n > fw.fragment || (!last && (n == 0 || n != fw.fragment))) {
		goto out;
	}

	ret = ZWAVE_CC_SUCCESS;
	err = flash_img_buffered_write(&fw.flash, &data[REPORT_HDR_LEN], n, last);
	if (err != 0) {
		LOG_ERR("firmware write failed: %d", err);
		finish(err == -ENOMEM ? STATUS_NO_MEMORY : STATUS_NOT_RECEIVED);
		goto out;
	}
	fw.crc = crc16_itu_t(fw.crc, &data[REPORT_HDR_LEN], n);
	fw.len += n;
	fw.corrupted = false;
	fw.deadline = k_uptime_get() + TRANSFER_TIMEOUT_MS;
	if (last) {
		complete();
	} else if (++fw.report & REPORT_LAST) {
		/* Out of Report Numbers. */
		finish(STATUS_NO_MEMORY);
	} else {
		schedule(K_NO_WAIT);
	}
out:
	k_mutex_unlock(&fw_lock);

	return ret;
}

/** Largest fragment the node takes, for the encapsulation of its highest Security Class. */
static uint16_t fragment_max(void)
{
	return zwave_highest_sec() == ZWAVE_SEC_S0 ? FRAGMENT_MAX_S0 : FRAGMENT_MAX;
}

/** Whether a Request Get may start an update. Lock held. */
static enum fw_request_status check_request(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					    uint8_t len)
{
	const struct zwave_app_info *info = zwave_app_get_info();
	bool v5 = len >= REQ_LEN_V5;

	if (sys_get_be16(&data[2]) != info->manufacturer_id) {
		return REQUEST_INVALID;
	}
	if (len >= REQ_LEN_V3 && data[8] != 0) {
		return REQUEST_NOT_UPGRADABLE;
	}
	if (sys_get_be16(&data[4]) != info->firmware_id) {
		return REQUEST_INVALID;
	}
	if (len >= REQ_LEN_V3 && !IN_RANGE(sys_get_be16(&data[9]), 1, fragment_max())) {
		return REQUEST_FRAGMENT_SIZE;
	}
	if (v5 && data[12] != info->hw_version) {
		return REQUEST_HW_VERSION;
	}
	if (fw.state == FW_FINISHED || fw.state == FW_REBOOT ||
	    (fw.state == FW_RECEIVING && fw.ctx.src != ctx->src)) {
		return v5 ? REQUEST_BUSY : REQUEST_INVALID;
	}
	if (!boot_is_img_confirmed()) {
		/* The upload slot holds the image MCUboot would revert to. */
		return len >= REQ_LEN_V3 ? REQUEST_NOT_UPGRADABLE : REQUEST_INVALID;
	}

	return REQUEST_OK;
}

/** Request Get: start an update; from the same controller, start it over. */
static enum zwave_cc_status request_get(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					uint8_t len)
{
	/* The last byte is zero: neither non-secure transfer nor resume. */
	uint8_t report[] = {ZWAVE_CC_FIRMWARE_UPDATE_MD, FW_REQUEST_REPORT, 0, 0};
	int ret;

	if (len < REQ_LEN_V1) {
		return ZWAVE_CC_FAIL;
	}
	k_mutex_lock(&fw_lock, K_FOREVER);
	report[2] = check_request(ctx, data, len);
	if (report[2] == REQUEST_OK) {
		memset(&fw, 0, sizeof(fw));
		/* The transfer overwrites an image that waits. */
		zwave_store_fw(NULL);
		ret = flash_img_init(&fw.flash);
		if (ret != 0) {
			LOG_ERR("upload slot not usable: %d", ret);
			report[2] = len >= REQ_LEN_V3 ? REQUEST_NOT_UPGRADABLE : REQUEST_INVALID;
		}
	}
	if (report[2] == REQUEST_OK) {
		fw.ctx = *ctx;
		fw.v4 = len >= REQ_LEN_V4;
		fw.delayed = fw.v4 && (data[11] & REQ_FLAG_ACTIVATION) != 0;
		fw.checksum = sys_get_be16(&data[6]);
		fw.crc = CRC_INIT;
		fw.report = 1;
		fw.deadline = k_uptime_get() + TRANSFER_TIMEOUT_MS;
		fw.state = FW_RECEIVING;
	}
	k_mutex_unlock(&fw_lock);

	zwave_cc_reply(ctx, report, sizeof(report));
	if (report[2] != REQUEST_OK) {
		return ZWAVE_CC_FAIL;
	}
	LOG_INF("firmware update from node %u", ctx->src);
	schedule(K_NO_WAIT);

	return ZWAVE_CC_SUCCESS;
}

/** Activation Set: boot the stored image if it is the one meant. */
static enum zwave_cc_status activation_set(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					   uint8_t len)
{
	const struct zwave_app_info *info = zwave_app_get_info();
	uint8_t report[] = {ZWAVE_CC_FIRMWARE_UPDATE_MD,
			    FW_ACTIVATION_STATUS_REPORT,
			    0,
			    0,
			    0,
			    0,
			    0,
			    0,
			    0,
			    ACTIVATION_INVALID,
			    info->hw_version};

	if (len < ACTIVATION_LEN_V4) {
		return ZWAVE_CC_FAIL;
	}
	/* Manufacturer ID, Firmware ID, Checksum and Firmware Target are echoed. */
	memcpy(&report[2], &data[2], ACTIVATION_LEN_V4 - 2);

	k_mutex_lock(&fw_lock, K_FOREVER);
	if (fw.state == FW_WAIT_ACTIVATION && sys_get_be16(&data[2]) == info->manufacturer_id &&
	    sys_get_be16(&data[4]) == info->firmware_id && sys_get_be16(&data[6]) == fw.checksum &&
	    data[8] == 0 && (len == ACTIVATION_LEN_V4 || data[9] == info->hw_version)) {
		/* Forgotten first: after the swap, the slot holds the firmware that runs now. */
		zwave_store_fw(NULL);
		if (activate() == 0) {
			report[9] = ACTIVATION_OK;
			fw.state = FW_REBOOT;
		} else {
			report[9] = ACTIVATION_ERROR;
			fw.state = FW_IDLE;
		}
	}
	k_mutex_unlock(&fw_lock);

	zwave_cc_reply(ctx, report, sizeof(report));
	if (report[9] != ACTIVATION_OK) {
		return ZWAVE_CC_FAIL;
	}
	schedule(REBOOT_DELAY);

	return ZWAVE_CC_SUCCESS;
}

static void md_report(const struct zwave_cc_ctx *ctx)
{
	const struct zwave_app_info *info = zwave_app_get_info();
	/* Firmware 0 Checksum 0: not given. No additional Firmware Targets. */
	uint8_t report[] = {ZWAVE_CC_FIRMWARE_UPDATE_MD,
			    FW_MD_REPORT,
			    0,
			    0,
			    0,
			    0,
			    0,
			    0,
			    UPGRADABLE,
			    0,
			    0,
			    0,
			    info->hw_version,
			    MD_FLAG_CC | MD_FLAG_ACTIVATION};

	sys_put_be16(info->manufacturer_id, &report[2]);
	sys_put_be16(info->firmware_id, &report[4]);
	sys_put_be16(fragment_max(), &report[10]);
	zwave_cc_reply(ctx, report, sizeof(report));
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	/* None of the commands may come by multicast. */
	if (ctx->group) {
		return ZWAVE_CC_FAIL;
	}
	switch (data[1]) {
	case FW_MD_GET:
		md_report(ctx);
		return ZWAVE_CC_SUCCESS;
	case FW_REQUEST_GET:
		return request_get(ctx, data, len);
	case FW_UPDATE_REPORT:
		return update_report(ctx, data, len);
	case FW_ACTIVATION_SET:
		return activation_set(ctx, data, len);
	case FW_PREPARE_GET: {
		/* The firmware cannot be read back; Checksum 0. */
		const uint8_t report[] = {ZWAVE_CC_FIRMWARE_UPDATE_MD, FW_PREPARE_REPORT,
					  REQUEST_NOT_UPGRADABLE, 0, 0};

		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

void zwave_fw_restore(uint16_t checksum)
{
	/* No lock: settings are loaded before the network starts. */
	if (fw.state == FW_IDLE) {
		fw.checksum = checksum;
		fw.state = FW_WAIT_ACTIVATION;
	}
}

/** Leaving the network ends an update, unless its image already boots next. */
static void reset(void)
{
	k_mutex_lock(&fw_lock, K_FOREVER);
	if (fw.state != FW_REBOOT) {
		fw.state = FW_IDLE;
	}
	k_mutex_unlock(&fw_lock);
}

ZWAVE_CC_DEFINE(zwave_cc_firmware_update, .cc = ZWAVE_CC_FIRMWARE_UPDATE_MD, .version = 8,
		.in_nif = true, .handle = handle, .reset = reset);
