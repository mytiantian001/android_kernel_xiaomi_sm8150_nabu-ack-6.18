/*
 * Copyright (C) 2010 - 2018 Novatek, Inc.
 * Copyright (C) 2021 XiaoMi, Inc.
 *
 * $Revision: 68983 $
 * $Date: 2020-09-23 15:07:14 +0800 (週三, 23 九月 2020) $
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */

#include <linux/firmware.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "nt36xxx.h"

#define NVT_INFO_OFFSET		0x30
#define NVT_INFO_SIZE		0x10

struct nvt_partition {
	u32 offset;
	u32 addr;
	u32 size;	/* Last byte index, not a byte count. Zero is reserved. */
	u32 crc;
};

struct nvt_image {
	const struct firmware *fw;
	struct nvt_partition *parts;
	unsigned int count;
	bool cascade;
};

static int nvt_parse_image(const struct firmware *fw, struct nvt_image *image)
{
	const u8 *data = fw->data;
	unsigned int i, info, overlays;
	u32 header, first;
	const u8 *version;

	if (fw->size < SZ_4K || fw->size > U32_MAX)
		return -EINVAL;
	version = data + fw->size - SZ_4K;
	if (version[0] + version[1] != 0xff)
		return -ENOEXEC;

	/* The first payload offset is also the total size of the headers. */
	header = get_unaligned_le32(data);
	image->cascade = data[0x20] & BIT(1);
	first = image->cascade ? header / 2 : header;
	if (header > fw->size || first < NVT_INFO_OFFSET ||
	    !IS_ALIGNED(first, NVT_INFO_SIZE) ||
	    (image->cascade && (header & 1 || first == NVT_INFO_OFFSET)))
		return -EINVAL;

	/* A cascade describes the second header in its final 16 bytes. */
	info = (first - NVT_INFO_OFFSET) / NVT_INFO_SIZE + image->cascade;
	overlays = data[0x28] & BIT(4) ? data[0x28] & 0xf : 0;
	if (info > U8_MAX)
		return -EINVAL;
	image->count = 2 + info + overlays;
	image->parts = kcalloc(image->count, sizeof(*image->parts), GFP_KERNEL);
	if (!image->parts)
		return -ENOMEM;

	for (i = 0; i < image->count; i++) {
		struct nvt_partition *part = &image->parts[i];
		const u8 *entry;

		if (i < 2) {
			/* ILM and DLM have a separate CRC and 17-bit length. */
			entry = data + i * 12;
			part->offset = get_unaligned_le32(entry);
			part->addr = get_unaligned_le32(entry + 4);
			part->size = get_unaligned_le32(entry + 8);
			part->crc = get_unaligned_le32(data + 0x18 + 4 * i);
			if (!part->size || part->size >= BIT(17) ||
			    part->offset < header)
				return -EINVAL;
		} else {
			if (i >= 2 + info) {
				const struct nvt_partition *dlm = &image->parts[1];

				if (overlays * NVT_INFO_SIZE > dlm->size + 1)
					return -EINVAL;
				entry = data + dlm->offset + (i - 2 - info) * NVT_INFO_SIZE;
			} else if (image->cascade && i == 1 + info) {
				entry = data + header - NVT_INFO_SIZE;
			} else {
				entry = data + NVT_INFO_OFFSET + (i - 2) * NVT_INFO_SIZE;
			}
			part->addr = get_unaligned_le32(entry);
			part->size = get_unaligned_le32(entry + 4);
			part->offset = get_unaligned_le32(entry + 8);
			part->crc = get_unaligned_le32(entry + 12);
			if (!part->size)
				continue;
		}

		/* Validate the inclusive ranges before any reset or SPI write. */
		if (part->offset >= fw->size || part->size >= fw->size - part->offset ||
		    part->addr >= BIT(23) || part->size >= BIT(23) - part->addr)
			return -EINVAL;
	}
	return 0;
}

static void nvt_free_image(void *data)
{
	struct nvt_image *image = data;

	release_firmware(image->fw);
	kfree(image->parts);
	kfree(image);
}

/*
 * Nabu has no flash or PM firmware cache. Keep the validated image across
 * panel resets so recovery never depends on storage resuming or userspace
 * handling a firmware request. Both Android and recovery ship this file.
 */
int nvt_load_image(struct nvt_ts_data *ts)
{
	struct device *dev = &ts->client->dev;
	struct nvt_image *image;
	int ret;

	lockdep_assert_held(&ts->lock);
	image = kzalloc(sizeof(*image), GFP_KERNEL);
	if (!image)
		return -ENOMEM;
	ret = request_firmware_direct(&image->fw, ts->fw_name, dev);
	if (!ret)
		ret = nvt_parse_image(image->fw, image);
	if (ret) {
		nvt_free_image(image);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, nvt_free_image, image);
	if (ret)
		return ret;
	ts->image = image;
	return 0;
}

static int nvt_write_addr(struct nvt_ts_data *ts, u32 addr, u8 value)
{
	int ret = nvt_set_page(ts, addr);

	if (ret)
		return ret;
	return nvt_write(ts, addr & 0x7f, &value, 1);
}

static int nvt_set_crc_bank(struct nvt_ts_data *ts, const struct nvt_partition *part,
			    u32 dest, u32 length, u32 crc)
{
	u8 buf[4];
	int ret;

	/* All three registers share a page on NT36523. */
	ret = nvt_set_page(ts, dest);
	if (ret)
		return ret;
	put_unaligned_le24(part->addr, buf);
	ret = nvt_write(ts, dest & 0x7f, buf, 3);
	if (ret)
		return ret;
	put_unaligned_le24(part->size, buf);
	ret = nvt_write(ts, length & 0x7f, buf, 3);
	if (ret)
		return ret;
	put_unaligned_le32(part->crc, buf);
	return nvt_write(ts, crc & 0x7f, buf, 4);
}

static int nvt_write_sram(struct nvt_ts_data *ts, const struct nvt_partition *part,
			  const u8 *data)
{
	u32 addr = part->addr;
	u32 left = part->size + 1;
	int ret;

	data += part->offset;
	while (left) {
		u32 len = min_t(u32, left, NVT_TRANSFER_LEN);

		ret = nvt_set_page(ts, addr);
		if (ret)
			return ret;
		ret = nvt_write(ts, addr & 0x7f, data, len);
		if (ret)
			return ret;
		addr += len;
		data += len;
		left -= len;
	}
	return 0;
}

static int nvt_wait_copy(struct nvt_ts_data *ts)
{
	u32 addr = ts->mmap->SPI_DMA_TX_INFO;
	int i, ret;
	u8 status;

	for (i = 0; i < 200; i++) {
		ret = nvt_set_page(ts, addr);
		if (ret)
			return ret;
		ret = nvt_read(ts, addr & 0x7f, &status, 1);
		if (ret || !status)
			return ret;
		usleep_range(1000, 1200);
	}
	NVT_ERR("Cascade copy timed out: %02x\n", status);
	return -ETIMEDOUT;
}

static int nvt_start_mcu(struct nvt_ts_data *ts)
{
	const struct nvt_ts_mem_map *map = ts->mmap;
	u8 value;
	int ret;

	ret = nvt_set_page(ts, map->BLD_CRC_EN_ADDR);
	if (ret)
		return ret;
	ret = nvt_read(ts, map->BLD_CRC_EN_ADDR & 0x7f, &value, 1);
	if (ret)
		return ret;
	value |= BIT(7);
	ret = nvt_write(ts, map->BLD_CRC_EN_ADDR & 0x7f, &value, 1);
	if (ret)
		return ret;

	ret = nvt_write_addr(ts, map->EVENT_BUF_ADDR | EVENT_MAP_RESET_COMPLETE, 0);
	if (ret)
		return ret;
	value = 0xae; /* Enable firmware CRC. */
	ret = nvt_write(ts, EVENT_MAP_HOST_CMD, &value, 1);
	if (ret)
		return ret;
	ret = nvt_write_addr(ts, map->BOOT_RDY_ADDR, 1);
	if (ret)
		return ret;
	usleep_range(5000, 5500);
	return 0;
}

static int nvt_wait_reset(struct nvt_ts_data *ts, u8 state)
{
	unsigned int retries = state == RESET_STATE_INIT ? 10 : 50;
	u8 status[5];
	int ret;

	ret = nvt_set_page(ts, ts->mmap->EVENT_BUF_ADDR);
	if (ret)
		return ret;
	for (;;) {
		ret = nvt_read(ts, EVENT_MAP_RESET_COMPLETE, status, sizeof(status));
		if (ret)
			return ret;
		if (status[0] >= state && status[0] <= RESET_STATE_MAX) {
			if (state == RESET_STATE_REK && ts->trace_recovery)
				NVT_LOG("Reset status after recovery: %5ph\n", status);
			return 0;
		}
		if (!retries--)
			break;
		usleep_range(10000, 10500);
	}
	NVT_ERR("Timeout waiting for %02x: %5ph\n", state, status);
	return -ETIMEDOUT;
}

static int nvt_get_fw_info(struct nvt_ts_data *ts)
{
	u8 info[38];
	int ret, i;

	for (i = 0; i < 4; i++) {
		ret = nvt_set_page(ts, ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_FWINFO);
		if (ret)
			return ret;
		ret = nvt_read(ts, EVENT_MAP_FWINFO, info, sizeof(info));
		if (ret)
			return ret;
		if (info[0] + info[1] == 0xff)
			break;
	}
	if (i == 4)
		return -EBADMSG;

	NVT_LOG("Firmware %02x type %02x, grid %u x %u\n",
		info[0], info[13], info[2], info[3]);
	return 0;
}

static int nvt_download(struct nvt_ts_data *ts, const struct nvt_image *image,
			const u8 *data)
{
	const struct nvt_ts_mem_map *map = ts->mmap;
	unsigned int i;
	int ret;

	/* Nabu uses the hardware CRC bootloader. The panel owns TP_RESX. */
	ret = nvt_write_addr(ts, ts->swrst_addr, 0x69);
	if (ret)
		return ret;
	usleep_range(5000, 5500);
	if (ts->fast_read_addr) {
		ret = nvt_write_addr(ts, ts->fast_read_addr, 0);
		if (ret)
			return ret;
	}

	ret = nvt_set_crc_bank(ts, &image->parts[0], map->ILM_DES_ADDR,
			       map->ILM_LENGTH_ADDR, map->G_ILM_CHECKSUM_ADDR);
	if (ret)
		return ret;
	ret = nvt_set_crc_bank(ts, &image->parts[1], map->DLM_DES_ADDR,
			       map->DLM_LENGTH_ADDR, map->G_DLM_CHECKSUM_ADDR);
	if (ret)
		return ret;
	if (image->cascade) {
		ret = nvt_write_addr(ts, map->TX_AUTO_COPY_EN, 0x69);
		if (ret)
			return ret;
	}
	for (i = 0; i < image->count; i++) {
		if (!image->parts[i].size)
			continue;
		ret = nvt_write_sram(ts, &image->parts[i], data);
		if (ret)
			return ret;
	}
	if (image->cascade) {
		ret = nvt_wait_copy(ts);
		if (ret)
			return ret;
	}
	ret = nvt_start_mcu(ts);
	if (ret)
		return ret;
	ret = nvt_wait_reset(ts, RESET_STATE_INIT);
	if (ret)
		return ret;
	ret = nvt_get_fw_info(ts);
	if (ret)
		return ret;

	/* This also restores the event page selected for every IRQ report. */
	return nvt_wait_reset(ts, RESET_STATE_REK);
}

static void nvt_dump_crc(struct nvt_ts_data *ts)
{
	const struct nvt_ts_mem_map *map = ts->mmap;
	u8 golden[8], result[8], flags;

	if (!nvt_set_page(ts, map->BLD_ILM_DLM_CRC_ADDR) &&
	    !nvt_read(ts, map->BLD_ILM_DLM_CRC_ADDR & 0x7f, &flags, 1) &&
	    !nvt_read(ts, map->G_ILM_CHECKSUM_ADDR & 0x7f, golden, sizeof(golden)) &&
	    !nvt_read(ts, map->R_ILM_CHECKSUM_ADDR & 0x7f, result, sizeof(result)))
		NVT_ERR("CRC flags %02x, golden %8ph, result %8ph\n", flags, golden, result);
	/* Reporting stays masked even if this best-effort restore succeeds. */
	nvt_set_page(ts, map->EVENT_BUF_ADDR);
}

int nvt_update_firmware(struct nvt_ts_data *ts, bool last_attempt)
{
	int ret;

	lockdep_assert_held(&ts->lock);
	if (ts->hw_crc != 2)
		return -EINVAL;

	ret = nvt_download(ts, ts->image, ts->image->fw->data);
	if (last_attempt && (ret == -ETIMEDOUT || ret == -EBADMSG))
		nvt_dump_crc(ts);
	return ret;
}
