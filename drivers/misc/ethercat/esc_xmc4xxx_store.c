/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/irq.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#include <xmc_flash.h>

#include "esc_xmc4xxx_store.h"

/*
 * It cannot be seen from the content of the flash whether an operation has been interrupted. The
 * completion of each erase and each record is therefore proven by a marker that is written
 * afterwards.
 */
#define STORE_MAGIC        0x45534349U
#define STORE_COMMIT_MAGIC 0x45534343U
#define STORE_READY_MAGIC  0x45534352U

/* Number of places that are tried before a save is given up */
#define STORE_ATTEMPTS 3

/* Data is copied through a buffer, as the write block size can exceed the size of the header */
#define STORE_BUF_SIZE 256U

/* Largest piece that is read with interrupts disabled */
#define STORE_READ_SIZE 32U

struct store_header {
	uint32_t magic;
	uint32_t seq;
	uint32_t size;
	/* CRC32 of the fields above and the image */
	uint32_t crc;
};

/*
 * An erase or write that was interrupted can leave data with uncorrectable errors, and reading it
 * results in a bus fault by default. Such data is rejected by means of its CRC instead.
 */
static int store_read(const struct esc_store *store, off_t offset, void *data, size_t len)
{
	uint8_t *dst = data;

	while (len > 0U) {
		size_t part = MIN(len, STORE_READ_SIZE);
		unsigned int key = irq_lock();
		int ret;

		XMC_FLASH_DisableDoubleBitErrorTrap();
		ret = flash_area_read(store->fa, offset, dst, part);
		barrier_dsync_fence_full();
		XMC_FLASH_EnableDoubleBitErrorTrap();
		irq_unlock(key);

		if (ret < 0) {
			return ret;
		}

		offset += part;
		dst += part;
		len -= part;
	}

	return 0;
}

static uint32_t store_header_crc(const struct store_header *header)
{
	return crc32_ieee((const uint8_t *)header, offsetof(struct store_header, crc));
}

static size_t store_half_size(const struct esc_store *store)
{
	return store->fa->fa_size / 2U;
}

static bool store_read_marker(const struct esc_store *store, off_t offset, uint32_t magic,
			      uint32_t *seq)
{
	struct store_header marker;

	if (store_read(store, offset, &marker, sizeof(marker)) < 0) {
		return false;
	}

	*seq = marker.seq;

	return (marker.magic == magic) && (marker.crc == store_header_crc(&marker));
}

/* Check the header and the image */
static bool store_data_is_valid(const struct esc_store *store, off_t offset,
				struct store_header *header)
{
	uint8_t buf[STORE_READ_SIZE];
	uint32_t crc;

	if (store_read(store, offset, header, sizeof(*header)) < 0 ||
	    header->magic != STORE_MAGIC || header->size != store->image_size) {
		return false;
	}

	crc = store_header_crc(header);
	offset += sizeof(*header);

	for (size_t pos = 0; pos < store->image_size; pos += sizeof(buf)) {
		size_t len = MIN(sizeof(buf), store->image_size - pos);

		if (store_read(store, offset + pos, buf, len) < 0) {
			return false;
		}
		crc = crc32_ieee_update(crc, buf, len);
	}

	return crc == header->crc;
}

static bool store_record_is_valid(const struct esc_store *store, off_t offset,
				  struct store_header *header)
{
	uint32_t seq;

	return store_data_is_valid(store, offset, header) &&
	       store_read_marker(store, offset + store->record_size - store->align,
				 STORE_COMMIT_MAGIC, &seq) &&
	       (seq == header->seq);
}

static bool store_is_erased(const struct esc_store *store, off_t offset)
{
	uint8_t erased = flash_area_erased_val(store->fa);
	uint8_t buf[STORE_READ_SIZE];

	for (size_t pos = 0; pos < store->record_size; pos += sizeof(buf)) {
		size_t len = MIN(sizeof(buf), store->record_size - pos);

		if (store_read(store, offset + pos, buf, len) < 0) {
			return false;
		}
		for (size_t i = 0; i < len; i++) {
			if (buf[i] != erased) {
				return false;
			}
		}
	}

	return true;
}

/* Program a header and optional data at an erased place */
static int store_program(const struct esc_store *store, off_t offset,
			 const struct store_header *header, const uint8_t *image, size_t image_size)
{
	uint8_t buf[STORE_BUF_SIZE] __aligned(4);
	size_t chunk = ROUND_DOWN(sizeof(buf), store->align);
	size_t size = ROUND_UP(sizeof(*header) + image_size, store->align);
	size_t skip = sizeof(*header);

	memcpy(buf, header, sizeof(*header));

	for (size_t pos = 0; pos < size; pos += chunk) {
		size_t len = MIN(chunk, size - pos);
		size_t image_len = MIN(len - skip, image_size);
		int ret;

		if (image_len > 0U) {
			memcpy(&buf[skip], image, image_len);
			image += image_len;
			image_size -= image_len;
		}
		memset(&buf[skip + image_len], flash_area_erased_val(store->fa),
		       sizeof(buf) - skip - image_len);
		skip = 0;

		ret = flash_area_write(store->fa, offset + pos, buf, len);
		if (ret < 0) {
			return ret;
		}
	}

	return 0;
}

/*
 * Check if a half has been erased completely since the other one came into use. It is not
 * sufficient that its content looks erased, because an erase that was interrupted, for example by
 * a reset, can leave cells that cannot be programmed reliably.
 */
static bool store_is_ready(const struct esc_store *store, off_t start)
{
	uint32_t seq;

	return (store->latest >= 0) && store_read_marker(store, start, STORE_READY_MAGIC, &seq) &&
	       ((int32_t)(seq - store->first_seq) >= 0);
}

static int store_write_marker(const struct esc_store *store, off_t offset, uint32_t magic,
			      uint32_t seq)
{
	struct store_header marker = {
		.magic = magic,
		.seq = seq,
	};

	marker.crc = store_header_crc(&marker);

	return store_program(store, offset, &marker, NULL, 0);
}

static int store_erase(const struct esc_store *store, off_t start)
{
	int ret;

	ret = flash_area_erase(store->fa, start, store_half_size(store));
	if (ret < 0) {
		return ret;
	}

	return store_write_marker(store, start, STORE_READY_MAGIC, store->seq);
}

/* Start of the half that does not hold the latest image */
static off_t store_spare_half(const struct esc_store *store)
{
	off_t half_size = store_half_size(store);

	return (store->latest >= 0 && store->latest < half_size) ? half_size : 0;
}

int esc_store_init(struct esc_store *store, int partition_id, size_t image_size)
{
	off_t half_size;
	int ret;

	ret = flash_area_open(partition_id, &store->fa);
	if (ret < 0) {
		return ret;
	}

	store->align = flash_area_align(store->fa);
	store->image_size = image_size;
	store->record_size =
		ROUND_UP(sizeof(struct store_header) + image_size, store->align) + store->align;
	store->latest = -1;
	store->seq = 0;
	half_size = store_half_size(store);

	if (store->align > STORE_BUF_SIZE || store->align < sizeof(struct store_header) ||
	    store->align + store->record_size > half_size) {
		return -EINVAL;
	}

	for (off_t start = 0; start <= half_size; start += half_size) {
		off_t offset = start + store->align;
		uint32_t first_seq = 0;
		bool found = false;

		for (; offset + (off_t)store->record_size <= start + half_size;
		     offset += store->record_size) {
			struct store_header header;

			if (!store_record_is_valid(store, offset, &header)) {
				continue;
			}

			if (!found) {
				found = true;
				first_seq = header.seq;
			}

			if (store->latest < 0 || (int32_t)(header.seq - store->seq) > 0) {
				store->latest = offset;
				store->seq = header.seq;
				store->first_seq = first_seq;
			}
		}
	}

	store->next = store->latest + (off_t)store->record_size;

	return 0;
}

int esc_store_load(const struct esc_store *store, void *image)
{
	if (store->latest < 0) {
		return -ENOENT;
	}

	return store_read(store, store->latest + sizeof(struct store_header), image,
			  store->image_size);
}

int esc_store_prepare(const struct esc_store *store)
{
	off_t spare = store_spare_half(store);

	if (store->latest < 0 || store_is_ready(store, spare)) {
		return 0;
	}

	return store_erase(store, spare);
}

/* Find the place of the next record, and make space for it if needed */
static int store_allocate(struct esc_store *store, off_t *offset)
{
	off_t half_size = store_half_size(store);
	off_t record_size = store->record_size;
	off_t spare = store_spare_half(store);
	int ret;

	if (store->latest < 0) {
		store->next = half_size;
	}

	for (int i = 0; i < 2; i++) {
		off_t end = ROUND_DOWN(store->next, half_size) + half_size;

		/* A record that was interrupted leaves an area that is not erased */
		for (; store->next % half_size != 0 && store->next + record_size <= end;
		     store->next += record_size) {
			if (store_is_erased(store, store->next)) {
				*offset = store->next;
				/* Never use a place twice, even if the save fails */
				store->next += record_size;
				return 0;
			}
		}

		if (!store_is_ready(store, spare)) {
			ret = store_erase(store, spare);
			if (ret < 0) {
				return ret;
			}
		}
		store->next = spare + store->align;
	}

	return -ENOSPC;
}

int esc_store_save(struct esc_store *store, const void *image)
{
	struct store_header header = {
		.magic = STORE_MAGIC,
		.seq = store->seq + 1U,
		.size = store->image_size,
	};

	header.crc = crc32_ieee_update(store_header_crc(&header), image, store->image_size);

	for (int i = 0; i < STORE_ATTEMPTS; i++) {
		off_t half_size = store_half_size(store);
		struct store_header check;
		off_t offset;
		int ret;

		ret = store_allocate(store, &offset);
		if (ret < 0) {
			return ret;
		}

		ret = store_program(store, offset, &header, image, store->image_size);
		if (ret < 0) {
			return ret;
		}

		if (!store_data_is_valid(store, offset, &check)) {
			continue;
		}

		ret = store_write_marker(store, offset + store->record_size - store->align,
					 STORE_COMMIT_MAGIC, header.seq);
		if (ret < 0) {
			return ret;
		}

		if (store_record_is_valid(store, offset, &check)) {
			if (store->latest < 0 || store->latest / half_size != offset / half_size) {
				store->first_seq = header.seq;
			}
			store->latest = offset;
			store->seq = header.seq;
			return 0;
		}
	}

	return -EIO;
}
