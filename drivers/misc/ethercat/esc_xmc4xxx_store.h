/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_MISC_ETHERCAT_ESC_XMC4XXX_STORE_H_
#define ZEPHYR_DRIVERS_MISC_ETHERCAT_ESC_XMC4XXX_STORE_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/storage/flash_map.h>

/*
 * Keeps the latest copy of an image in a flash partition.
 *
 * Each half of the partition is a log of records. A half is only erased once the other one holds a
 * valid record and is full, so an interruption never destroys the latest complete image.
 */
struct esc_store {
	const struct flash_area *fa;
	size_t image_size;
	size_t record_size;
	/* Write block size of the flash */
	size_t align;
	/* Offset of the latest valid record or a negative value */
	off_t latest;
	/* Number of the latest valid record */
	uint32_t seq;
	/* Number of the first valid record in the half with the latest one */
	uint32_t first_seq;
	/* Offset of the next place to try */
	off_t next;
};

/** Open the partition and look for the latest image. */
int esc_store_init(struct esc_store *store, int partition_id, size_t image_size);

/** Load the latest image. Returns -ENOENT if there is none. */
int esc_store_load(const struct esc_store *store, void *image);

/**
 * Erase the half that does not hold the latest image, unless this has already been done.
 *
 * An erase stalls the CPU for seconds. Doing it in advance keeps it out of esc_store_save() until
 * a whole half has been filled with new records.
 */
int esc_store_prepare(const struct esc_store *store);

/** Save an image. */
int esc_store_save(struct esc_store *store, const void *image);

#endif /* ZEPHYR_DRIVERS_MISC_ETHERCAT_ESC_XMC4XXX_STORE_H_ */
