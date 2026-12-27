/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_retention_memory

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/retained_mem.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <xmc_scu.h>

/* The memory consists of 16 words that are accessed through a pair of registers */
#define RETENTION_MEMORY_SIZE 64U
#define WORD_SIZE             sizeof(uint32_t)

struct retained_mem_xmc4xxx_data {
#ifdef CONFIG_RETAINED_MEM_MUTEXES
	struct k_mutex lock;
#endif
};

static void retained_mem_xmc4xxx_lock(const struct device *dev)
{
#ifdef CONFIG_RETAINED_MEM_MUTEXES
	struct retained_mem_xmc4xxx_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
#else
	ARG_UNUSED(dev);
#endif
}

static void retained_mem_xmc4xxx_unlock(const struct device *dev)
{
#ifdef CONFIG_RETAINED_MEM_MUTEXES
	struct retained_mem_xmc4xxx_data *data = dev->data;

	k_mutex_unlock(&data->lock);
#else
	ARG_UNUSED(dev);
#endif
}

static ssize_t retained_mem_xmc4xxx_size(const struct device *dev)
{
	ARG_UNUSED(dev);

	return RETENTION_MEMORY_SIZE;
}

static int retained_mem_xmc4xxx_read(const struct device *dev, off_t offset, uint8_t *buffer,
				     size_t size)
{
	retained_mem_xmc4xxx_lock(dev);

	while (size > 0) {
		uint32_t word = XMC_SCU_ReadFromRetentionMemory(offset / WORD_SIZE);
		size_t start = offset % WORD_SIZE;
		size_t len = MIN(size, WORD_SIZE - start);

		memcpy(buffer, (uint8_t *)&word + start, len);
		buffer += len;
		offset += len;
		size -= len;
	}

	retained_mem_xmc4xxx_unlock(dev);

	return 0;
}

static int retained_mem_xmc4xxx_write(const struct device *dev, off_t offset, const uint8_t *buffer,
				      size_t size)
{
	retained_mem_xmc4xxx_lock(dev);

	while (size > 0) {
		uint32_t word = 0;
		size_t start = offset % WORD_SIZE;
		size_t len = MIN(size, WORD_SIZE - start);

		if (len < WORD_SIZE) {
			word = XMC_SCU_ReadFromRetentionMemory(offset / WORD_SIZE);
		}
		memcpy((uint8_t *)&word + start, buffer, len);
		XMC_SCU_WriteToRetentionMemory(offset / WORD_SIZE, word);
		buffer += len;
		offset += len;
		size -= len;
	}

	retained_mem_xmc4xxx_unlock(dev);

	return 0;
}

static int retained_mem_xmc4xxx_clear(const struct device *dev)
{
	retained_mem_xmc4xxx_lock(dev);

	for (uint32_t i = 0; i < RETENTION_MEMORY_SIZE / WORD_SIZE; i++) {
		XMC_SCU_WriteToRetentionMemory(i, 0);
	}

	retained_mem_xmc4xxx_unlock(dev);

	return 0;
}

static int retained_mem_xmc4xxx_init(const struct device *dev)
{
#ifdef CONFIG_RETAINED_MEM_MUTEXES
	struct retained_mem_xmc4xxx_data *data = dev->data;

	k_mutex_init(&data->lock);
#else
	ARG_UNUSED(dev);
#endif

	/* This has no effect if the domain is enabled already, for example by the RTC driver */
	XMC_SCU_HIB_EnableHibernateDomain();

	return 0;
}

static DEVICE_API(retained_mem, retained_mem_xmc4xxx_api) = {
	.size = retained_mem_xmc4xxx_size,
	.read = retained_mem_xmc4xxx_read,
	.write = retained_mem_xmc4xxx_write,
	.clear = retained_mem_xmc4xxx_clear,
};

static struct retained_mem_xmc4xxx_data retained_mem_xmc4xxx_data_0;

DEVICE_DT_INST_DEFINE(0, retained_mem_xmc4xxx_init, NULL, &retained_mem_xmc4xxx_data_0, NULL,
		      POST_KERNEL, CONFIG_RETAINED_MEM_INIT_PRIORITY, &retained_mem_xmc4xxx_api);
