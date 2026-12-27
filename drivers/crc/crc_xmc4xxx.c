/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_fce

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/crc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/bit_rev.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <xmc_fce.h>

#define CRC8_SAE_J1850_POLY 0x1DU

/* The polynomial of each kernel is fixed. A kernel takes input words of the size of its CRC. */
struct crc_xmc4xxx_kernel {
	XMC_FCE_Kernel_t *regs;
	uint32_t poly;
	uint8_t width;
};

static const struct crc_xmc4xxx_kernel kernel_crc32 = {FCE_KE0, CRC32_IEEE_POLY, 32};
static const struct crc_xmc4xxx_kernel kernel_crc16 = {FCE_KE2, CRC16_CCITT_POLY, 16};
static const struct crc_xmc4xxx_kernel kernel_crc8 = {FCE_KE3, CRC8_SAE_J1850_POLY, 8};

struct crc_xmc4xxx_data {
	struct k_sem lock;
	const struct crc_xmc4xxx_kernel *kernel;
};

static const struct crc_xmc4xxx_kernel *crc_xmc4xxx_find_kernel(const struct crc_ctx *ctx)
{
	const struct crc_xmc4xxx_kernel *kernel;

	switch (ctx->type) {
	case CRC32_IEEE:
	case CRC32_MPEG2:
		kernel = &kernel_crc32;
		break;
	case CRC16:
	case CRC16_CCITT:
	case CRC16_ITU_T:
		kernel = &kernel_crc16;
		break;
	case CRC8:
		kernel = &kernel_crc8;
		break;
	default:
		return NULL;
	}

	return (ctx->polynomial == kernel->poly) ? kernel : NULL;
}

static uint32_t crc_xmc4xxx_reverse(uint32_t value, uint8_t width)
{
	return sys_bit_rev32(value) >> (32U - width);
}

/* Process a byte in software. The CRC register holds the CRC with the most significant bit first,
 * regardless of the reflection settings.
 */
static void crc_xmc4xxx_update_byte(const struct crc_xmc4xxx_kernel *kernel, uint8_t byte)
{
	uint32_t msb = BIT(kernel->width - 1);
	uint32_t crc = kernel->regs->CRC;

	if ((kernel->regs->CFG & XMC_FCE_CFG_CONFIG_REFIN) != 0) {
		byte = sys_bit_rev8(byte);
	}

	crc ^= (uint32_t)byte << (kernel->width - 8U);
	for (int i = 0; i < 8; i++) {
		crc = (crc << 1) ^ ((crc & msb) != 0 ? kernel->poly : 0);
	}

	kernel->regs->CRC = crc & (msb | (msb - 1));
}

static int crc_xmc4xxx_begin(const struct device *dev, struct crc_ctx *ctx)
{
	struct crc_xmc4xxx_data *data = dev->data;
	const struct crc_xmc4xxx_kernel *kernel = crc_xmc4xxx_find_kernel(ctx);
	uint32_t seed = ctx->seed;

	if (kernel == NULL) {
		return -ENOTSUP;
	}

	/* The seed has the bit order of the result */
	if ((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) != 0) {
		seed = crc_xmc4xxx_reverse(seed, kernel->width);
	}

	k_sem_take(&data->lock, K_FOREVER);

	data->kernel = kernel;
	kernel->regs->CFG =
		(ctx->reversed & CRC_FLAG_REVERSE_INPUT) != 0 ? XMC_FCE_CFG_CONFIG_REFIN : 0;
	kernel->regs->CRC = seed;
	ctx->state = CRC_STATE_IN_PROGRESS;

	return 0;
}

static int crc_xmc4xxx_update(const struct device *dev, struct crc_ctx *ctx, const void *buffer,
			      size_t bufsize)
{
	struct crc_xmc4xxx_data *data = dev->data;
	const uint8_t *buf = buffer;

	if (ctx->state != CRC_STATE_IN_PROGRESS) {
		return -EINVAL;
	}

	/* The input register needs whole words with the first byte in the most significant place */
	switch (data->kernel->width) {
	case 32:
		for (; bufsize >= sizeof(uint32_t); bufsize -= sizeof(uint32_t)) {
			data->kernel->regs->IR = sys_get_be32(buf);
			buf += sizeof(uint32_t);
		}
		break;
	case 16:
		for (; bufsize >= sizeof(uint16_t); bufsize -= sizeof(uint16_t)) {
			data->kernel->regs->IR = sys_get_be16(buf);
			buf += sizeof(uint16_t);
		}
		break;
	default:
		for (; bufsize > 0; bufsize--) {
			data->kernel->regs->IR = *buf++;
		}
		break;
	}

	for (; bufsize > 0; bufsize--) {
		crc_xmc4xxx_update_byte(data->kernel, *buf++);
	}

	return 0;
}

static int crc_xmc4xxx_finish(const struct device *dev, struct crc_ctx *ctx)
{
	struct crc_xmc4xxx_data *data = dev->data;

	if (ctx->state != CRC_STATE_IN_PROGRESS) {
		return -EINVAL;
	}

	ctx->result = data->kernel->regs->CRC;
	if ((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) != 0) {
		ctx->result = crc_xmc4xxx_reverse(ctx->result, data->kernel->width);
	}
	if (ctx->type == CRC32_IEEE) {
		ctx->result ^= UINT32_MAX;
	}

	ctx->state = CRC_STATE_IDLE;
	k_sem_give(&data->lock);

	return 0;
}

static int crc_xmc4xxx_init(const struct device *dev)
{
	struct crc_xmc4xxx_data *data = dev->data;

	k_sem_init(&data->lock, 1, 1);
	XMC_FCE_Enable();

	return 0;
}

static DEVICE_API(crc, crc_xmc4xxx_api) = {
	.begin = crc_xmc4xxx_begin,
	.update = crc_xmc4xxx_update,
	.finish = crc_xmc4xxx_finish,
};

static struct crc_xmc4xxx_data crc_xmc4xxx_data_0;

DEVICE_DT_INST_DEFINE(0, crc_xmc4xxx_init, NULL, &crc_xmc4xxx_data_0, NULL, POST_KERNEL,
		      CONFIG_CRC_DRIVER_INIT_PRIORITY, &crc_xmc4xxx_api);
