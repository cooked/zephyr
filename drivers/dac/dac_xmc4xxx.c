/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_dac

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <xmc_dac.h>

LOG_MODULE_REGISTER(dac_xmc4xxx, CONFIG_DAC_LOG_LEVEL);

#define DAC_XMC4XXX_RESOLUTION 12

struct dac_xmc4xxx_config {
	XMC_DAC_t *regs;
};

static int dac_xmc4xxx_channel_setup(const struct device *dev,
				     const struct dac_channel_cfg *channel_cfg)
{
	const struct dac_xmc4xxx_config *config = dev->config;
	static const XMC_DAC_CH_CONFIG_t dac_config = {
		.data_type = XMC_DAC_CH_DATA_TYPE_UNSIGNED,
		.output_scale = XMC_DAC_CH_OUTPUT_SCALE_NONE,
	};

	if (channel_cfg->channel_id >= XMC_DAC_NO_CHANNELS) {
		LOG_ERR("Channel %u is not valid", channel_cfg->channel_id);
		return -EINVAL;
	}

	if (channel_cfg->resolution != DAC_XMC4XXX_RESOLUTION) {
		LOG_ERR("Resolution %u is not supported", channel_cfg->resolution);
		return -ENOTSUP;
	}

	if (channel_cfg->internal) {
		LOG_ERR("Internal output is not supported");
		return -ENOTSUP;
	}

	XMC_DAC_CH_Init(config->regs, channel_cfg->channel_id, &dac_config);
	XMC_DAC_CH_StartSingleValueMode(config->regs, channel_cfg->channel_id);

	return 0;
}

static int dac_xmc4xxx_write_value(const struct device *dev, uint8_t channel, uint32_t value)
{
	const struct dac_xmc4xxx_config *config = dev->config;

	if (channel >= XMC_DAC_NO_CHANNELS) {
		LOG_ERR("Channel %u is not valid", channel);
		return -EINVAL;
	}

	if (!XMC_DAC_CH_IsOutputEnabled(config->regs, channel)) {
		LOG_ERR("Channel %u is not configured", channel);
		return -EINVAL;
	}

	if (value > BIT_MASK(DAC_XMC4XXX_RESOLUTION)) {
		LOG_ERR("Value %u is out of range", value);
		return -EINVAL;
	}

	XMC_DAC_CH_Write(config->regs, channel, value);

	return 0;
}

static int dac_xmc4xxx_init(const struct device *dev)
{
	const struct dac_xmc4xxx_config *config = dev->config;

	XMC_DAC_Enable(config->regs);

	return 0;
}

static DEVICE_API(dac, dac_xmc4xxx_api) = {
	.channel_setup = dac_xmc4xxx_channel_setup,
	.write_value = dac_xmc4xxx_write_value,
};

#define DAC_XMC4XXX_INIT(n)                                                                        \
	static const struct dac_xmc4xxx_config dac_xmc4xxx_config_##n = {                          \
		.regs = (XMC_DAC_t *)DT_INST_REG_ADDR(n),                                          \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, dac_xmc4xxx_init, NULL, NULL, &dac_xmc4xxx_config_##n,            \
			      POST_KERNEL, CONFIG_DAC_INIT_PRIORITY, &dac_xmc4xxx_api);

DT_INST_FOREACH_STATUS_OKAY(DAC_XMC4XXX_INIT)
