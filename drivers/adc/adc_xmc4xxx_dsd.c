/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief ADC driver for the delta-sigma demodulator (DSD) of the Infineon XMC4xxx series
 *
 * Every channel filters the bitstream of an external delta-sigma modulator with a CIC filter of
 * the third order. The channels are only active during a conversion, but their modulator clocks run
 * all the time.
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_dsd

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <xmc_dsd.h>

LOG_MODULE_REGISTER(adc_xmc4xxx_dsd, CONFIG_ADC_LOG_LEVEL);

#define ADC_CONTEXT_USES_KERNEL_TIMER
#include "adc_context.h"

#define CHANNEL_COUNT 4

/* The filter needs the data of three output periods, so the first two results are not valid */
#define SETTLING_RESULTS 2U

#define MIN_RESOLUTION   8U
#define MAX_RESOLUTION   16U
#define MAX_OVERSAMPLING 8U

/*
 * The filter output has a range of +-N^3 for the decimation factor N. The hardware selects 16 bits
 * of it. The reference manual lists the ranges of the decimation factor for each shift, but these
 * are the values of the register field, which is N - 1.
 */
#define CIC3_SHIFT(n)                                                                              \
	((n) > 204   ? 9                                                                           \
	 : (n) > 182 ? 8                                                                           \
	 : (n) > 129 ? 7                                                                           \
	 : (n) > 102 ? 6                                                                           \
	 : (n) > 81  ? 5                                                                           \
	 : (n) > 65  ? 4                                                                           \
	 : (n) > 51  ? 3                                                                           \
	 : (n) > 41  ? 2                                                                           \
	 : (n) > 33  ? 1                                                                           \
		     : 0)

/* Result for a bitstream that only consists of ones */
#define CIC3_FULL_SCALE(n) (((n) * (n) * (n)) >> CIC3_SHIFT(n))

struct adc_xmc4xxx_dsd_channel {
	bool present;
	uint8_t clock_divider;
	uint16_t decimation;
	/* Settings of the input configuration register */
	uint32_t input;
};

struct adc_xmc4xxx_dsd_config {
	XMC_DSD_t *dsd;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_configure)(void);
	struct adc_xmc4xxx_dsd_channel channels[CHANNEL_COUNT];
};

struct adc_xmc4xxx_dsd_data {
	struct adc_context ctx;
	const struct device *dev;
	int16_t *buffer;
	int16_t *repeat_buffer;
	/* Channels that have been configured */
	uint8_t configured;
	/* Channels of the sequence, and those of them that are not finished yet */
	uint8_t selected;
	uint8_t pending;
	uint16_t count[CHANNEL_COUNT];
	int32_t sum[CHANNEL_COUNT];
};

static XMC_DSD_CH_t *const dsd_channels[CHANNEL_COUNT] = {DSD_CH0, DSD_CH1, DSD_CH2, DSD_CH3};

static void adc_context_start_sampling(struct adc_context *ctx)
{
	struct adc_xmc4xxx_dsd_data *data = CONTAINER_OF(ctx, struct adc_xmc4xxx_dsd_data, ctx);
	const struct adc_xmc4xxx_dsd_config *config = data->dev->config;

	data->repeat_buffer = data->buffer;

	ARRAY_FOR_EACH(data->count, ch) {
		data->count[ch] = 0U;
		data->sum[ch] = 0;
	}
	data->pending = data->selected;

	config->dsd->EVFLAGCLR = data->selected;
	/* Clears the filters and starts all channels at the same time */
	config->dsd->GLOBRC = data->selected;
}

static void adc_context_update_buffer_pointer(struct adc_context *ctx, bool repeat_sampling)
{
	struct adc_xmc4xxx_dsd_data *data = CONTAINER_OF(ctx, struct adc_xmc4xxx_dsd_data, ctx);

	if (repeat_sampling) {
		data->buffer = data->repeat_buffer;
	}
}

/* Scales the accumulated results, so that the full range of the modulator gives all bits */
static int16_t get_sample(const struct adc_xmc4xxx_dsd_data *data,
			  const struct adc_xmc4xxx_dsd_channel *channel, int32_t sum)
{
	int32_t limit = BIT(data->ctx.sequence.resolution - 1U);
	int64_t divisor = (int64_t)CIC3_FULL_SCALE((uint32_t)channel->decimation)
			  << data->ctx.sequence.oversampling;
	int64_t scaled = (int64_t)sum * limit;

	/* Round to the nearest value */
	scaled += (scaled < 0) ? -divisor / 2 : divisor / 2;

	return (int16_t)CLAMP(scaled / divisor, -limit, limit - 1);
}

static void adc_xmc4xxx_dsd_isr(const struct device *dev)
{
	const struct adc_xmc4xxx_dsd_config *config = dev->config;
	struct adc_xmc4xxx_dsd_data *data = dev->data;
	uint32_t results = SETTLING_RESULTS + BIT(data->ctx.sequence.oversampling);
	uint32_t events = config->dsd->EVFLAG & data->pending;

	config->dsd->EVFLAGCLR = events;

	for (uint32_t ch = 0U; ch < CHANNEL_COUNT; ch++) {
		if ((events & BIT(ch)) == 0U) {
			continue;
		}

		data->count[ch]++;
		if (data->count[ch] > SETTLING_RESULTS) {
			data->sum[ch] += (int16_t)dsd_channels[ch]->RESM;
		}
		if (data->count[ch] == results) {
			config->dsd->GLOBRC &= ~BIT(ch);
			data->pending &= ~BIT(ch);
		}
	}

	if (events == 0U || data->pending != 0U) {
		return;
	}

	for (uint32_t ch = 0U; ch < CHANNEL_COUNT; ch++) {
		if ((data->selected & BIT(ch)) != 0U) {
			*data->buffer++ = get_sample(data, &config->channels[ch], data->sum[ch]);
		}
	}

	adc_context_on_sampling_done(&data->ctx, dev);
}

static int start_read(const struct device *dev, const struct adc_sequence *sequence)
{
	struct adc_xmc4xxx_dsd_data *data = dev->data;
	size_t size = POPCOUNT(sequence->channels) * sizeof(int16_t);

	if (sequence->channels == 0U || (sequence->channels & ~(uint32_t)data->configured) != 0U) {
		LOG_ERR("No channels, or channels that are not configured");
		return -EINVAL;
	}
	if (sequence->resolution < MIN_RESOLUTION || sequence->resolution > MAX_RESOLUTION) {
		LOG_ERR("Unsupported resolution");
		return -EINVAL;
	}
	if (sequence->oversampling > MAX_OVERSAMPLING) {
		LOG_ERR("Unsupported oversampling");
		return -EINVAL;
	}

	if (sequence->options != NULL) {
		size *= 1U + sequence->options->extra_samplings;
	}
	if (sequence->buffer_size < size) {
		LOG_ERR("Buffer is too small");
		return -ENOMEM;
	}

	data->selected = (uint8_t)sequence->channels;
	data->buffer = sequence->buffer;
	adc_context_start_read(&data->ctx, sequence);

	return adc_context_wait_for_completion(&data->ctx);
}

static int adc_xmc4xxx_dsd_read(const struct device *dev, const struct adc_sequence *sequence)
{
	struct adc_xmc4xxx_dsd_data *data = dev->data;
	int ret;

	adc_context_lock(&data->ctx, false, NULL);
	ret = start_read(dev, sequence);
	adc_context_release(&data->ctx, ret);

	return ret;
}

#ifdef CONFIG_ADC_ASYNC
static int adc_xmc4xxx_dsd_read_async(const struct device *dev, const struct adc_sequence *sequence,
				      struct k_poll_signal *async)
{
	struct adc_xmc4xxx_dsd_data *data = dev->data;
	int ret;

	adc_context_lock(&data->ctx, true, async);
	ret = start_read(dev, sequence);
	adc_context_release(&data->ctx, ret);

	return ret;
}
#endif /* CONFIG_ADC_ASYNC */

static int adc_xmc4xxx_dsd_channel_setup(const struct device *dev,
					 const struct adc_channel_cfg *channel_cfg)
{
	const struct adc_xmc4xxx_dsd_config *config = dev->config;
	struct adc_xmc4xxx_dsd_data *data = dev->data;
	uint8_t ch = channel_cfg->channel_id;

	if (ch >= CHANNEL_COUNT || !config->channels[ch].present) {
		LOG_ERR("Channel %u has no devicetree node", ch);
		return -EINVAL;
	}
	if (!channel_cfg->differential) {
		LOG_ERR("The results are signed, so the channels have to be differential");
		return -EINVAL;
	}
	if (channel_cfg->gain != ADC_GAIN_1) {
		LOG_ERR("Unsupported gain");
		return -EINVAL;
	}
	if (channel_cfg->reference != ADC_REF_EXTERNAL0) {
		LOG_ERR("Unsupported reference");
		return -EINVAL;
	}
	if (channel_cfg->acquisition_time != ADC_ACQ_TIME_DEFAULT) {
		LOG_ERR("Unsupported acquisition time");
		return -EINVAL;
	}

	/* All other settings are constant and have been applied by the initialization */
	adc_context_lock(&data->ctx, false, NULL);
	data->configured |= BIT(ch);
	adc_context_release(&data->ctx, 0);

	return 0;
}

static int adc_xmc4xxx_dsd_init(const struct device *dev)
{
	const struct adc_xmc4xxx_dsd_config *config = dev->config;
	struct adc_xmc4xxx_dsd_data *data = dev->data;
	int ret;

	data->dev = dev;

	XMC_DSD_Init(config->dsd);

	ARRAY_FOR_EACH_PTR(config->channels, channel) {
		XMC_DSD_CH_t *regs = dsd_channels[channel - config->channels];
		uint32_t period = channel->decimation - 1U;

		if (!channel->present) {
			continue;
		}

		regs->MODCFG = DSD_CH_MODCFG_DWC_Msk |
			       ((channel->clock_divider / 2U - 1U) << DSD_CH_MODCFG_DIVM_Pos);
		regs->DICFG = DSD_CH_DICFG_DSWC_Msk | DSD_CH_DICFG_SCWC_Msk | channel->input;
		regs->FCFGC = (period << DSD_CH_FCFGC_CFMDF_Pos) |
			      (period << DSD_CH_FCFGC_CFMSV_Pos) |
			      (2U << DSD_CH_FCFGC_CFMC_Pos) | /* third order */
			      DSD_CH_FCFGC_CFEN_Msk | DSD_CH_FCFGC_SRGM_Msk;
	}

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0 && ret != -ENOENT) {
		return ret;
	}

	config->irq_configure();

	adc_context_unlock_unconditionally(&data->ctx);

	return 0;
}

static DEVICE_API(adc, adc_xmc4xxx_dsd_driver_api) = {
	.channel_setup = adc_xmc4xxx_dsd_channel_setup,
	.read = adc_xmc4xxx_dsd_read,
#ifdef CONFIG_ADC_ASYNC
	.read_async = adc_xmc4xxx_dsd_read_async,
#endif
};

/* Input A has the value 2 and input B the value 4. The lowest bit inverts the data. */
#define CHANNEL_DATA_SOURCE(node)                                                                  \
	((DT_ENUM_IDX(node, data_src) + 1) * 2 + DT_PROP(node, data_inverted))

/* The first entry is the internal clock. The inputs A to D have the values 1 to 4. */
#define CHANNEL_CLOCK_SOURCE(node)                                                                 \
	(DT_ENUM_IDX(node, clock_src) == 0 ? 15U : DT_ENUM_IDX(node, clock_src))

/* The values 1 to 3 and 5 to 6 are used */
#define CHANNEL_STROBE(node) (DT_ENUM_IDX(node, strobe) + (DT_ENUM_IDX(node, strobe) < 3 ? 1U : 2U))

#define CHANNEL_CONFIG(node)                                                                       \
	[DT_REG_ADDR(node)] = {                                                                    \
		.present = true,                                                                   \
		.clock_divider = DT_PROP(node, clock_divider),                                     \
		.decimation = DT_PROP(node, decimation_factor),                                    \
		.input = (CHANNEL_DATA_SOURCE(node) << DSD_CH_DICFG_DSRC_Pos) |                    \
			 (CHANNEL_CLOCK_SOURCE(node) << DSD_CH_DICFG_CSRC_Pos) |                   \
			 (CHANNEL_STROBE(node) << DSD_CH_DICFG_STROBE_Pos),                        \
	},

#define CHANNEL_CHECK(node)                                                                        \
	BUILD_ASSERT(DT_REG_ADDR(node) < CHANNEL_COUNT, "Invalid DSD channel");                    \
	BUILD_ASSERT(IN_RANGE(DT_PROP(node, decimation_factor), 4, 256),                           \
		     "Invalid decimation factor");                                                 \
	BUILD_ASSERT(CIC3_FULL_SCALE(DT_PROP(node, decimation_factor)) <= INT16_MAX,               \
		     "The results overflow with this decimation factor");

#define DSD_IRQ_CONNECT(idx, inst)                                                                 \
	IRQ_CONNECT(DT_INST_IRQN_BY_IDX(inst, idx), DT_INST_IRQ_BY_IDX(inst, idx, priority),       \
		    adc_xmc4xxx_dsd_isr, DEVICE_DT_INST_GET(inst), 0);                             \
	irq_enable(DT_INST_IRQN_BY_IDX(inst, idx));

#define ADC_XMC4XXX_DSD_INIT(inst)                                                                 \
	DT_INST_FOREACH_CHILD(inst, CHANNEL_CHECK)                                                 \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
                                                                                                   \
	static void adc_xmc4xxx_dsd_irq_configure_##inst(void)                                     \
	{                                                                                          \
		LISTIFY(DT_NUM_IRQS(DT_DRV_INST(inst)), DSD_IRQ_CONNECT, (), inst)                                                                            \
	}                                                                                          \
                                                                                                   \
	static const struct adc_xmc4xxx_dsd_config adc_xmc4xxx_dsd_config_##inst = {               \
		.dsd = (XMC_DSD_t *)DT_INST_REG_ADDR(inst),                                        \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
		.irq_configure = adc_xmc4xxx_dsd_irq_configure_##inst,                             \
		.channels = {DT_INST_FOREACH_CHILD(inst, CHANNEL_CONFIG)},                         \
	};                                                                                         \
                                                                                                   \
	static struct adc_xmc4xxx_dsd_data adc_xmc4xxx_dsd_data_##inst = {                         \
		ADC_CONTEXT_INIT_TIMER(adc_xmc4xxx_dsd_data_##inst, ctx),                          \
		ADC_CONTEXT_INIT_LOCK(adc_xmc4xxx_dsd_data_##inst, ctx),                           \
		ADC_CONTEXT_INIT_SYNC(adc_xmc4xxx_dsd_data_##inst, ctx),                           \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, adc_xmc4xxx_dsd_init, NULL, &adc_xmc4xxx_dsd_data_##inst,      \
			      &adc_xmc4xxx_dsd_config_##inst, POST_KERNEL,                         \
			      CONFIG_ADC_INIT_PRIORITY, &adc_xmc4xxx_dsd_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ADC_XMC4XXX_DSD_INIT)
