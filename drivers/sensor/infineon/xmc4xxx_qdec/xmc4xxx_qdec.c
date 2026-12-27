/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The position interface decodes the signals of the encoder into a clock and a direction. These
 * are hard-wired to a CCU4 module, where slices 0 and 1 are concatenated and form a 32 bit up/down
 * counter.
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_qdec

#include <zephyr/device.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <xmc_ccu4.h>
#include <xmc_posif.h>

#define QDEC_SLICES 2
#define QDEC_PERIOD 0xffffU

/* Longer than the longest input filter, 64 cycles of the CCU clock */
#define QDEC_SETTLE_TIME_US 5U

/* Inputs of the CCU4 slices. They are the same for both slices and all modules. */
#define QDEC_INPUT_CLOCK     XMC_CCU4_SLICE_INPUT_E /* POSIF.OUT0 */
#define QDEC_INPUT_DIRECTION XMC_CCU4_SLICE_INPUT_F /* POSIF.OUT1 */
#define QDEC_INPUT_INDEX     XMC_CCU4_SLICE_INPUT_G /* POSIF.OUT3 */

#define MICRODEGREES_PER_REVOLUTION 360000000LL

struct xmc4xxx_qdec_config {
	XMC_POSIF_t *posif;
	XMC_CCU4_MODULE_t *ccu4;
	const struct pinctrl_dev_config *pcfg;
	XMC_POSIF_CONFIG_t input;
	XMC_POSIF_QD_CONFIG_t decoder;
	bool index_reset;
	uint32_t counts_per_revolution;
};

struct xmc4xxx_qdec_data {
	int32_t count;
};

static XMC_CCU4_SLICE_t *xmc4xxx_qdec_slice(const struct xmc4xxx_qdec_config *config, int idx)
{
	return (XMC_CCU4_SLICE_t *)((uintptr_t)config->ccu4 + (idx + 1) * 0x100);
}

static int xmc4xxx_qdec_fetch(const struct device *dev, enum sensor_channel chan)
{
	const struct xmc4xxx_qdec_config *config = dev->config;
	struct xmc4xxx_qdec_data *data = dev->data;
	uint32_t high;
	uint32_t low;

	switch (chan) {
	case SENSOR_CHAN_ALL:
	case SENSOR_CHAN_ROTATION:
	case SENSOR_CHAN_ENCODER_COUNT:
	case SENSOR_CHAN_ENCODER_REVOLUTIONS:
		break;
	default:
		return -ENOTSUP;
	}

	/* The slices cannot be read at the same time: repeat if the high one changes meanwhile */
	do {
		high = XMC_CCU4_SLICE_GetTimerValue(xmc4xxx_qdec_slice(config, 1));
		low = XMC_CCU4_SLICE_GetTimerValue(xmc4xxx_qdec_slice(config, 0));
	} while (high != XMC_CCU4_SLICE_GetTimerValue(xmc4xxx_qdec_slice(config, 1)));

	data->count = (int32_t)((high << 16) | low);

	return 0;
}

static int xmc4xxx_qdec_get(const struct device *dev, enum sensor_channel chan,
			    struct sensor_value *val)
{
	const struct xmc4xxx_qdec_config *config = dev->config;
	const struct xmc4xxx_qdec_data *data = dev->data;
	int32_t revolutions = data->count / (int32_t)config->counts_per_revolution;
	int32_t position = data->count % (int32_t)config->counts_per_revolution;
	int64_t angle;

	/* The position within a revolution is not negative, so round down */
	if (position < 0) {
		position += config->counts_per_revolution;
		revolutions--;
	}

	switch (chan) {
	case SENSOR_CHAN_ROTATION:
		angle = position * MICRODEGREES_PER_REVOLUTION / config->counts_per_revolution;
		return sensor_value_from_micro(val, angle);
	case SENSOR_CHAN_ENCODER_COUNT:
		val->val1 = data->count;
		val->val2 = 0;
		return 0;
	case SENSOR_CHAN_ENCODER_REVOLUTIONS:
		val->val1 = revolutions;
		val->val2 = 0;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static void xmc4xxx_qdec_init_slice(const struct xmc4xxx_qdec_config *config, int idx)
{
	XMC_CCU4_SLICE_t *slice = xmc4xxx_qdec_slice(config, idx);
	const XMC_CCU4_SLICE_COMPARE_CONFIG_t slice_config = {
		.prescaler_initval = XMC_CCU4_SLICE_PRESCALER_1,
		.timer_concatenation = (idx != 0),
	};
	const XMC_CCU4_SLICE_EVENT_CONFIG_t clock = {
		.mapped_input = QDEC_INPUT_CLOCK,
		.edge = XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_RISING_EDGE,
	};
	/* The slice counts down while the event is active, and the signal is high for up */
	const XMC_CCU4_SLICE_EVENT_CONFIG_t direction = {
		.mapped_input = QDEC_INPUT_DIRECTION,
		.level = XMC_CCU4_SLICE_EVENT_LEVEL_SENSITIVITY_ACTIVE_LOW,
	};
	const XMC_CCU4_SLICE_EVENT_CONFIG_t index = {
		.mapped_input = QDEC_INPUT_INDEX,
		.edge = XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_RISING_EDGE,
	};

	XMC_CCU4_SLICE_CompareInit(slice, &slice_config);
	XMC_CCU4_SLICE_ConfigureEvent(slice, XMC_CCU4_SLICE_EVENT_0, &clock);
	XMC_CCU4_SLICE_CountConfig(slice, XMC_CCU4_SLICE_EVENT_0);
	XMC_CCU4_SLICE_ConfigureEvent(slice, XMC_CCU4_SLICE_EVENT_1, &direction);
	XMC_CCU4_SLICE_DirectionConfig(slice, XMC_CCU4_SLICE_EVENT_1);
	if (config->index_reset) {
		XMC_CCU4_SLICE_ConfigureEvent(slice, XMC_CCU4_SLICE_EVENT_2, &index);
		XMC_CCU4_SLICE_StartConfig(slice, XMC_CCU4_SLICE_EVENT_2,
					   XMC_CCU4_SLICE_START_MODE_TIMER_START_CLEAR);
	}

	XMC_CCU4_SLICE_SetTimerPeriodMatch(slice, QDEC_PERIOD);
	XMC_CCU4_EnableShadowTransfer(config->ccu4, BIT(idx * 4));
	XMC_CCU4_EnableClock(config->ccu4, idx);
}

static int xmc4xxx_qdec_init(const struct device *dev)
{
	const struct xmc4xxx_qdec_config *config = dev->config;
	int ret;

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	XMC_CCU4_EnableModule(config->ccu4);
	XMC_CCU4_StartPrescaler(config->ccu4);
	for (int i = 0; i < QDEC_SLICES; i++) {
		xmc4xxx_qdec_init_slice(config, i);
	}

	XMC_POSIF_Init(config->posif, &config->input);
	if (XMC_POSIF_QD_Init(config->posif, &config->decoder) != XMC_POSIF_STATUS_OK) {
		return -EIO;
	}

	for (int i = 0; i < QDEC_SLICES; i++) {
		XMC_CCU4_SLICE_StartTimer(xmc4xxx_qdec_slice(config, i));
	}
	XMC_POSIF_Start(config->posif);

	/*
	 * The decoder starts with both phases low. If they are not, this results in an edge as soon
	 * as the inputs have passed the filter.
	 */
	k_busy_wait(QDEC_SETTLE_TIME_US);
	for (int i = 0; i < QDEC_SLICES; i++) {
		XMC_CCU4_SLICE_ClearTimer(xmc4xxx_qdec_slice(config, i));
	}

	return 0;
}

static DEVICE_API(sensor, xmc4xxx_qdec_api) = {
	.sample_fetch = xmc4xxx_qdec_fetch,
	.channel_get = xmc4xxx_qdec_get,
};

#define XMC4XXX_QDEC_INIT(n)                                                                       \
	BUILD_ASSERT(IN_RANGE(DT_INST_PROP(n, counts_per_revolution), 1, INT32_MAX),               \
		     "counts-per-revolution is out of range");                                     \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static const struct xmc4xxx_qdec_config xmc4xxx_qdec_config_##n = {                        \
		.posif = (XMC_POSIF_t *)DT_INST_REG_ADDR_BY_NAME(n, posif),                        \
		.ccu4 = (XMC_CCU4_MODULE_t *)DT_INST_REG_ADDR_BY_NAME(n, ccu4),                    \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.input =                                                                           \
			{                                                                          \
				.mode = XMC_POSIF_MODE_QD,                                         \
				.input0 = DT_INST_ENUM_IDX(n, phase_a_src),                        \
				.input1 = DT_INST_ENUM_IDX(n, phase_b_src),                        \
				.input2 = DT_INST_ENUM_IDX_OR(n, index_src, 0),                    \
				.filter = DT_INST_ENUM_IDX(n, input_filter_cycles),                \
			},                                                                         \
		.decoder =                                                                         \
			{                                                                          \
				.mode = DT_INST_ENUM_IDX(n, encoder_type),                         \
				.phase_leader = DT_INST_PROP(n, reverse_direction),                \
				.index = DT_INST_NODE_HAS_PROP(n, index_src)                       \
						 ? XMC_POSIF_QD_INDEX_GENERATION_ALWAYS            \
						 : XMC_POSIF_QD_INDEX_GENERATION_NEVER,            \
			},                                                                         \
		.index_reset = DT_INST_NODE_HAS_PROP(n, index_src),                                \
		.counts_per_revolution = DT_INST_PROP(n, counts_per_revolution),                   \
	};                                                                                         \
                                                                                                   \
	static struct xmc4xxx_qdec_data xmc4xxx_qdec_data_##n;                                     \
                                                                                                   \
	SENSOR_DEVICE_DT_INST_DEFINE(n, xmc4xxx_qdec_init, NULL, &xmc4xxx_qdec_data_##n,           \
				     &xmc4xxx_qdec_config_##n, POST_KERNEL,                        \
				     CONFIG_SENSOR_INIT_PRIORITY, &xmc4xxx_qdec_api);

DT_INST_FOREACH_STATUS_OKAY(XMC4XXX_QDEC_INIT)
