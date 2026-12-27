/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ledts_touch

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <xmc_ledts.h>

LOG_MODULE_REGISTER(input_xmc4xxx_ledts, CONFIG_INPUT_LOG_LEVEL);

#define PAD_MAX 8

/* Number of measurements for the first baseline */
#define START_SHIFT 3
#define START_COUNT BIT(START_SHIFT)

/* The baseline moves by 1/256 of the difference with each measurement */
#define BASELINE_SHIFT 8

/* Number of measurements between two debug messages of a pad */
#define DEBUG_INTERVAL 256

struct input_xmc4xxx_pad {
	uint16_t code;
	uint16_t threshold;
	uint8_t input;
	uint8_t compare;
};

struct input_xmc4xxx_pad_state {
	/* In 1/BIT(BASELINE_SHIFT) */
	uint32_t baseline;
	uint32_t measurements;
	uint32_t press_time;
	uint8_t debounce;
	bool pressed;
};

struct input_xmc4xxx_config {
	XMC_LEDTS_t *ledts;
	const struct device *parent;
	const struct input_xmc4xxx_pad *pads;
	void (*irq_config)(void);
	uint8_t pad_count;
	uint8_t debounce;
	uint32_t max_touch_ms;
};

struct input_xmc4xxx_data {
	struct input_xmc4xxx_pad_state pads[PAD_MAX];
};

static void input_xmc4xxx_update(const struct device *dev, const struct input_xmc4xxx_pad *pad,
				 struct input_xmc4xxx_pad_state *state, uint32_t count)
{
	const struct input_xmc4xxx_config *config = dev->config;
	uint32_t baseline, limit;
	bool pressed;

	count <<= BASELINE_SHIFT;
	state->measurements++;

	if (state->measurements <= START_COUNT) {
		state->baseline += count >> START_SHIFT;
		return;
	}

	baseline = state->baseline;

	if (state->measurements % DEBUG_INTERVAL == 0) {
		LOG_DBG("TSIN%u: count %u, baseline %u", pad->input, count >> BASELINE_SHIFT,
			baseline >> BASELINE_SHIFT);
	}

	limit = (uint32_t)((uint64_t)baseline * pad->threshold / 1000);
	if (state->pressed) {
		limit /= 2;
	}

	pressed = count < baseline && baseline - count >= limit;

	if (state->pressed && config->max_touch_ms > 0 &&
	    k_uptime_get_32() - state->press_time >= config->max_touch_ms) {
		/* It is not a finger, use this count as the new baseline */
		state->baseline = count;
		pressed = false;
		state->debounce = config->debounce;
	}

	if (pressed != state->pressed) {
		state->debounce = MIN(state->debounce + 1, config->debounce);
		if (state->debounce < config->debounce) {
			return;
		}

		/* If the queue is full, try again after the next measurement */
		if (input_report(dev, INPUT_EV_KEY, pad->code, pressed, K_NO_WAIT) == 0) {
			state->pressed = pressed;
			state->press_time = k_uptime_get_32();
			state->debounce = 0;
		}

		return;
	}

	state->debounce = 0;

	if (pressed) {
		return;
	}

	if (count > baseline && count - baseline >= limit) {
		/* The pad was touched while the driver measured the baseline */
		state->baseline = count;
	} else if (count > baseline) {
		state->baseline += (count - baseline) >> BASELINE_SHIFT;
	} else {
		state->baseline -= (baseline - count) >> BASELINE_SHIFT;
	}
}

static void input_xmc4xxx_isr(const struct device *dev)
{
	const struct input_xmc4xxx_config *config = dev->config;
	struct input_xmc4xxx_data *data = dev->data;
	uint32_t input, count, fnctl;
	bool overflow;

	XMC_LEDTS_ClearInterruptFlag(config->ledts, XMC_LEDTS_INTERRUPT_FLAG_TIMEFRAME);

	count = XMC_LEDTS_ReadTSVAL(config->ledts);
	overflow = (config->ledts->EVFR & LEDTS_EVFR_TSCTROVF_Msk) != 0;
	fnctl = config->ledts->FNCTL;
	input = FIELD_GET(LEDTS_FNCTL_PADT_Msk, fnctl);

	/*
	 * The hardware selects the next input one time slice after this interrupt. If the previous
	 * slice was not the one of the touch pads, the interrupt is too late and it is not known
	 * which input the count belongs to.
	 */
	if (FIELD_GET(LEDTS_FNCTL_FNCOL_Msk, fnctl) != XMC_LEDTS_LED_COLUMN_A) {
		return;
	}

	for (uint8_t i = 0; i < config->pad_count; i++) {
		if (config->pads[i].input != input) {
			continue;
		}

		if (overflow) {
			LOG_WRN_ONCE("TSIN%u: too many oscillations, use a shorter time slice, "
				     "window or accumulation",
				     input);
		} else {
			input_xmc4xxx_update(dev, &config->pads[i], &data->pads[i], count);
		}
	}
}

static int input_xmc4xxx_init(const struct device *dev)
{
	const struct input_xmc4xxx_config *config = dev->config;

	if (!device_is_ready(config->parent)) {
		return -ENODEV;
	}

	for (uint8_t i = 0; i < config->pad_count; i++) {
		XMC_LEDTS_SetOscillationWindow(config->ledts,
					       (XMC_LEDTS_NUMBER_TS_INPUT_t)config->pads[i].input,
					       config->pads[i].compare);
	}

	XMC_LEDTS_ClearInterruptFlag(config->ledts, XMC_LEDTS_INTERRUPT_FLAG_TIMEFRAME);
	XMC_LEDTS_EnableInterrupt(config->ledts, XMC_LEDTS_INTERRUPT_TIMEFRAME);
	config->irq_config();

	return 0;
}

#define PAD_ENTRY(node)                                                                            \
	{                                                                                          \
		.code = DT_PROP(node, zephyr_code),                                                \
		.threshold = DT_PROP(node, threshold),                                             \
		.input = DT_REG_ADDR(node),                                                        \
		.compare = 256 - DT_PROP(node, oscillation_window),                                \
	}

#define INPUT_XMC4XXX_INIT(inst)                                                                   \
	static const struct input_xmc4xxx_pad pads_##inst[] = {                                    \
		DT_INST_FOREACH_CHILD_STATUS_OKAY_SEP(inst, PAD_ENTRY, (, ))};                     \
                                                                                                   \
	static void irq_config_##inst(void)                                                        \
	{                                                                                          \
		IRQ_CONNECT(DT_IRQN(DT_INST_PARENT(inst)), DT_IRQ(DT_INST_PARENT(inst), priority), \
			    input_xmc4xxx_isr, DEVICE_DT_INST_GET(inst), 0);                       \
		irq_enable(DT_IRQN(DT_INST_PARENT(inst)));                                         \
	}                                                                                          \
                                                                                                   \
	static const struct input_xmc4xxx_config config_##inst = {                                 \
		.ledts = (XMC_LEDTS_t *)DT_REG_ADDR(DT_INST_PARENT(inst)),                         \
		.parent = DEVICE_DT_GET(DT_INST_PARENT(inst)),                                     \
		.pads = pads_##inst,                                                               \
		.irq_config = irq_config_##inst,                                                   \
		.pad_count = ARRAY_SIZE(pads_##inst),                                              \
		.debounce = DT_INST_PROP(inst, debounce_scans),                                    \
		.max_touch_ms = DT_INST_PROP(inst, max_touch_ms),                                  \
	};                                                                                         \
                                                                                                   \
	BUILD_ASSERT(ARRAY_SIZE(pads_##inst) <= PAD_MAX);                                          \
                                                                                                   \
	static struct input_xmc4xxx_data data_##inst;                                              \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, input_xmc4xxx_init, NULL, &data_##inst, &config_##inst,        \
			      POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(INPUT_XMC4XXX_INIT)
