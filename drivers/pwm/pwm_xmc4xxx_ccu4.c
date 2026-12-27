/*
 * Copyright (c) 2023 SLB
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ccu4_pwm

#include <soc.h>
#include <zephyr/irq.h>
#include <zephyr/spinlock.h>
#include <zephyr/dt-bindings/pwm/pwm.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pinctrl.h>

#include <xmc_ccu4.h>
#include <xmc_scu.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pwm_xmc4xxx_ccu4, CONFIG_PWM_LOG_LEVEL);

#define NUM_SLICES 4
#define NUM_CHANNELS NUM_SLICES
#define SLICE_ADDR_FROM_MODULE(module_ptr, idx) ((uint32_t)(module_ptr) + ((idx) + 1) * 0x100)

struct pwm_xmc4xxx_ccu4_config {
	XMC_CCU4_MODULE_t *ccu4;
	const struct pinctrl_dev_config *pcfg;
	const uint8_t slice_prescaler[NUM_SLICES];
#ifdef CONFIG_PWM_CAPTURE
	bool has_capture;
	uint8_t capture_inputs[NUM_SLICES];
	void (*irq_config_func)(void);
#endif
};

#ifdef CONFIG_PWM_CAPTURE
struct pwm_xmc4xxx_ccu4_capture {
	pwm_capture_callback_handler_t callback;
	void *user_data;
	pwm_flags_t flags;
	/* The slice is set up for capture and cannot generate a PWM signal */
	bool configured;
	bool enabled;
	/* The first edge of a period, and the edge at the end of its pulse, have been seen */
	bool started;
	bool pulse_done;
	uint32_t wraps;
	uint64_t start;
	uint64_t pulse_end;
};

struct pwm_xmc4xxx_ccu4_data {
	struct k_spinlock lock;
	struct pwm_xmc4xxx_ccu4_capture capture[NUM_SLICES];
};
#endif

static void pwm_xmc4xxx_ccu4_slice_init(const struct device *dev, int slice_idx)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	XMC_CCU4_SLICE_COMPARE_CONFIG_t slice_conf = {
		.prescaler_initval = config->slice_prescaler[slice_idx]
	};

	XMC_CCU4_SLICE_CompareInit(
		(XMC_CCU4_SLICE_t *)SLICE_ADDR_FROM_MODULE(config->ccu4, slice_idx), &slice_conf);
}

static int pwm_xmc4xxx_ccu4_init(const struct device *dev)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;

	/* enables the CCU4 clock and ungates clock to CCU4x */
	XMC_CCU4_EnableModule(config->ccu4);
	XMC_CCU4_StartPrescaler(config->ccu4);

	for (int i = 0; i < NUM_SLICES; i++) {
		pwm_xmc4xxx_ccu4_slice_init(dev, i);
	}

#ifdef CONFIG_PWM_CAPTURE
	if (config->irq_config_func != NULL) {
		config->irq_config_func();
	}
#endif

	return pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
}

static int pwm_xmc4xxx_ccu4_set_cycles(const struct device *dev, uint32_t channel,
			      uint32_t period_cycles, uint32_t pulse_cycles,
			      pwm_flags_t flags)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	XMC_CCU4_SLICE_t *slice;
	int slice_idx = channel;

	if (channel >= NUM_CHANNELS) {
		return -EINVAL;
	}

	if (period_cycles == 0 || period_cycles > UINT16_MAX + 1 || pulse_cycles > UINT16_MAX) {
		return -EINVAL;
	}

	slice = (XMC_CCU4_SLICE_t *)SLICE_ADDR_FROM_MODULE(config->ccu4, slice_idx);

#ifdef CONFIG_PWM_CAPTURE
	struct pwm_xmc4xxx_ccu4_data *data = dev->data;
	struct pwm_xmc4xxx_ccu4_capture *capture = &data->capture[slice_idx];

	if (capture->enabled) {
		return -EBUSY;
	}

	if (capture->configured) {
		/* Leave the capture mode */
		XMC_CCU4_SLICE_StopClearTimer(slice);
		slice->INS = 0;
		pwm_xmc4xxx_ccu4_slice_init(dev, slice_idx);
		capture->configured = false;
	}
#endif

	slice->PRS = period_cycles - 1;
	slice->CRS = period_cycles - pulse_cycles;
	slice->PSL = flags & PWM_POLARITY_INVERTED;

	XMC_CCU4_EnableShadowTransfer(config->ccu4, BIT(slice_idx * 4));

	/* start if not already running */
	XMC_CCU4_EnableClock(config->ccu4, slice_idx);
	XMC_CCU4_SLICE_StartTimer(slice);

	return 0;
}

static int pwm_xmc4xxx_ccu4_get_cycles_per_sec(const struct device *dev, uint32_t channel,
					       uint64_t *cycles)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	int slice_idx = channel;

	if (channel >= NUM_SLICES) {
		return -EINVAL;
	}

	*cycles = XMC_SCU_CLOCK_GetCcuClockFrequency() >> config->slice_prescaler[slice_idx];

	return 0;
}

#ifdef CONFIG_PWM_CAPTURE
/* Event 0 is the edge at the start of a pulse, event 1 the edge at its end */
#define CAPTURE_START_REG 3
#define CAPTURE_END_REG   1

#define CAPTURE_EVENTS                                                                             \
	(BIT(XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH) | BIT(XMC_CCU4_SLICE_IRQ_ID_EVENT0) |             \
	 BIT(XMC_CCU4_SLICE_IRQ_ID_EVENT1))

static int pwm_xmc4xxx_ccu4_configure_capture(const struct device *dev, uint32_t channel,
					      pwm_flags_t flags, pwm_capture_callback_handler_t cb,
					      void *user_data)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	struct pwm_xmc4xxx_ccu4_data *data = dev->data;
	struct pwm_xmc4xxx_ccu4_capture *capture;
	XMC_CCU4_SLICE_t *slice;
	bool inverted = (flags & PWM_POLARITY_MASK) == PWM_POLARITY_INVERTED;
	XMC_CCU4_SLICE_CAPTURE_CONFIG_t capture_conf = {
		.timer_clear_mode = XMC_CCU4_SLICE_TIMER_CLEAR_MODE_NEVER,
		.ignore_full_flag = 1,
	};
	XMC_CCU4_SLICE_EVENT_CONFIG_t event_conf = {
		.duration = XMC_CCU4_SLICE_EVENT_FILTER_DISABLED,
	};

	if (channel >= NUM_CHANNELS || (flags & PWM_CAPTURE_TYPE_MASK) == 0) {
		return -EINVAL;
	}

	if (!config->has_capture) {
		LOG_ERR("The capture-inputs property is not set");
		return -ENOTSUP;
	}

	capture = &data->capture[channel];
	if (capture->enabled) {
		return -EBUSY;
	}

	slice = (XMC_CCU4_SLICE_t *)SLICE_ADDR_FROM_MODULE(config->ccu4, channel);
	capture_conf.prescaler_initval = config->slice_prescaler[channel];
	event_conf.mapped_input = config->capture_inputs[channel];

	XMC_CCU4_SLICE_StopClearTimer(slice);
	XMC_CCU4_SLICE_DisableMultipleEvents(slice, CAPTURE_EVENTS);
	XMC_CCU4_SLICE_CaptureInit(slice, &capture_conf);
	XMC_CCU4_SLICE_SetTimerPeriodMatch(slice, UINT16_MAX);
	XMC_CCU4_EnableShadowTransfer(config->ccu4, BIT(channel * 4));

	event_conf.edge = inverted ? XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_FALLING_EDGE
				   : XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_RISING_EDGE;
	XMC_CCU4_SLICE_ConfigureEvent(slice, XMC_CCU4_SLICE_EVENT_0, &event_conf);
	XMC_CCU4_SLICE_Capture1Config(slice, XMC_CCU4_SLICE_EVENT_0);

	event_conf.edge = inverted ? XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_RISING_EDGE
				   : XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_FALLING_EDGE;
	XMC_CCU4_SLICE_ConfigureEvent(slice, XMC_CCU4_SLICE_EVENT_1, &event_conf);
	XMC_CCU4_SLICE_Capture0Config(slice, XMC_CCU4_SLICE_EVENT_1);

	/* Interrupt node n is used for slice n */
	XMC_CCU4_SLICE_SetInterruptNode(slice, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH, channel);
	XMC_CCU4_SLICE_SetInterruptNode(slice, XMC_CCU4_SLICE_IRQ_ID_EVENT0, channel);
	XMC_CCU4_SLICE_SetInterruptNode(slice, XMC_CCU4_SLICE_IRQ_ID_EVENT1, channel);

	capture->callback = cb;
	capture->user_data = user_data;
	capture->flags = flags;
	capture->configured = true;

	return 0;
}

static int pwm_xmc4xxx_ccu4_enable_capture(const struct device *dev, uint32_t channel)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	struct pwm_xmc4xxx_ccu4_data *data = dev->data;
	struct pwm_xmc4xxx_ccu4_capture *capture;
	XMC_CCU4_SLICE_t *slice;
	int ret = 0;

	if (channel >= NUM_CHANNELS) {
		return -EINVAL;
	}

	capture = &data->capture[channel];
	slice = (XMC_CCU4_SLICE_t *)SLICE_ADDR_FROM_MODULE(config->ccu4, channel);

	K_SPINLOCK(&data->lock) {
		if (!capture->configured || capture->callback == NULL) {
			ret = -EINVAL;
			K_SPINLOCK_BREAK;
		}

		if (capture->enabled) {
			ret = -EBUSY;
			K_SPINLOCK_BREAK;
		}

		capture->enabled = true;
		capture->started = false;
		capture->pulse_done = false;
		capture->wraps = 0;

		XMC_CCU4_SLICE_ClearTimer(slice);
		slice->SWR = CAPTURE_EVENTS;
		XMC_CCU4_SLICE_EnableMultipleEvents(slice, CAPTURE_EVENTS);
		XMC_CCU4_EnableClock(config->ccu4, channel);
		XMC_CCU4_SLICE_StartTimer(slice);
	}

	return ret;
}

static void pwm_xmc4xxx_ccu4_stop_capture(XMC_CCU4_SLICE_t *slice,
					  struct pwm_xmc4xxx_ccu4_capture *capture)
{
	XMC_CCU4_SLICE_DisableMultipleEvents(slice, CAPTURE_EVENTS);
	XMC_CCU4_SLICE_StopTimer(slice);
	capture->enabled = false;
}

static int pwm_xmc4xxx_ccu4_disable_capture(const struct device *dev, uint32_t channel)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	struct pwm_xmc4xxx_ccu4_data *data = dev->data;

	if (channel >= NUM_CHANNELS) {
		return -EINVAL;
	}

	K_SPINLOCK(&data->lock) {
		if (data->capture[channel].enabled) {
			pwm_xmc4xxx_ccu4_stop_capture(
				(XMC_CCU4_SLICE_t *)SLICE_ADDR_FROM_MODULE(config->ccu4, channel),
				&data->capture[channel]);
		}
	}

	return 0;
}

/* Extend a captured timer value with the number of wraps. If a wrap is pending, it happened before
 * the capture of a small value and after the capture of a large one.
 */
static uint64_t pwm_xmc4xxx_ccu4_capture_time(const struct pwm_xmc4xxx_ccu4_capture *capture,
					      XMC_CCU4_SLICE_t *slice, int reg, bool wrap_pending)
{
	uint32_t value = XMC_CCU4_SLICE_GetCaptureRegisterValue(slice, reg) & CCU4_CC4_CV_CAPTV_Msk;
	uint64_t wraps = capture->wraps;

	if (wrap_pending && value <= INT16_MAX) {
		wraps++;
	}

	return (wraps << 16) + value;
}

static void pwm_xmc4xxx_ccu4_pulse_end(struct pwm_xmc4xxx_ccu4_capture *capture, uint64_t time)
{
	if (capture->started) {
		capture->pulse_end = time;
		capture->pulse_done = true;
	}
}

static void pwm_xmc4xxx_ccu4_capture_isr(const struct device *dev, uint32_t channel)
{
	const struct pwm_xmc4xxx_ccu4_config *config = dev->config;
	struct pwm_xmc4xxx_ccu4_data *data = dev->data;
	struct pwm_xmc4xxx_ccu4_capture *capture = &data->capture[channel];
	XMC_CCU4_SLICE_t *slice =
		(XMC_CCU4_SLICE_t *)SLICE_ADDR_FROM_MODULE(config->ccu4, channel);
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t events = slice->INTS & CAPTURE_EVENTS;
	bool wrapped = (events & BIT(XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH)) != 0;
	bool end_first = true;
	uint64_t start = 0;
	uint64_t end = 0;
	uint64_t period = 0;
	uint64_t pulse = 0;
	bool done = false;

	slice->SWR = events;

	if (!capture->enabled) {
		k_spin_unlock(&data->lock, key);
		return;
	}

	if ((events & BIT(XMC_CCU4_SLICE_IRQ_ID_EVENT0)) != 0) {
		start = pwm_xmc4xxx_ccu4_capture_time(capture, slice, CAPTURE_START_REG, wrapped);
	}

	if ((events & BIT(XMC_CCU4_SLICE_IRQ_ID_EVENT1)) != 0) {
		end = pwm_xmc4xxx_ccu4_capture_time(capture, slice, CAPTURE_END_REG, wrapped);
		/* If both edges are pending, handle them in the order they happened */
		end_first = (events & BIT(XMC_CCU4_SLICE_IRQ_ID_EVENT0)) == 0 || end < start;
		if (end_first) {
			pwm_xmc4xxx_ccu4_pulse_end(capture, end);
		}
	}

	if ((events & BIT(XMC_CCU4_SLICE_IRQ_ID_EVENT0)) != 0) {
		if (capture->started && capture->pulse_done) {
			period = start - capture->start;
			pulse = capture->pulse_end - capture->start;
			done = true;
		}
		capture->started = true;
		capture->pulse_done = false;
		capture->start = start;
	}

	if (!end_first) {
		pwm_xmc4xxx_ccu4_pulse_end(capture, end);
	}

	if (wrapped) {
		capture->wraps++;
	}

	if (done && (capture->flags & PWM_CAPTURE_MODE_MASK) == PWM_CAPTURE_MODE_SINGLE) {
		pwm_xmc4xxx_ccu4_stop_capture(slice, capture);
	}

	k_spin_unlock(&data->lock, key);

	if (done) {
		capture->callback(dev, channel,
				  (capture->flags & PWM_CAPTURE_TYPE_PERIOD) != 0 ? period : 0,
				  (capture->flags & PWM_CAPTURE_TYPE_PULSE) != 0 ? pulse : 0,
				  period > UINT32_MAX ? -ERANGE : 0, capture->user_data);
	}
}

#define PWM_XMC4XXX_CCU4_CAPTURE_ISR(channel, _)                                                   \
	static void pwm_xmc4xxx_ccu4_capture_isr_##channel(const struct device *dev)               \
	{                                                                                          \
		pwm_xmc4xxx_ccu4_capture_isr(dev, channel);                                        \
	}

LISTIFY(4, PWM_XMC4XXX_CCU4_CAPTURE_ISR, (;))
#endif /* CONFIG_PWM_CAPTURE */

static DEVICE_API(pwm, pwm_xmc4xxx_ccu4_driver_api) = {
	.set_cycles = pwm_xmc4xxx_ccu4_set_cycles,
	.get_cycles_per_sec = pwm_xmc4xxx_ccu4_get_cycles_per_sec,
#ifdef CONFIG_PWM_CAPTURE
	.configure_capture = pwm_xmc4xxx_ccu4_configure_capture,
	.enable_capture = pwm_xmc4xxx_ccu4_enable_capture,
	.disable_capture = pwm_xmc4xxx_ccu4_disable_capture,
#endif
};

#ifdef CONFIG_PWM_CAPTURE
#define PWM_XMC4XXX_CCU4_HAS_CAPTURE(n) DT_INST_NODE_HAS_PROP(n, capture_inputs)

#define PWM_XMC4XXX_CCU4_CAPTURE_INPUT(node_id, prop, idx) DT_ENUM_IDX_BY_IDX(node_id, prop, idx)

#define PWM_XMC4XXX_CCU4_IRQ(idx, n)                                                               \
	IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, idx, irq), DT_INST_IRQ_BY_IDX(n, idx, priority),         \
		    pwm_xmc4xxx_ccu4_capture_isr_##idx, DEVICE_DT_INST_GET(n), 0);                 \
	irq_enable(DT_INST_IRQ_BY_IDX(n, idx, irq))

#define PWM_XMC4XXX_CCU4_IRQ_CONFIG(n)                                                             \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, capture_inputs) == NUM_SLICES,                            \
		     "capture-inputs needs one entry for each slice");                             \
	static void pwm_xmc4xxx_ccu4_irq_config_##n(void)                                          \
	{                                                                                          \
		LISTIFY(4, PWM_XMC4XXX_CCU4_IRQ, (;), n);                                          \
	}

#define PWM_XMC4XXX_CCU4_CAPTURE_DEFINE(n)                                                         \
	IF_ENABLED(PWM_XMC4XXX_CCU4_HAS_CAPTURE(n), (PWM_XMC4XXX_CCU4_IRQ_CONFIG(n)))              \
	static struct pwm_xmc4xxx_ccu4_data pwm_xmc4xxx_ccu4_data_##n;

#define PWM_XMC4XXX_CCU4_CAPTURE_CONFIG(n)                                                         \
	IF_ENABLED(PWM_XMC4XXX_CCU4_HAS_CAPTURE(n), (                                              \
		.has_capture = true,                                                               \
		.capture_inputs = {DT_INST_FOREACH_PROP_ELEM_SEP(n, capture_inputs,                \
						PWM_XMC4XXX_CCU4_CAPTURE_INPUT, (,))},             \
		.irq_config_func = pwm_xmc4xxx_ccu4_irq_config_##n,))

#define PWM_XMC4XXX_CCU4_DATA(n) &pwm_xmc4xxx_ccu4_data_##n
#else
#define PWM_XMC4XXX_CCU4_CAPTURE_DEFINE(n)
#define PWM_XMC4XXX_CCU4_CAPTURE_CONFIG(n)
#define PWM_XMC4XXX_CCU4_DATA(n) NULL
#endif /* CONFIG_PWM_CAPTURE */

#define PWM_XMC4XXX_CCU4_INIT(n)                                                           \
PINCTRL_DT_INST_DEFINE(n);                                                                 \
PWM_XMC4XXX_CCU4_CAPTURE_DEFINE(n)                                                         \
											   \
static const struct pwm_xmc4xxx_ccu4_config config##n = {                                  \
	.ccu4 = (CCU4_GLOBAL_TypeDef *)DT_INST_REG_ADDR(n),                                \
	.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
	.slice_prescaler = DT_INST_PROP(n, slice_prescaler),                               \
	PWM_XMC4XXX_CCU4_CAPTURE_CONFIG(n)};                                               \
											   \
DEVICE_DT_INST_DEFINE(n, pwm_xmc4xxx_ccu4_init, NULL, PWM_XMC4XXX_CCU4_DATA(n), &config##n,\
		      POST_KERNEL, CONFIG_PWM_INIT_PRIORITY, &pwm_xmc4xxx_ccu4_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PWM_XMC4XXX_CCU4_INIT)
