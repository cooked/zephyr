/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Counter driver for the CCU4 module of the Infineon XMC4xxx series.
 *
 * Slices 0 and 1 are concatenated and form the counter. The low slice wraps at its own period, so
 * a top value has to be a product of the two slice periods.
 *
 * Writes to the compare registers of a running slice only take effect at its next period match,
 * which is too late for an alarm. For this reason, slices 2 and 3 are used as single shot timers,
 * one for each alarm channel. They run from the same prescaler as the counter.
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ccu4_counter

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#include <xmc_ccu4.h>
#include <xmc_scu.h>

LOG_MODULE_REGISTER(counter_xmc4xxx_ccu4, CONFIG_COUNTER_LOG_LEVEL);

#define SLICE_LOW         0
#define SLICE_HIGH        1
#define SLICE_ALARM(chan) (2 + (chan))
#define NUM_ALARMS        2
#define SLICE_MAX_PERIOD  65536U

#define COUNTER_SLICES_SHADOW (XMC_CCU4_SHADOW_TRANSFER_SLICE_0 | XMC_CCU4_SHADOW_TRANSFER_SLICE_1)

struct counter_xmc4xxx_config {
	struct counter_config_info info;
	XMC_CCU4_MODULE_t *ccu4;
	uint8_t prescaler;
	void (*irq_config_func)(void);
};

struct counter_xmc4xxx_alarm {
	counter_alarm_callback_t callback;
	void *user_data;
	/* Ticks from the counter value "last" to the alarm */
	uint32_t remaining;
	uint32_t last;
	/* Set if the single shot timer runs up to the alarm */
	bool final;
};

struct counter_xmc4xxx_data {
	struct k_spinlock lock;
	struct counter_xmc4xxx_alarm alarms[NUM_ALARMS];
	counter_top_callback_t top_callback;
	void *top_user_data;
	uint32_t top;
	uint32_t guard_period;
	/* Periods of the slices in ticks and in periods of the low slice: low * high = top + 1 */
	uint32_t period_low;
	uint32_t period_high;
};

static XMC_CCU4_SLICE_t *counter_xmc4xxx_slice(const struct device *dev, int idx)
{
	const struct counter_xmc4xxx_config *config = dev->config;

	return (XMC_CCU4_SLICE_t *)((uintptr_t)config->ccu4 + (idx + 1) * 0x100);
}

/* Ticks from one counter value to another, passing the top value if necessary */
static uint32_t counter_xmc4xxx_ticks_between(const struct device *dev, uint32_t from, uint32_t to)
{
	const struct counter_xmc4xxx_data *data = dev->data;

	return (to >= from) ? to - from : to + (data->top - from) + 1U;
}

static uint32_t counter_xmc4xxx_read(const struct device *dev)
{
	const struct counter_xmc4xxx_data *data = dev->data;
	XMC_CCU4_SLICE_t *slice_low = counter_xmc4xxx_slice(dev, SLICE_LOW);
	XMC_CCU4_SLICE_t *slice_high = counter_xmc4xxx_slice(dev, SLICE_HIGH);
	uint32_t low_before;
	uint32_t low;
	uint32_t high;

	/* The slices cannot be read at the same time: repeat if the low slice wraps meanwhile.
	 * The first read of the final value only adds distance to the read of the high slice, in
	 * case the high slice advances a few cycles before the low slice wraps.
	 */
	do {
		low_before = XMC_CCU4_SLICE_GetTimerValue(slice_low);
		high = XMC_CCU4_SLICE_GetTimerValue(slice_high);
		(void)XMC_CCU4_SLICE_GetTimerValue(slice_low);
		low = XMC_CCU4_SLICE_GetTimerValue(slice_low);
	} while (low < low_before);

	return high * data->period_low + low;
}

static bool counter_xmc4xxx_is_running(const struct device *dev)
{
	return XMC_CCU4_SLICE_IsTimerRunning(counter_xmc4xxx_slice(dev, SLICE_LOW));
}

static void counter_xmc4xxx_run(const struct device *dev)
{
	XMC_CCU4_SLICE_StartTimer(counter_xmc4xxx_slice(dev, SLICE_HIGH));
	XMC_CCU4_SLICE_StartTimer(counter_xmc4xxx_slice(dev, SLICE_LOW));
}

static void counter_xmc4xxx_halt(const struct device *dev)
{
	XMC_CCU4_SLICE_StopTimer(counter_xmc4xxx_slice(dev, SLICE_LOW));
	XMC_CCU4_SLICE_StopTimer(counter_xmc4xxx_slice(dev, SLICE_HIGH));
}

/* The counter must be halted */
static void counter_xmc4xxx_write(const struct device *dev, uint32_t value)
{
	const struct counter_xmc4xxx_data *data = dev->data;

	XMC_CCU4_SLICE_SetTimerValue(counter_xmc4xxx_slice(dev, SLICE_LOW),
				     value % data->period_low);
	XMC_CCU4_SLICE_SetTimerValue(counter_xmc4xxx_slice(dev, SLICE_HIGH),
				     value / data->period_low);
}

static int counter_xmc4xxx_start(const struct device *dev)
{
	counter_xmc4xxx_run(dev);

	return 0;
}

static void counter_xmc4xxx_alarm_stop(const struct device *dev, uint8_t chan)
{
	XMC_CCU4_SLICE_t *slice = counter_xmc4xxx_slice(dev, SLICE_ALARM(chan));

	XMC_CCU4_SLICE_DisableEvent(slice, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
	XMC_CCU4_SLICE_StopClearTimer(slice);
	XMC_CCU4_SLICE_ClearEvent(slice, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
}

static int counter_xmc4xxx_stop(const struct device *dev)
{
	struct counter_xmc4xxx_data *data = dev->data;

	K_SPINLOCK(&data->lock) {
		counter_xmc4xxx_halt(dev);
		for (int i = 0; i < NUM_ALARMS; i++) {
			counter_xmc4xxx_alarm_stop(dev, i);
			data->alarms[i].callback = NULL;
		}
	}

	return 0;
}

static int counter_xmc4xxx_get_value(const struct device *dev, uint32_t *ticks)
{
	struct counter_xmc4xxx_data *data = dev->data;

	K_SPINLOCK(&data->lock) {
		*ticks = counter_xmc4xxx_read(dev);
	}

	return 0;
}

static bool counter_xmc4xxx_has_alarm(const struct counter_xmc4xxx_data *data)
{
	ARRAY_FOR_EACH_PTR(data->alarms, alarm) {
		if (alarm->callback != NULL) {
			return true;
		}
	}

	return false;
}

static int counter_xmc4xxx_set_value(const struct device *dev, uint32_t ticks)
{
	struct counter_xmc4xxx_data *data = dev->data;
	int ret = 0;

	K_SPINLOCK(&data->lock) {
		bool running = counter_xmc4xxx_is_running(dev);

		if (ticks > data->top) {
			ret = -EINVAL;
			K_SPINLOCK_BREAK;
		}

		if (counter_xmc4xxx_has_alarm(data)) {
			ret = -EBUSY;
			K_SPINLOCK_BREAK;
		}

		counter_xmc4xxx_halt(dev);
		counter_xmc4xxx_write(dev, ticks);
		if (running) {
			counter_xmc4xxx_run(dev);
		}
	}

	return ret;
}

static int counter_xmc4xxx_reset(const struct device *dev)
{
	return counter_xmc4xxx_set_value(dev, 0);
}

/* Start the single shot timer for the next part of the time to the alarm */
static void counter_xmc4xxx_alarm_arm(const struct device *dev, uint8_t chan)
{
	const struct counter_xmc4xxx_config *config = dev->config;
	struct counter_xmc4xxx_data *data = dev->data;
	struct counter_xmc4xxx_alarm *alarm = &data->alarms[chan];
	XMC_CCU4_SLICE_t *slice = counter_xmc4xxx_slice(dev, SLICE_ALARM(chan));
	uint32_t ticks = MIN(alarm->remaining, SLICE_MAX_PERIOD);

	alarm->final = (ticks == alarm->remaining);

	counter_xmc4xxx_alarm_stop(dev, chan);
	/* The shadow transfer is immediate as the slice is stopped. The shortest period is 2. */
	XMC_CCU4_SLICE_SetTimerPeriodMatch(slice, MAX(ticks, 2U) - 1U);
	XMC_CCU4_EnableShadowTransfer(config->ccu4, BIT(SLICE_ALARM(chan) * 4));
	XMC_CCU4_SLICE_EnableEvent(slice, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
	if (alarm->remaining == 0) {
		XMC_CCU4_SLICE_SetEvent(slice, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
	} else {
		XMC_CCU4_SLICE_StartTimer(slice);
	}
}

static int counter_xmc4xxx_set_alarm(const struct device *dev, uint8_t chan,
				     const struct counter_alarm_cfg *alarm_cfg)
{
	struct counter_xmc4xxx_data *data = dev->data;
	struct counter_xmc4xxx_alarm *alarm = &data->alarms[chan];
	int ret = 0;

	K_SPINLOCK(&data->lock) {
		uint32_t now;

		if (alarm_cfg->ticks > data->top) {
			ret = -EINVAL;
			K_SPINLOCK_BREAK;
		}

		if (alarm->callback != NULL) {
			ret = -EBUSY;
			K_SPINLOCK_BREAK;
		}

		now = counter_xmc4xxx_read(dev);
		alarm->remaining = alarm_cfg->ticks;

		if ((alarm_cfg->flags & COUNTER_ALARM_CFG_ABSOLUTE) != 0) {
			alarm->remaining = counter_xmc4xxx_ticks_between(dev, now, alarm_cfg->ticks);
			if (alarm->remaining > data->top - data->guard_period) {
				ret = -ETIME;
				if ((alarm_cfg->flags & COUNTER_ALARM_CFG_EXPIRE_WHEN_LATE) == 0) {
					K_SPINLOCK_BREAK;
				}
				alarm->remaining = 0;
			}
		}

		alarm->callback = alarm_cfg->callback;
		alarm->user_data = alarm_cfg->user_data;
		alarm->last = now;
		counter_xmc4xxx_alarm_arm(dev, chan);
	}

	return ret;
}

static int counter_xmc4xxx_cancel_alarm(const struct device *dev, uint8_t chan)
{
	struct counter_xmc4xxx_data *data = dev->data;

	K_SPINLOCK(&data->lock) {
		counter_xmc4xxx_alarm_stop(dev, chan);
		data->alarms[chan].callback = NULL;
	}

	return 0;
}

/* Split a top value into the periods of the two slices, with the low one as long as possible */
static int counter_xmc4xxx_find_periods(uint32_t top, uint32_t *low, uint32_t *high)
{
	uint64_t period = (uint64_t)top + 1U;

	for (uint64_t div = DIV_ROUND_UP(period, SLICE_MAX_PERIOD); div * div <= period || div == 1;
	     div++) {
		if (period % div == 0) {
			*high = div;
			*low = period / div;
			return 0;
		}
	}

	return -ENOTSUP;
}

static void counter_xmc4xxx_apply_periods(const struct device *dev)
{
	const struct counter_xmc4xxx_config *config = dev->config;
	const struct counter_xmc4xxx_data *data = dev->data;

	XMC_CCU4_SLICE_SetTimerPeriodMatch(counter_xmc4xxx_slice(dev, SLICE_LOW),
					   data->period_low - 1U);
	XMC_CCU4_SLICE_SetTimerPeriodMatch(counter_xmc4xxx_slice(dev, SLICE_HIGH),
					   data->period_high - 1U);
	XMC_CCU4_EnableShadowTransfer(config->ccu4, COUNTER_SLICES_SHADOW);
}

static int counter_xmc4xxx_set_top_value(const struct device *dev, const struct counter_top_cfg *cfg)
{
	struct counter_xmc4xxx_data *data = dev->data;
	XMC_CCU4_SLICE_t *slice_low = counter_xmc4xxx_slice(dev, SLICE_LOW);
	uint32_t period_low;
	uint32_t period_high;
	int ret;

	if (cfg->ticks == 0) {
		return -EINVAL;
	}

	ret = counter_xmc4xxx_find_periods(cfg->ticks, &period_low, &period_high);
	if (ret < 0) {
		LOG_ERR("%u + 1 cannot be split into two 16 bit periods", cfg->ticks);
		return ret;
	}

	K_SPINLOCK(&data->lock) {
		bool running = counter_xmc4xxx_is_running(dev);
		bool keep = (cfg->flags & COUNTER_TOP_CFG_DONT_RESET) != 0;
		uint32_t value;

		if (counter_xmc4xxx_has_alarm(data)) {
			ret = -EBUSY;
			K_SPINLOCK_BREAK;
		}

		XMC_CCU4_SLICE_DisableEvent(slice_low, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);

		if (!keep || cfg->ticks != data->top) {
			counter_xmc4xxx_halt(dev);
			value = keep ? counter_xmc4xxx_read(dev) : 0;

			data->top = cfg->ticks;
			data->period_low = period_low;
			data->period_high = period_high;
			counter_xmc4xxx_apply_periods(dev);

			if (value > data->top) {
				ret = -ETIME;
				value = (cfg->flags & COUNTER_TOP_CFG_RESET_WHEN_LATE) != 0
						? 0
						: value % (data->top + 1U);
			}
			counter_xmc4xxx_write(dev, value);
			if (running) {
				counter_xmc4xxx_run(dev);
			}
		}

		data->top_callback = cfg->callback;
		data->top_user_data = cfg->user_data;
		if (cfg->callback != NULL) {
			XMC_CCU4_SLICE_ClearEvent(slice_low, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
			XMC_CCU4_SLICE_EnableEvent(slice_low, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
		}
	}

	return ret;
}

static uint32_t counter_xmc4xxx_get_top_value(const struct device *dev)
{
	const struct counter_xmc4xxx_data *data = dev->data;

	return data->top;
}

static uint32_t counter_xmc4xxx_get_pending_int(const struct device *dev)
{
	const struct counter_xmc4xxx_data *data = dev->data;

	if (data->top_callback != NULL &&
	    XMC_CCU4_SLICE_GetEvent(counter_xmc4xxx_slice(dev, SLICE_LOW),
				    XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH) &&
	    XMC_CCU4_SLICE_GetTimerValue(counter_xmc4xxx_slice(dev, SLICE_HIGH)) == 0) {
		return 1;
	}

	for (int i = 0; i < NUM_ALARMS; i++) {
		if (data->alarms[i].callback != NULL &&
		    XMC_CCU4_SLICE_GetEvent(counter_xmc4xxx_slice(dev, SLICE_ALARM(i)),
					    XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH)) {
			return 1;
		}
	}

	return 0;
}

static uint32_t counter_xmc4xxx_get_guard_period(const struct device *dev, uint32_t flags)
{
	const struct counter_xmc4xxx_data *data = dev->data;

	ARG_UNUSED(flags);

	return data->guard_period;
}

static int counter_xmc4xxx_set_guard_period(const struct device *dev, uint32_t ticks,
					    uint32_t flags)
{
	struct counter_xmc4xxx_data *data = dev->data;

	ARG_UNUSED(flags);

	if (ticks >= data->top) {
		return -EINVAL;
	}

	data->guard_period = ticks;

	return 0;
}

static uint32_t counter_xmc4xxx_get_freq(const struct device *dev)
{
	const struct counter_xmc4xxx_config *config = dev->config;

	return XMC_SCU_CLOCK_GetCcuClockFrequency() >> config->prescaler;
}

static void counter_xmc4xxx_top_isr(const struct device *dev)
{
	struct counter_xmc4xxx_data *data = dev->data;
	counter_top_callback_t callback;

	XMC_CCU4_SLICE_ClearEvent(counter_xmc4xxx_slice(dev, SLICE_LOW),
				  XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);

	/* The low slice has wrapped. The counter has wrapped if the high slice did as well. */
	if (data->period_high > 1U &&
	    XMC_CCU4_SLICE_GetTimerValue(counter_xmc4xxx_slice(dev, SLICE_HIGH)) != 0) {
		return;
	}

	callback = data->top_callback;
	if (callback != NULL) {
		callback(dev, data->top_user_data);
	}
}

static void counter_xmc4xxx_alarm_isr(const struct device *dev, uint8_t chan)
{
	struct counter_xmc4xxx_data *data = dev->data;
	struct counter_xmc4xxx_alarm *alarm = &data->alarms[chan];
	counter_alarm_callback_t callback = NULL;
	void *user_data = NULL;
	uint32_t now = 0;

	K_SPINLOCK(&data->lock) {
		uint32_t elapsed;

		if (alarm->callback == NULL) {
			counter_xmc4xxx_alarm_stop(dev, chan);
			K_SPINLOCK_BREAK;
		}

		now = counter_xmc4xxx_read(dev);

		if (!alarm->final) {
			elapsed = counter_xmc4xxx_ticks_between(dev, alarm->last, now);
			if (elapsed < alarm->remaining) {
				alarm->remaining -= elapsed;
				alarm->last = now;
				counter_xmc4xxx_alarm_arm(dev, chan);
				K_SPINLOCK_BREAK;
			}
		}

		counter_xmc4xxx_alarm_stop(dev, chan);
		callback = alarm->callback;
		user_data = alarm->user_data;
		alarm->callback = NULL;
	}

	if (callback != NULL) {
		callback(dev, chan, now, user_data);
	}
}

static void counter_xmc4xxx_alarm0_isr(const struct device *dev)
{
	counter_xmc4xxx_alarm_isr(dev, 0);
}

static void counter_xmc4xxx_alarm1_isr(const struct device *dev)
{
	counter_xmc4xxx_alarm_isr(dev, 1);
}

static int counter_xmc4xxx_init(const struct device *dev)
{
	const struct counter_xmc4xxx_config *config = dev->config;
	struct counter_xmc4xxx_data *data = dev->data;
	const XMC_CCU4_SLICE_COMPARE_CONFIG_t low = {
		.prescaler_initval = config->prescaler,
	};
	/* With a different prescaler, the high slice would not advance together with the wrap of
	 * the low slice.
	 */
	const XMC_CCU4_SLICE_COMPARE_CONFIG_t high = {
		.prescaler_initval = config->prescaler,
		.timer_concatenation = 1,
	};
	const XMC_CCU4_SLICE_COMPARE_CONFIG_t alarm = {
		.prescaler_initval = config->prescaler,
		.monoshot = XMC_CCU4_SLICE_TIMER_REPEAT_MODE_SINGLE,
	};

	XMC_CCU4_EnableModule(config->ccu4);
	XMC_CCU4_StartPrescaler(config->ccu4);

	XMC_CCU4_SLICE_CompareInit(counter_xmc4xxx_slice(dev, SLICE_LOW), &low);
	XMC_CCU4_SLICE_CompareInit(counter_xmc4xxx_slice(dev, SLICE_HIGH), &high);
	XMC_CCU4_SLICE_SetInterruptNode(counter_xmc4xxx_slice(dev, SLICE_LOW),
					XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH,
					XMC_CCU4_SLICE_SR_ID_0);
	for (int i = 0; i < NUM_ALARMS; i++) {
		XMC_CCU4_SLICE_CompareInit(counter_xmc4xxx_slice(dev, SLICE_ALARM(i)), &alarm);
		XMC_CCU4_SLICE_SetInterruptNode(
			counter_xmc4xxx_slice(dev, SLICE_ALARM(i)),
			XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH,
			(XMC_CCU4_SLICE_SR_ID_t)(XMC_CCU4_SLICE_SR_ID_1 + i));
	}
	XMC_CCU4_EnableMultipleClocks(config->ccu4, BIT_MASK(4));

	data->top = config->info.max_top_value;
	data->period_low = SLICE_MAX_PERIOD;
	data->period_high = SLICE_MAX_PERIOD;
	counter_xmc4xxx_apply_periods(dev);

	config->irq_config_func();

	return 0;
}

static DEVICE_API(counter, counter_xmc4xxx_api) = {
	.start = counter_xmc4xxx_start,
	.stop = counter_xmc4xxx_stop,
	.get_value = counter_xmc4xxx_get_value,
	.reset = counter_xmc4xxx_reset,
	.set_value = counter_xmc4xxx_set_value,
	.set_alarm = counter_xmc4xxx_set_alarm,
	.cancel_alarm = counter_xmc4xxx_cancel_alarm,
	.set_top_value = counter_xmc4xxx_set_top_value,
	.get_pending_int = counter_xmc4xxx_get_pending_int,
	.get_top_value = counter_xmc4xxx_get_top_value,
	.get_guard_period = counter_xmc4xxx_get_guard_period,
	.set_guard_period = counter_xmc4xxx_set_guard_period,
	.get_freq = counter_xmc4xxx_get_freq,
};

#define COUNTER_XMC4XXX_IRQ(n, idx, isr)                                                           \
	IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, idx, irq), DT_INST_IRQ_BY_IDX(n, idx, priority), isr,    \
		    DEVICE_DT_INST_GET(n), 0);                                                     \
	irq_enable(DT_INST_IRQ_BY_IDX(n, idx, irq));

#define COUNTER_XMC4XXX_INIT(n)                                                                    \
	BUILD_ASSERT(IN_RANGE(DT_INST_PROP(n, prescaler), 0, 15), "prescaler is out of range");    \
                                                                                                   \
	static void counter_xmc4xxx_irq_config_##n(void)                                           \
	{                                                                                          \
		COUNTER_XMC4XXX_IRQ(n, 0, counter_xmc4xxx_top_isr);                                \
		COUNTER_XMC4XXX_IRQ(n, 1, counter_xmc4xxx_alarm0_isr);                             \
		COUNTER_XMC4XXX_IRQ(n, 2, counter_xmc4xxx_alarm1_isr);                             \
	}                                                                                          \
                                                                                                   \
	static const struct counter_xmc4xxx_config counter_xmc4xxx_config_##n = {                  \
		.info =                                                                            \
			{                                                                          \
				.max_top_value = UINT32_MAX,                                       \
				.flags = COUNTER_CONFIG_INFO_COUNT_UP,                             \
				.channels = NUM_ALARMS,                                            \
			},                                                                         \
		.ccu4 = (XMC_CCU4_MODULE_t *)DT_INST_REG_ADDR(n),                                  \
		.prescaler = DT_INST_PROP(n, prescaler),                                           \
		.irq_config_func = counter_xmc4xxx_irq_config_##n,                                 \
	};                                                                                         \
                                                                                                   \
	static struct counter_xmc4xxx_data counter_xmc4xxx_data_##n;                               \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, counter_xmc4xxx_init, NULL, &counter_xmc4xxx_data_##n,            \
			      &counter_xmc4xxx_config_##n, POST_KERNEL,                            \
			      CONFIG_COUNTER_INIT_PRIORITY, &counter_xmc4xxx_api);

DT_INST_FOREACH_STATUS_OKAY(COUNTER_XMC4XXX_INIT)
