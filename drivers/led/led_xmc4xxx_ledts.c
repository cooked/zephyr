/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ledts_led

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/led.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <xmc_ledts.h>

struct led_xmc4xxx_led {
	struct led_info info;
	uint8_t column;
	uint8_t line;
	uint8_t default_brightness;
};

struct led_xmc4xxx_config {
	XMC_LEDTS_t *ledts;
	const struct device *parent;
	const struct led_xmc4xxx_led *leds;
	uint32_t count;
	bool line_active_low;
};

struct led_xmc4xxx_data {
	struct k_spinlock lock;
	/* One bit for each LED that is on */
	uint8_t lines[8];
};

static int led_xmc4xxx_get_info(const struct device *dev, uint32_t led,
				const struct led_info **info)
{
	const struct led_xmc4xxx_config *config = dev->config;

	if (led >= config->count) {
		return -EINVAL;
	}

	*info = &config->leds[led].info;

	return 0;
}

static int led_xmc4xxx_set_brightness(const struct device *dev, uint32_t led, uint8_t value)
{
	const struct led_xmc4xxx_config *config = dev->config;
	struct led_xmc4xxx_data *data = dev->data;
	const struct led_xmc4xxx_led *pos;
	XMC_LEDTS_LED_COLUMN_t column;

	if (led >= config->count || value > LED_BRIGHTNESS_MAX) {
		return -EINVAL;
	}

	pos = &config->leds[led];
	column = (XMC_LEDTS_LED_COLUMN_t)pos->column;

	K_SPINLOCK(&data->lock) {
		uint8_t *lines = &data->lines[pos->column];

		WRITE_BIT(*lines, pos->line, value > 0);

		XMC_LEDTS_SetLEDLinePattern(config->ledts, column,
					    config->line_active_low ? ~*lines : *lines);
		if (value > 0) {
			/* The hardware takes 255 as the complete time slice */
			XMC_LEDTS_SetColumnBrightness(
				config->ledts, column,
				DIV_ROUND_CLOSEST(value * UINT8_MAX, LED_BRIGHTNESS_MAX));
		} else if (*lines == 0) {
			XMC_LEDTS_SetColumnBrightness(config->ledts, column, 0);
		}
	}

	return 0;
}

static int led_xmc4xxx_init(const struct device *dev)
{
	const struct led_xmc4xxx_config *config = dev->config;

	if (!device_is_ready(config->parent)) {
		return -ENODEV;
	}

	for (uint32_t i = 0; i < config->count; i++) {
		(void)led_xmc4xxx_set_brightness(dev, i, config->leds[i].default_brightness);
	}

	return 0;
}

static DEVICE_API(led, led_xmc4xxx_api) = {
	.get_info = led_xmc4xxx_get_info,
	.set_brightness = led_xmc4xxx_set_brightness,
};

#define HAS_TOUCH DT_HAS_COMPAT_STATUS_OKAY(infineon_xmc4xxx_ledts_touch)

/* Without touch pads, the last time slice belongs to column A */
#define COLUMN_VALID(node)                                                                         \
	(HAS_TOUCH ? DT_PROP(node, column) < DT_PROP(DT_PARENT(node), columns)                     \
		   : DT_PROP(node, column) == XMC_LEDTS_LED_COLUMN_A ||                            \
			     DT_PROP(node, column) < DT_PROP(DT_PARENT(node), columns) - 1)

#define LED_CHECK(node) BUILD_ASSERT(COLUMN_VALID(node), "The LED is in a column that is not used");

/* "keep" is the same as "off", because the unit was off before */
#define LED_DEFAULT_BRIGHTNESS(node)                                                               \
	(DT_ENUM_HAS_VALUE(node, default_state, on) ? DT_PROP(node, default_brightness) : 0)

#define LED_ENTRY(node)                                                                            \
	{                                                                                          \
		.info =                                                                            \
			{                                                                          \
				.label = DT_PROP_OR(node, label, NULL),                            \
				.index = DT_PROP_OR(node, index, DT_NODE_CHILD_IDX(node)),         \
				.num_colors = 1,                                                   \
			},                                                                         \
		.column = DT_PROP(node, column),                                                   \
		.line = DT_PROP(node, line),                                                       \
		.default_brightness = LED_DEFAULT_BRIGHTNESS(node),                                \
	}

#define LED_XMC4XXX_INIT(inst)                                                                     \
	DT_INST_FOREACH_CHILD(inst, LED_CHECK)                                                     \
                                                                                                   \
	static const struct led_xmc4xxx_led leds_##inst[] = {                                      \
		DT_INST_FOREACH_CHILD_SEP(inst, LED_ENTRY, (, ))};                                 \
                                                                                                   \
	static const struct led_xmc4xxx_config config_##inst = {                                   \
		.ledts = (XMC_LEDTS_t *)DT_REG_ADDR(DT_INST_PARENT(inst)),                         \
		.parent = DEVICE_DT_GET(DT_INST_PARENT(inst)),                                     \
		.leds = leds_##inst,                                                               \
		.count = ARRAY_SIZE(leds_##inst),                                                  \
		.line_active_low = DT_INST_PROP(inst, line_active_low),                            \
	};                                                                                         \
                                                                                                   \
	static struct led_xmc4xxx_data data_##inst;                                                \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, led_xmc4xxx_init, NULL, &data_##inst, &config_##inst,          \
			      POST_KERNEL, CONFIG_LED_INIT_PRIORITY, &led_xmc4xxx_api);

DT_INST_FOREACH_STATUS_OKAY(LED_XMC4XXX_INIT)
