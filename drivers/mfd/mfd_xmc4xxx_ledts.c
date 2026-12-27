/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ledts

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <xmc_ledts.h>

/*
 * The LED driver and the touch driver use different registers. This driver writes the shared ones,
 * most of which can only change while the clock of the time slices is off.
 */

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1, "The XMC4xxx has one LEDTS");

#define LED_NODE   DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_xmc4xxx_ledts_led)
#define TOUCH_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_xmc4xxx_ledts_touch)

#define HAS_LED   DT_HAS_COMPAT_STATUS_OKAY(infineon_xmc4xxx_ledts_led)
#define HAS_TOUCH DT_HAS_COMPAT_STATUS_OKAY(infineon_xmc4xxx_ledts_touch)

BUILD_ASSERT(HAS_LED || HAS_TOUCH, "The LEDTS needs a child node");

#if HAS_LED
#define LED_COLUMNS DT_PROP(LED_NODE, columns)
#define LED_LEVEL   DT_PROP(LED_NODE, column_active_high)

BUILD_ASSERT(!HAS_TOUCH || LED_COLUMNS <= 7, "With touch pads, the maximum is 7 LED columns");
#else
#define LED_COLUMNS 1
#define LED_LEVEL   0
#endif

/*
 * The hardware selects the next touch pad one time slice after the slice of the touch pads. With
 * fewer than two slices in between, it takes the window or the count of a neighboring pad.
 * Columns that are not used only take time.
 */
#define TOUCH_MIN_COLUMNS 2

#define LED_FNCTL                                                                                  \
	(FIELD_PREP(LEDTS_FNCTL_NR_LEDCOL_Msk,                                                     \
		    (HAS_TOUCH ? MAX(LED_COLUMNS, TOUCH_MIN_COLUMNS) : LED_COLUMNS) - 1) |         \
	 FIELD_PREP(LEDTS_FNCTL_COLLEV_Msk, LED_LEVEL))

#if HAS_TOUCH
#define PAD_REG(node) DT_REG_ADDR(node)
#define PAD_COUNT                                                                                  \
	(MAX_FROM_LIST(0, DT_FOREACH_CHILD_STATUS_OKAY_SEP(TOUCH_NODE, PAD_REG, (, ))) + 1)

#define TOUCH_FNCTL                                                                                \
	(FIELD_PREP(LEDTS_FNCTL_NR_TSIN_Msk, PAD_COUNT - 1) |                                      \
	 FIELD_PREP(LEDTS_FNCTL_ACCCNT_Msk, DT_PROP(TOUCH_NODE, accumulate) - 1) |                 \
	 FIELD_PREP(LEDTS_FNCTL_TSOEXT_Msk, DT_ENUM_IDX(TOUCH_NODE, low_extension_clocks)) |       \
	 FIELD_PREP(LEDTS_FNCTL_EPULL_Msk, DT_PROP(TOUCH_NODE, external_pull_up)) |                \
	 LEDTS_FNCTL_TSCTRR_Msk)

BUILD_ASSERT(PAD_COUNT <= 8, "The pads are TSIN0 to TSIN7");
#else
#define TOUCH_FNCTL 0
#endif

PINCTRL_DT_INST_DEFINE(0);

static int mfd_xmc4xxx_ledts_init(const struct device *dev)
{
	XMC_LEDTS_t *ledts = (XMC_LEDTS_t *)DT_INST_REG_ADDR(0);
	const XMC_LEDTS_GLOBAL_CONFIG_t global = {0};
	int ret;

	ARG_UNUSED(dev);

	/* This also turns the module on */
	if (XMC_LEDTS_InitGlobal(ledts, &global) != XMC_LEDTS_STATUS_SUCCESS) {
		return -EBUSY;
	}

	ledts->FNCTL = LED_FNCTL | TOUCH_FNCTL;
	ledts->GLOBCTL = LEDTS_GLOBCTL_LD_EN_Msk | FIELD_PREP(LEDTS_GLOBCTL_TS_EN_Msk, HAS_TOUCH);

	/* The compare values are 0, so all the LEDs are off */
	XMC_LEDTS_StartCounter(ledts, DT_INST_PROP(0, clock_divider));

	ret = pinctrl_apply_state(PINCTRL_DT_INST_DEV_CONFIG_GET(0), PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		XMC_LEDTS_StopCounter(ledts);
	}

	return ret;
}

DEVICE_DT_INST_DEFINE(0, mfd_xmc4xxx_ledts_init, NULL, NULL, NULL, POST_KERNEL,
		      CONFIG_MFD_INIT_PRIORITY, NULL);
