/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_USB_UHC_DWC2_XMC4XXX_USB_H
#define ZEPHYR_DRIVERS_USB_UHC_DWC2_XMC4XXX_USB_H

#include <zephyr/device.h>
#include <zephyr/drivers/pinctrl.h>
#include <xmc4xxx_clock.h>

struct xmc4xxx_usb_config {
	/* Optional output that switches the supply of the bus */
	const struct pinctrl_dev_config *pcfg;
};

/* Real size of the FIFO RAM in words. GHWCFG3 has 634, but addresses from 512 on wrap around. */
#define XMC4XXX_USB_DFIFODEPTH 512U

struct xmc4xxx_usb_data {
};

static inline int xmc4xxx_usb_pre_init(const struct device *dev)
{
	const struct xmc4xxx_usb_config *const cfg = UHC_DWC2_QUIRK_CONFIG(dev);
	int ret;

	if (cfg->pcfg != NULL) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0) {
			return ret;
		}
	}

	return xmc4xxx_usb_enable();
}

static inline int xmc4xxx_usb_post_shutdown(const struct device *dev)
{
	ARG_UNUSED(dev);

	xmc4xxx_usb_disable();

	return 0;
}

#define QUIRK_XMC4XXX_USB_DEFINE(n)						\
	IF_ENABLED(DT_INST_PINCTRL_HAS_IDX(n, 0), (PINCTRL_DT_INST_DEFINE(n);))	\
										\
	static const struct xmc4xxx_usb_config uhc_dwc2_quirk_config_##n = {	\
		.pcfg = COND_CODE_1(DT_INST_PINCTRL_HAS_IDX(n, 0),		\
				    (PINCTRL_DT_INST_DEV_CONFIG_GET(n)), (NULL)), \
	};									\
										\
	static struct xmc4xxx_usb_data uhc_dwc2_quirk_data_##n;			\
										\
	const struct uhc_dwc2_vendor_quirks uhc_dwc2_vendor_quirks_##n = {	\
		.pre_init = xmc4xxx_usb_pre_init,				\
		.shutdown = xmc4xxx_usb_post_shutdown,				\
		.dfifodepth = XMC4XXX_USB_DFIFODEPTH,				\
	};

DT_INST_FOREACH_STATUS_OKAY(QUIRK_XMC4XXX_USB_DEFINE)

#endif /* ZEPHYR_DRIVERS_USB_UHC_DWC2_XMC4XXX_USB_H */
