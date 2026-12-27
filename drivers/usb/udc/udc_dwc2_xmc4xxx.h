/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_USB_UDC_DWC2_XMC4XXX_H
#define ZEPHYR_DRIVERS_USB_UDC_DWC2_XMC4XXX_H

#include <zephyr/device.h>
#include <xmc4xxx_clock.h>

static inline int xmc4xxx_usb_pre_enable(const struct device *dev)
{
	ARG_UNUSED(dev);

	return xmc4xxx_usb_enable();
}

static inline int xmc4xxx_usb_post_disable(const struct device *dev)
{
	ARG_UNUSED(dev);

	xmc4xxx_usb_disable();

	return 0;
}

#define QUIRK_XMC4XXX_USB_DEFINE(n)						\
	const struct dwc2_vendor_quirks dwc2_vendor_quirks_##n = {		\
		.pre_enable = xmc4xxx_usb_pre_enable,				\
		.disable = xmc4xxx_usb_post_disable,				\
	};

DT_INST_FOREACH_STATUS_OKAY(QUIRK_XMC4XXX_USB_DEFINE)

#endif /* ZEPHYR_DRIVERS_USB_UDC_DWC2_XMC4XXX_H */
