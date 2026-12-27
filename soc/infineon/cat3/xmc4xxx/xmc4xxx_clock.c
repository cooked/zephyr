/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/spinlock.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/util.h>

#include <xmc_scu.h>

#include "xmc4xxx_clock.h"

#define USB_PLL_FREQ_USB MHZ(192)
#define USB_CLK_MAX_DIV  (SCU_CLK_USBCLKCR_USBDIV_Msk + 1U)

/* Divider settings for a 12 MHz OSC_HP: fUSBPLL = 12 MHz * ndiv / (pdiv * 2) */
static const struct usb_pll_setting {
	uint32_t freq;
	uint8_t pdiv;
	uint8_t ndiv;
} usb_pll_settings[] = {
	{.freq = MHZ(192), .pdiv = 2, .ndiv = 64},
	{.freq = MHZ(200), .pdiv = 3, .ndiv = 100},
};

static struct k_spinlock lock;
static uint32_t usb_pll_freq;
static unsigned int usb_pll_users;
static unsigned int usb_clock_users;
static bool usb_clock_uses_usb_pll;

static int usb_pll_get_locked(uint32_t freq)
{
	const struct usb_pll_setting *setting = NULL;

	if (usb_pll_users > 0) {
		if (usb_pll_freq != freq) {
			return -EBUSY;
		}
		usb_pll_users++;
		return 0;
	}

	ARRAY_FOR_EACH_PTR(usb_pll_settings, s) {
		if (s->freq == freq) {
			setting = s;
			break;
		}
	}

	if (setting == NULL) {
		return -ENOTSUP;
	}

	XMC_SCU_CLOCK_EnableUsbPll();
	XMC_SCU_CLOCK_StartUsbPll(setting->pdiv, setting->ndiv);

	usb_pll_freq = freq;
	usb_pll_users = 1;

	return 0;
}

static void usb_pll_put_locked(void)
{
	__ASSERT_NO_MSG(usb_pll_users > 0);

	if (--usb_pll_users == 0) {
		XMC_SCU_CLOCK_DisableUsbPll();
	}
}

int xmc4xxx_usb_pll_get(uint32_t freq)
{
	int ret = 0;

	K_SPINLOCK(&lock) {
		ret = usb_pll_get_locked(freq);
	}

	return ret;
}

void xmc4xxx_usb_pll_put(void)
{
	K_SPINLOCK(&lock) {
		usb_pll_put_locked();
	}
}

int xmc4xxx_usb_clock_get(void)
{
	uint32_t pll_freq = XMC_SCU_CLOCK_GetSystemPllClockFrequency();
	uint32_t div = pll_freq / XMC4XXX_USB_CLOCK_FREQ;
	int ret = 0;

	K_SPINLOCK(&lock) {
		if (usb_clock_users > 0) {
			usb_clock_users++;
			K_SPINLOCK_BREAK;
		}

		if ((pll_freq % XMC4XXX_USB_CLOCK_FREQ) == 0 && IN_RANGE(div, 1, USB_CLK_MAX_DIV)) {
			XMC_SCU_CLOCK_SetUsbClockSource(XMC_SCU_CLOCK_USBCLKSRC_SYSPLL);
			usb_clock_uses_usb_pll = false;
		} else {
			ret = usb_pll_get_locked(USB_PLL_FREQ_USB);
			if (ret < 0) {
				K_SPINLOCK_BREAK;
			}
			div = USB_PLL_FREQ_USB / XMC4XXX_USB_CLOCK_FREQ;
			XMC_SCU_CLOCK_SetUsbClockSource(XMC_SCU_CLOCK_USBCLKSRC_USBPLL);
			usb_clock_uses_usb_pll = true;
		}

		XMC_SCU_CLOCK_SetUsbClockDivider(div);
		usb_clock_users = 1;
	}

	return ret;
}

void xmc4xxx_usb_clock_put(void)
{
	K_SPINLOCK(&lock) {
		__ASSERT_NO_MSG(usb_clock_users > 0);

		if (--usb_clock_users == 0 && usb_clock_uses_usb_pll) {
			usb_pll_put_locked();
		}
	}
}

int xmc4xxx_usb_enable(void)
{
	int ret;

	ret = xmc4xxx_usb_clock_get();
	if (ret < 0) {
		return ret;
	}

	SCU_CLK->CLKSET = SCU_CLK_CLKSET_USBCEN_Msk;

	XMC_SCU_RESET_DeassertPeripheralReset(XMC_SCU_PERIPHERAL_RESET_USB0);
#if defined(CLOCK_GATING_SUPPORTED)
	XMC_SCU_CLOCK_UngatePeripheralClock(XMC_SCU_PERIPHERAL_CLOCK_USB0);
#endif
	/*
	 * Reference Manual, 17.18 Initialization and System Dependencies:
	 * "Remove the USB PHY from power-down by writing a 1 to the USBOTGEN
	 *  and USBPHYPDQ bits in SCU_PWRSET register."
	 */
	SCU_POWER->PWRSET = SCU_POWER_PWRSET_USBOTGEN_Msk | SCU_POWER_PWRSET_USBPHYPDQ_Msk;

	/*
	 * Reference Manual, 11.3.2 System States / Sleep State:
	 * "The state is entered via WFI or WFE instruction of the CPU. In this
	 *  state the clock to the CPU is stopped. The source of the system
	 *  clock may be altered. Peripherals clocks are gated according to the
	 *  SLEEPCR register."
	 *
	 * SLEEPCR.USBCR resets to 0 (disabled), so every idle entry gates the
	 * USB clock and every wake-up restores it, corrupting USB traffic.
	 * Keep the USB clock enabled through Sleep state.
	 */
	SCU_CLK->SLEEPCR |= SCU_CLK_SLEEPCR_USBCR_Msk;

	return 0;
}

void xmc4xxx_usb_disable(void)
{
	SCU_CLK->SLEEPCR &= ~SCU_CLK_SLEEPCR_USBCR_Msk;

	XMC_SCU_RESET_AssertPeripheralReset(XMC_SCU_PERIPHERAL_RESET_USB0);
#if defined(CLOCK_GATING_SUPPORTED)
	XMC_SCU_CLOCK_GatePeripheralClock(XMC_SCU_PERIPHERAL_CLOCK_USB0);
#endif
	SCU_POWER->PWRCLR = SCU_POWER_PWRCLR_USBOTGEN_Msk | SCU_POWER_PWRCLR_USBPHYPDQ_Msk;

	SCU_CLK->CLKCLR = SCU_CLK_CLKCLR_USBCDI_Msk;
	xmc4xxx_usb_clock_put();
}
