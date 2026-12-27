/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_INFINEON_CAT3_XMC4XXX_CLOCK_H_
#define ZEPHYR_SOC_INFINEON_CAT3_XMC4XXX_CLOCK_H_

#include <stdint.h>

/* Clock shared by the USB and SDMMC peripherals (fUSB and fSDMMC) */
#define XMC4XXX_USB_CLOCK_FREQ 48000000U

/**
 * @brief Start the USB PLL and take a reference to it.
 *
 * The USB PLL can feed the USB, SDMMC and EtherCAT clocks. They share its single output
 * frequency, so the frequency can only be selected while the PLL has no users.
 *
 * @param freq Output frequency in Hz: 192000000 or 200000000.
 *
 * @retval 0 on success
 * @retval -EBUSY if the PLL is in use at another frequency
 * @retval -ENOTSUP if the frequency is not supported
 */
int xmc4xxx_usb_pll_get(uint32_t freq);

/** @brief Release a reference to the USB PLL. The last user powers it down. */
void xmc4xxx_usb_pll_put(void);

/**
 * @brief Set up the common 48 MHz source of fUSB and fSDMMC and take a reference to it.
 *
 * The system PLL is used when its frequency allows it. This leaves the USB PLL free for
 * EtherCAT, which needs 200 MHz from it. Otherwise the USB PLL is used.
 *
 * The clock gates of the peripherals (SCU_CLK CLKSET.USBCEN and CLKSET.MMCCEN) stay under the
 * control of the callers.
 *
 * @retval 0 on success
 * @retval -EBUSY if the USB PLL is needed, but is in use at another frequency
 */
int xmc4xxx_usb_clock_get(void);

/** @brief Release a reference to the 48 MHz clock. */
void xmc4xxx_usb_clock_put(void);

/**
 * @brief Supply the USB controller and its PHY with clock and power.
 *
 * @retval 0 on success
 * @retval -EBUSY if the clock is not available, see xmc4xxx_usb_clock_get()
 */
int xmc4xxx_usb_enable(void);

/** @brief Reset the USB controller and switch off its clock and PHY. */
void xmc4xxx_usb_disable(void);

#endif /* ZEPHYR_SOC_INFINEON_CAT3_XMC4XXX_CLOCK_H_ */
