/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Infineon XMC4xxx EtherCAT SubDevice controller (ESC)
 *
 * The driver supplies the controller and its PHYs, emulates the SII EEPROM and gives an EtherCAT
 * stack access to the registers and the process data RAM.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_ETHERCAT_ESC_XMC4XXX_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_ETHERCAT_ESC_XMC4XXX_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/util_macro.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @name Events
 *
 * These are the bits of the AL event request register (0x0220).
 * @{
 */
/** The AL control register was written. Cleared by reading this register. */
#define ESC_XMC4XXX_EVENT_AL_CONTROL    BIT(0)
/** Edge on a latch input. Cleared by reading the latch event times. */
#define ESC_XMC4XXX_EVENT_DC_LATCH      BIT(1)
/** SYNC0 signal. Cleared by reading the SYNC0 status register in acknowledge mode. */
#define ESC_XMC4XXX_EVENT_DC_SYNC0      BIT(2)
/** SYNC1 signal. Cleared by reading the SYNC1 status register in acknowledge mode. */
#define ESC_XMC4XXX_EVENT_DC_SYNC1      BIT(3)
/** A SyncManager was activated or deactivated. Cleared by reading the activation registers. */
#define ESC_XMC4XXX_EVENT_SM_ACTIVATION BIT(4)
/** The process data watchdog expired. Cleared by reading the watchdog status register. */
#define ESC_XMC4XXX_EVENT_WATCHDOG      BIT(6)
/** Buffer of SyncManager @p n written or read. Cleared by accessing the buffer. */
#define ESC_XMC4XXX_EVENT_SM(n)         BIT(8 + (n))
/** @} */

/**
 * @brief Event callback, called from the interrupt handler.
 *
 * The reported events are disabled before the call. Enable them again with
 * esc_xmc4xxx_enable_events() once their cause has been cleared, either in the callback or later.
 *
 * @param dev EtherCAT controller
 * @param events Pending events that were enabled
 * @param user_data Argument given to esc_xmc4xxx_set_callback()
 */
typedef void (*esc_xmc4xxx_callback_t)(const struct device *dev, uint32_t events, void *user_data);

/**
 * @brief Start the controller.
 *
 * This loads the configuration from the emulated EEPROM and releases the PHYs from reset. After
 * that, the device is visible on the network.
 *
 * The content of the EEPROM is restored from flash if a partition is assigned and holds a valid
 * image. Otherwise, @p sii is used.
 *
 * @param dev EtherCAT controller
 * @param sii Default content of the EEPROM. Word 0 has to be 0x0080 and the low byte of word 1
 *            0x81, as the controller supports no other process data interface.
 * @param len Size of the default content in bytes
 *
 * @retval 0 on success
 * @retval -EALREADY if the controller is started already
 * @retval -EINVAL if the default content is invalid or does not fit
 * @retval -EIO if the controller does not accept the configuration
 */
int esc_xmc4xxx_start(const struct device *dev, const void *sii, size_t len);

/**
 * @brief Set the event callback.
 *
 * @param dev EtherCAT controller
 * @param callback Callback or NULL
 * @param user_data Argument of the callback
 */
void esc_xmc4xxx_set_callback(const struct device *dev, esc_xmc4xxx_callback_t callback,
			      void *user_data);

/**
 * @brief Enable events. An event that is pending already is reported immediately.
 *
 * @param dev EtherCAT controller
 * @param events Events to enable
 */
void esc_xmc4xxx_enable_events(const struct device *dev, uint32_t events);

/**
 * @brief Disable events.
 *
 * @param dev EtherCAT controller
 * @param events Events to disable
 */
void esc_xmc4xxx_disable_events(const struct device *dev, uint32_t events);

/**
 * @brief Read registers or process data RAM.
 *
 * The bytes are read in ascending order, as required for SyncManager buffers.
 *
 * @param dev EtherCAT controller
 * @param addr ESC address
 * @param buf Destination
 * @param len Number of bytes
 *
 * @retval 0 on success
 * @retval -EINVAL if the range exceeds the address space
 */
int esc_xmc4xxx_read(const struct device *dev, uint16_t addr, void *buf, size_t len);

/**
 * @brief Write registers or process data RAM.
 *
 * The bytes are written in ascending order, as required for SyncManager buffers.
 *
 * @param dev EtherCAT controller
 * @param addr ESC address
 * @param buf Source
 * @param len Number of bytes
 *
 * @retval 0 on success
 * @retval -EINVAL if the range exceeds the address space
 */
int esc_xmc4xxx_write(const struct device *dev, uint16_t addr, const void *buf, size_t len);

/**
 * @brief Read a PHY register.
 *
 * @param dev EtherCAT controller
 * @param port Port number, 0 or 1
 * @param reg Register number
 * @param val Destination
 *
 * @retval 0 on success
 * @retval -EINVAL if an argument is invalid
 * @retval -EBUSY if the MainDevice controls the management interface
 * @retval -EIO on a failed access
 */
int esc_xmc4xxx_phy_read(const struct device *dev, uint8_t port, uint8_t reg, uint16_t *val);

/**
 * @brief Write a PHY register.
 *
 * @param dev EtherCAT controller
 * @param port Port number, 0 or 1
 * @param reg Register number
 * @param val Value
 *
 * @retval 0 on success
 * @retval -EINVAL if an argument is invalid
 * @retval -EBUSY if the MainDevice controls the management interface
 * @retval -EIO on a failed access
 */
int esc_xmc4xxx_phy_write(const struct device *dev, uint8_t port, uint8_t reg, uint16_t val);

/**
 * @brief Read the emulated EEPROM.
 *
 * @param dev EtherCAT controller
 * @param offset Offset in bytes
 * @param buf Destination
 * @param len Number of bytes
 *
 * @retval 0 on success
 * @retval -EINVAL if the range exceeds the EEPROM
 */
int esc_xmc4xxx_eeprom_read(const struct device *dev, size_t offset, void *buf, size_t len);

/**
 * @brief Write the emulated EEPROM.
 *
 * If a flash partition is assigned, the content is saved after a delay. This also applies to
 * content that is written by the MainDevice.
 *
 * @param dev EtherCAT controller
 * @param offset Offset in bytes
 * @param buf Source
 * @param len Number of bytes
 *
 * @retval 0 on success
 * @retval -EINVAL if the range exceeds the EEPROM
 */
int esc_xmc4xxx_eeprom_write(const struct device *dev, size_t offset, const void *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_ETHERCAT_ESC_XMC4XXX_H_ */
