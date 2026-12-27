/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ecat

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/misc/ethercat/esc_xmc4xxx.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#include <xmc_ecat.h>
#include <xmc_scu.h>
#include <xmc4xxx_clock.h>

#include "esc_xmc4xxx_store.h"

LOG_MODULE_REGISTER(esc_xmc4xxx, CONFIG_ESC_XMC4XXX_LOG_LEVEL);

#define ESC_CLOCK_FREQ   MHZ(100)
#define ESC_PLL_FREQ     MHZ(200)
#define ESC_ADDR_END     0x3000U
#define ESC_NUM_PORTS    2U
#define ESC_PHY_REGS     32U
#define ESC_LOAD_TIMEOUT K_MSEC(100)

#define EVENT_EEPROM BIT(5)

/* The configuration area is protected by a CRC over the words before it */
#define SII_CONFIG_SIZE 16U
#define SII_CRC_OFFSET  14U
#define SII_CRC_POLY    0x07U
#define SII_CRC_INIT    0xffU
#define SII_PDI_CONTROL 0x80U
#define SII_PDI_CONFIG  0x81U
#define SII_ACCESS_SIZE 8U
#define SII_WRITE_SIZE  2U
#define SII_ERASED      0xffU

#define EEP_CMD_READ   1U
#define EEP_CMD_WRITE  2U
#define EEP_CMD_RELOAD 4U

struct esc_xmc4xxx_config {
	mm_reg_t base;
	const struct pinctrl_dev_config *pcfg;
	struct gpio_dt_spec phy_reset;
	void (*irq_config_func)(void);
	uint8_t *eeprom;
	size_t eeprom_size;
	XMC_ECAT_PORT_CTRL_t port_ctrl;
	uint32_t phy_reset_us;
	uint32_t phy_startup_us;
	/* Flash partition with the content of the EEPROM or -1 */
	int partition_id;
};

struct esc_xmc4xxx_data {
	const struct device *dev;
	/* Protects the EEPROM content, the callback and the event mask */
	struct k_spinlock lock;
	struct k_mutex mii_lock;
	struct k_mutex start_lock;
	esc_xmc4xxx_callback_t callback;
	void *user_data;
	bool started;
#ifdef CONFIG_ESC_XMC4XXX_EEPROM_STORE
	struct esc_store store;
	struct k_work_delayable save_work;
#endif
};

static void esc_xmc4xxx_schedule_save(const struct device *dev)
{
#ifdef CONFIG_ESC_XMC4XXX_EEPROM_STORE
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;

	if (config->partition_id >= 0) {
		k_work_reschedule(&data->save_work, K_MSEC(CONFIG_ESC_XMC4XXX_EEPROM_SAVE_DELAY));
	}
#else
	ARG_UNUSED(dev);
#endif
}

#ifdef CONFIG_ESC_XMC4XXX_EEPROM_STORE
static void esc_xmc4xxx_save(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct esc_xmc4xxx_data *data = CONTAINER_OF(dwork, struct esc_xmc4xxx_data, save_work);
	const struct esc_xmc4xxx_config *config = data->dev->config;
	int ret;

	/*
	 * The content can change meanwhile. The record is then rejected because of its CRC, but
	 * the change has scheduled this work again.
	 */
	ret = esc_store_save(&data->store, config->eeprom);
	if (ret < 0) {
		if ((k_work_delayable_busy_get(dwork) & (K_WORK_DELAYED | K_WORK_QUEUED)) != 0) {
			LOG_DBG("EEPROM content changed while saving");
		} else {
			LOG_ERR("Failed to save the EEPROM content: %d", ret);
		}
	}
}
#endif

/* Execute a pending EEPROM command of the MainDevice or of the controller itself */
static void esc_xmc4xxx_serve_eeprom(const struct device *dev)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;
	uint16_t status = ECAT0->EEP_CONT_STAT;
	uint32_t cmd = (status & ECAT_EEP_CONT_STAT_CMD_REG_Msk) >> ECAT_EEP_CONT_STAT_CMD_REG_Pos;
	uint32_t word = ECAT0->EEP_ADR;
	uint32_t words[SII_ACCESS_SIZE / sizeof(uint32_t)];
	uint8_t *bytes = (uint8_t *)words;
	uint16_t ack = cmd << ECAT_EEP_CONT_STAT_CMD_REG_Pos;
	bool written = false;

	if ((status & ECAT_EEP_CONT_STAT_BUSY_Msk) == 0U) {
		return;
	}

	switch (cmd) {
	case EEP_CMD_READ:
	case EEP_CMD_RELOAD:
		memset(words, SII_ERASED, sizeof(words));
		if (word < config->eeprom_size / SII_WRITE_SIZE) {
			size_t offset = word * SII_WRITE_SIZE;

			memcpy(bytes, &config->eeprom[offset],
			       MIN(sizeof(words), config->eeprom_size - offset));
		}
		ECAT0->EEP_DATA[0] = words[0];
		ECAT0->EEP_DATA[1] = words[1];
		break;
	case EEP_CMD_WRITE:
		if (word < config->eeprom_size / SII_WRITE_SIZE) {
			K_SPINLOCK(&data->lock) {
				sys_put_le16((uint16_t)ECAT0->EEP_DATA[0],
					     &config->eeprom[word * SII_WRITE_SIZE]);
			}
			written = true;
		} else {
			ack |= ECAT_EEP_CONT_STAT_ERROR_AC_Msk;
		}
		break;
	default:
		ack |= ECAT_EEP_CONT_STAT_ERROR_AC_Msk;
		break;
	}

	ECAT0->EEP_CONT_STAT = ack;

	if (written) {
		esc_xmc4xxx_schedule_save(dev);
	}
}

static void esc_xmc4xxx_isr(const struct device *dev)
{
	struct esc_xmc4xxx_data *data = dev->data;
	esc_xmc4xxx_callback_t callback = NULL;
	void *user_data = NULL;
	uint32_t events = 0;

	K_SPINLOCK(&data->lock) {
		uint32_t mask = ECAT0->AL_EVENT_MASK;

		events = ECAT0->AL_EVENT_REQ & mask;
		/* The interrupt is level triggered, thus reported events have to be disabled */
		ECAT0->AL_EVENT_MASK = mask & ~(events & ~EVENT_EEPROM);
		callback = data->callback;
		user_data = data->user_data;
	}

	if ((events & EVENT_EEPROM) != 0U) {
		esc_xmc4xxx_serve_eeprom(dev);
	}

	events &= ~EVENT_EEPROM;
	if ((events != 0U) && (callback != NULL)) {
		callback(dev, events, user_data);
	}
}

void esc_xmc4xxx_set_callback(const struct device *dev, esc_xmc4xxx_callback_t callback,
			      void *user_data)
{
	struct esc_xmc4xxx_data *data = dev->data;

	K_SPINLOCK(&data->lock) {
		data->callback = callback;
		data->user_data = user_data;
	}
}

void esc_xmc4xxx_enable_events(const struct device *dev, uint32_t events)
{
	struct esc_xmc4xxx_data *data = dev->data;

	K_SPINLOCK(&data->lock) {
		ECAT0->AL_EVENT_MASK |= events;
	}
}

void esc_xmc4xxx_disable_events(const struct device *dev, uint32_t events)
{
	struct esc_xmc4xxx_data *data = dev->data;

	K_SPINLOCK(&data->lock) {
		ECAT0->AL_EVENT_MASK &= ~(events & ~EVENT_EEPROM);
	}
}

int esc_xmc4xxx_read(const struct device *dev, uint16_t addr, void *buf, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	mem_addr_t src = config->base + addr;
	uint8_t *dst = buf;

	if ((addr >= ESC_ADDR_END) || (len > ESC_ADDR_END - addr)) {
		return -EINVAL;
	}

	for (; (len > 0U) && !IS_ALIGNED(src, sizeof(uint32_t)); len--) {
		*dst++ = sys_read8(src++);
	}

	for (; len >= sizeof(uint32_t); len -= sizeof(uint32_t)) {
		UNALIGNED_PUT(sys_read32(src), (uint32_t *)dst);
		src += sizeof(uint32_t);
		dst += sizeof(uint32_t);
	}

	for (; len > 0U; len--) {
		*dst++ = sys_read8(src++);
	}

	return 0;
}

int esc_xmc4xxx_write(const struct device *dev, uint16_t addr, const void *buf, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	mem_addr_t dst = config->base + addr;
	const uint8_t *src = buf;

	if ((addr >= ESC_ADDR_END) || (len > ESC_ADDR_END - addr)) {
		return -EINVAL;
	}

	for (; (len > 0U) && !IS_ALIGNED(dst, sizeof(uint32_t)); len--) {
		sys_write8(*src++, dst++);
	}

	for (; len >= sizeof(uint32_t); len -= sizeof(uint32_t)) {
		sys_write32(UNALIGNED_GET((const uint32_t *)src), dst);
		src += sizeof(uint32_t);
		dst += sizeof(uint32_t);
	}

	for (; len > 0U; len--) {
		sys_write8(*src++, dst++);
	}

	return 0;
}

static int esc_xmc4xxx_phy_access(const struct device *dev, uint8_t port, uint8_t reg,
				  uint16_t *val, bool write)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;
	uint8_t phy = config->port_ctrl.common.phyaddr_offset + port;
	XMC_ECAT_STATUS_t status = XMC_ECAT_STATUS_ERROR;
	int ret = 0;

	if ((port >= ESC_NUM_PORTS) || (reg >= ESC_PHY_REGS)) {
		return -EINVAL;
	}

	k_mutex_lock(&data->mii_lock, K_FOREVER);

	if (ECAT0->MII_ECAT_ACS_STATE != 0U) {
		ret = -EBUSY;
	} else if (write) {
		status = XMC_ECAT_WritePhy(phy, reg, *val);
	} else {
		status = XMC_ECAT_ReadPhy(phy, reg, val);
	}

	k_mutex_unlock(&data->mii_lock);

	if ((ret == 0) && (status != XMC_ECAT_STATUS_OK)) {
		ret = -EIO;
	}

	return ret;
}

int esc_xmc4xxx_phy_read(const struct device *dev, uint8_t port, uint8_t reg, uint16_t *val)
{
	return esc_xmc4xxx_phy_access(dev, port, reg, val, false);
}

int esc_xmc4xxx_phy_write(const struct device *dev, uint8_t port, uint8_t reg, uint16_t val)
{
	return esc_xmc4xxx_phy_access(dev, port, reg, &val, true);
}

static bool esc_xmc4xxx_eeprom_range_ok(const struct device *dev, size_t offset, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;

	return (offset <= config->eeprom_size) && (len <= config->eeprom_size - offset);
}

int esc_xmc4xxx_eeprom_read(const struct device *dev, size_t offset, void *buf, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;

	if (!esc_xmc4xxx_eeprom_range_ok(dev, offset, len)) {
		return -EINVAL;
	}

	K_SPINLOCK(&data->lock) {
		memcpy(buf, &config->eeprom[offset], len);
	}

	return 0;
}

int esc_xmc4xxx_eeprom_write(const struct device *dev, size_t offset, const void *buf, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;

	if (!esc_xmc4xxx_eeprom_range_ok(dev, offset, len)) {
		return -EINVAL;
	}

	K_SPINLOCK(&data->lock) {
		memcpy(&config->eeprom[offset], buf, len);
	}

	esc_xmc4xxx_schedule_save(dev);

	return 0;
}

static uint8_t esc_xmc4xxx_sii_crc(const uint8_t *sii)
{
	return crc8(sii, SII_CRC_OFFSET, SII_CRC_POLY, SII_CRC_INIT, false);
}

static bool esc_xmc4xxx_sii_is_valid(const uint8_t *sii)
{
	return (sii[0] == SII_PDI_CONTROL) && (sii[2] == SII_PDI_CONFIG) &&
	       (sii[SII_CRC_OFFSET] == esc_xmc4xxx_sii_crc(sii));
}

static int esc_xmc4xxx_init_eeprom(const struct device *dev, const void *sii, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	uint8_t *eeprom = config->eeprom;

#ifdef CONFIG_ESC_XMC4XXX_EEPROM_STORE
	struct esc_xmc4xxx_data *data = dev->data;

	if (config->partition_id >= 0) {
		int ret = esc_store_init(&data->store, config->partition_id, config->eeprom_size);

		if (ret < 0) {
			LOG_ERR("Failed to open the EEPROM partition: %d", ret);
			return ret;
		}

		ret = esc_store_prepare(&data->store);
		if (ret < 0) {
			LOG_ERR("Failed to erase the EEPROM partition: %d", ret);
			return ret;
		}

		ret = esc_store_load(&data->store, eeprom);
		if ((ret == 0) && esc_xmc4xxx_sii_is_valid(eeprom)) {
			LOG_DBG("EEPROM content restored");
			return 0;
		}
	}
#endif

	if ((len < SII_CONFIG_SIZE) || (len > config->eeprom_size)) {
		return -EINVAL;
	}

	memset(eeprom, SII_ERASED, config->eeprom_size);
	memcpy(eeprom, sii, len);
	eeprom[SII_CRC_OFFSET] = esc_xmc4xxx_sii_crc(eeprom);

	return esc_xmc4xxx_sii_is_valid(eeprom) ? 0 : -EINVAL;
}

int esc_xmc4xxx_start(const struct device *dev, const void *sii, size_t len)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;
	k_timepoint_t end;
	int ret = 0;

	k_mutex_lock(&data->start_lock, K_FOREVER);

	if (data->started) {
		ret = -EALREADY;
		goto out;
	}

	ret = esc_xmc4xxx_init_eeprom(dev, sii, len);
	if (ret < 0) {
		goto out;
	}

	XMC_ECAT_Enable();

	/* The controller requests its configuration as soon as it is released from reset */
	end = sys_timepoint_calc(ESC_LOAD_TIMEOUT);
	while ((ECAT0->EEP_CONT_STAT & ECAT_EEP_CONT_STAT_L_STAT_Msk) != 0U) {
		if (sys_timepoint_expired(end)) {
			LOG_ERR("Configuration not accepted, status 0x%04x", ECAT0->EEP_CONT_STAT);
			XMC_ECAT_Disable();
			ret = -EIO;
			goto out;
		}
		esc_xmc4xxx_serve_eeprom(dev);
	}

	ECAT0->AL_EVENT_MASK = EVENT_EEPROM;
	config->irq_config_func();

	/* The PHYs need a running clock during reset, which the controller only outputs now */
	if (config->phy_reset.port != NULL) {
		k_usleep(config->phy_reset_us);
		ret = gpio_pin_set_dt(&config->phy_reset, 0);
		if (ret < 0) {
			goto out;
		}
		k_usleep(config->phy_startup_us);
	}

	data->started = true;

out:
	k_mutex_unlock(&data->start_lock);

	return ret;
}

static int esc_xmc4xxx_init(const struct device *dev)
{
	const struct esc_xmc4xxx_config *config = dev->config;
	struct esc_xmc4xxx_data *data = dev->data;
	int ret;

	data->dev = dev;
	k_mutex_init(&data->mii_lock);
	k_mutex_init(&data->start_lock);
#ifdef CONFIG_ESC_XMC4XXX_EEPROM_STORE
	k_work_init_delayable(&data->save_work, esc_xmc4xxx_save);
#endif

	if (config->phy_reset.port != NULL) {
		if (!gpio_is_ready_dt(&config->phy_reset)) {
			return -ENODEV;
		}

		ret = gpio_pin_configure_dt(&config->phy_reset, GPIO_OUTPUT_ACTIVE);
		if (ret < 0) {
			return ret;
		}
	}

	ret = xmc4xxx_usb_pll_get(ESC_PLL_FREQ);
	if (ret < 0) {
		LOG_ERR("The USB PLL is not available at 200 MHz: %d", ret);
		return ret;
	}

	XMC_SCU_CLOCK_SetECATClockSource(XMC_SCU_CLOCK_ECATCLKSRC_USBPLL);
	XMC_SCU_CLOCK_SetECATClockDivider(ESC_PLL_FREQ / ESC_CLOCK_FREQ);

	XMC_ECAT_SetPortControl(config->port_ctrl);

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		xmc4xxx_usb_pll_put();
		return ret;
	}

	return 0;
}

/* Input of a signal: its own property or else the common property of the port */
#define ESC_INPUT(node, signal)                                                                    \
	COND_CODE_1(DT_NODE_HAS_PROP(node, signal), (DT_ENUM_IDX(node, signal)),                   \
		    (DT_ENUM_IDX(node, input_src)))

#define ESC_PORT_CTRL(node)                                                                        \
	{                                                                                          \
		.rxd0 = ESC_INPUT(node, rxd0_src),                                                 \
		.rxd1 = ESC_INPUT(node, rxd1_src),                                                 \
		.rxd2 = ESC_INPUT(node, rxd2_src),                                                 \
		.rxd3 = ESC_INPUT(node, rxd3_src),                                                 \
		.rx_err = ESC_INPUT(node, rx_err_src),                                             \
		.rx_dv = ESC_INPUT(node, rx_dv_src),                                               \
		.rx_clk = ESC_INPUT(node, rx_clk_src),                                             \
		.link = ESC_INPUT(node, link_src),                                                 \
		.tx_clk = ESC_INPUT(node, tx_clk_src),                                             \
		.tx_shift = DT_ENUM_IDX(node, tx_shift_ns),                                        \
	}

#define ESC_PARTITION_ID(inst)                                                                     \
	COND_CODE_1(UTIL_AND(IS_ENABLED(CONFIG_ESC_XMC4XXX_EEPROM_STORE),                          \
			     DT_INST_NODE_HAS_PROP(inst, eeprom_partition)),                       \
		    (DT_PARTITION_ID(DT_INST_PHANDLE(inst, eeprom_partition))), (-1))

#define ESC_XMC4XXX_DEFINE(inst)                                                                   \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
                                                                                                   \
	static void esc_xmc4xxx_irq_config_##inst(void)                                            \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), esc_xmc4xxx_isr,      \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}                                                                                          \
                                                                                                   \
	static uint8_t esc_xmc4xxx_eeprom_##inst[DT_INST_PROP(inst, eeprom_size)] __aligned(4);    \
                                                                                                   \
	static const struct esc_xmc4xxx_config esc_xmc4xxx_config_##inst = {                       \
		.base = DT_INST_REG_ADDR(inst),                                                    \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
		.phy_reset = GPIO_DT_SPEC_INST_GET_OR(inst, phy_reset_gpios, {0}),                 \
		.irq_config_func = esc_xmc4xxx_irq_config_##inst,                                  \
		.eeprom = esc_xmc4xxx_eeprom_##inst,                                               \
		.eeprom_size = sizeof(esc_xmc4xxx_eeprom_##inst),                                  \
		.phy_reset_us = DT_INST_PROP(inst, phy_reset_time_us),                             \
		.phy_startup_us = DT_INST_PROP(inst, phy_startup_time_us),                         \
		.partition_id = ESC_PARTITION_ID(inst),                                            \
		.port_ctrl =                                                                       \
			{                                                                          \
				.common =                                                          \
					{                                                          \
						.enable_rstreq =                                   \
							DT_INST_PROP(inst, reset_request),         \
						.phyaddr_offset =                                  \
							DT_INST_PROP(inst, phy_address_offset),    \
						.mdio = DT_INST_ENUM_IDX(inst, mdio_src),          \
					},                                                         \
				.port0 = ESC_PORT_CTRL(DT_INST_CHILD(inst, port_0)),               \
				.port1 = ESC_PORT_CTRL(DT_INST_CHILD(inst, port_1)),               \
			},                                                                         \
	};                                                                                         \
                                                                                                   \
	static struct esc_xmc4xxx_data esc_xmc4xxx_data_##inst;                                    \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, esc_xmc4xxx_init, NULL, &esc_xmc4xxx_data_##inst,              \
			      &esc_xmc4xxx_config_##inst, POST_KERNEL,                             \
			      CONFIG_ESC_XMC4XXX_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(ESC_XMC4XXX_DEFINE)
