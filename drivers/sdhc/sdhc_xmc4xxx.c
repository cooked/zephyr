/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * SD host driver for the Infineon XMC4xxx SDMMC controller. The register set follows version 2
 * of the SD Host Controller specification, but there is no DMA support.
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_sdmmc

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/sys/util.h>

#include <xmc_scu.h>
#include <xmc_sdmmc.h>
#include <xmc4xxx_clock.h>

#include "sdhc_standard_core.h"

LOG_MODULE_REGISTER(sdhc_xmc4xxx, CONFIG_SDHC_LOG_LEVEL);

#define XMC4XXX_SDMMC_MAX_DIV     256U
#define XMC4XXX_SDMMC_RESET_US    10000
#define XMC4XXX_SDMMC_CLOCK_US    150000
#define XMC4XXX_SDMMC_INHIBIT_US  10000
#define XMC4XXX_SDMMC_STOP_BUSY   500000

#define XMC4XXX_SDMMC_NORMAL_INTS                                                                  \
	(SDHC_NORMAL_INT_STAT_CMD_COMPLETE | SDHC_NORMAL_INT_STAT_TRANSFER_COMPLETE |              \
	 SDHC_NORMAL_INT_STAT_BUF_WRITE_READY | SDHC_NORMAL_INT_STAT_BUF_READ_READY)

/* Command timeout, CRC, end bit and index errors */
#define XMC4XXX_SDMMC_CMD_ERRORS GENMASK(3, 0)
/* Data timeout, CRC and end bit errors, and Auto CMD12 errors */
#define XMC4XXX_SDMMC_DATA_ERRORS (GENMASK(6, 4) | SDHC_ERROR_INT_STAT_AUTO_CMD)
#define XMC4XXX_SDMMC_ERROR_INTS  (XMC4XXX_SDMMC_CMD_ERRORS | XMC4XXX_SDMMC_DATA_ERRORS)

struct sdhc_xmc4xxx_config {
	XMC_SDMMC_t *regs;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_config_func)(void);
	struct sdhc_common_config common;
	struct gpio_dt_spec cd_gpio;
};

struct sdhc_xmc4xxx_data {
	struct sdhc_host_props props;
	struct k_mutex lock;
	struct k_sem done;
	enum sdhc_clock_speed clock;

	/* State of the active request, shared with the interrupt handler */
	uint8_t *buf;
	uint32_t block_size;
	uint32_t blocks_left;
	uint16_t pending;
	uint16_t errors;
};

static int sdhc_xmc4xxx_sw_reset(XMC_SDMMC_t *regs, uint8_t mask)
{
	regs->SW_RESET = mask;

	if (!WAIT_FOR((regs->SW_RESET & mask) == 0, XMC4XXX_SDMMC_RESET_US, k_busy_wait(1))) {
		LOG_ERR("Reset 0x%02x timed out", mask);
		return -ETIMEDOUT;
	}

	return 0;
}

static void sdhc_xmc4xxx_read_block(XMC_SDMMC_t *regs, uint8_t *buf, uint32_t size)
{
	while (size > 0) {
		uint32_t word = regs->DATA_BUFFER;
		uint32_t len = MIN(size, sizeof(word));

		memcpy(buf, &word, len);
		buf += len;
		size -= len;
	}
}

static void sdhc_xmc4xxx_write_block(XMC_SDMMC_t *regs, const uint8_t *buf, uint32_t size)
{
	while (size > 0) {
		uint32_t word = 0;
		uint32_t len = MIN(size, sizeof(word));

		memcpy(&word, buf, len);
		regs->DATA_BUFFER = word;
		buf += len;
		size -= len;
	}
}

static void sdhc_xmc4xxx_isr(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_xmc4xxx_data *data = dev->data;
	XMC_SDMMC_t *regs = config->regs;
	uint16_t status = regs->INT_STATUS_NORM & XMC4XXX_SDMMC_NORMAL_INTS;
	uint16_t errors = regs->INT_STATUS_ERR & XMC4XXX_SDMMC_ERROR_INTS;

	/* Clear the flags before the buffer is accessed: the next block sets them again */
	regs->INT_STATUS_NORM = status;
	regs->INT_STATUS_ERR = errors;

	if (errors != 0) {
		data->errors |= errors;
		regs->EN_INT_SIGNAL_NORM = 0;
		regs->EN_INT_SIGNAL_ERR = 0;
		k_sem_give(&data->done);
		return;
	}

	if (data->blocks_left > 0 && (status & (SDHC_NORMAL_INT_STAT_BUF_READ_READY |
						SDHC_NORMAL_INT_STAT_BUF_WRITE_READY)) != 0) {
		if ((status & SDHC_NORMAL_INT_STAT_BUF_READ_READY) != 0) {
			sdhc_xmc4xxx_read_block(regs, data->buf, data->block_size);
		} else {
			sdhc_xmc4xxx_write_block(regs, data->buf, data->block_size);
		}
		data->buf += data->block_size;
		data->blocks_left--;
	}

	if (data->pending != 0) {
		data->pending &= ~status;
		if (data->pending == 0) {
			k_sem_give(&data->done);
		}
	}
}

static uint16_t sdhc_xmc4xxx_command_flags(const struct sdhc_command *cmd)
{
	switch (cmd->response_type & SDHC_NATIVE_RESPONSE_MASK) {
	case SD_RSP_TYPE_NONE:
		return SDHC_REG_COMMAND_RESP_NONE;
	case SD_RSP_TYPE_R2:
		return SDHC_REG_COMMAND_RESP_136 | SDHC_REG_COMMAND_CRC_CHECK_EN;
	case SD_RSP_TYPE_R3:
	case SD_RSP_TYPE_R4:
		return SDHC_REG_COMMAND_RESP_48;
	case SD_RSP_TYPE_R1b:
	case SD_RSP_TYPE_R5b:
		return SDHC_REG_COMMAND_RESP_48_BUSY | SDHC_REG_COMMAND_CRC_CHECK_EN |
		       SDHC_REG_COMMAND_INDEX_CHECK_EN;
	default:
		return SDHC_REG_COMMAND_RESP_48 | SDHC_REG_COMMAND_CRC_CHECK_EN |
		       SDHC_REG_COMMAND_INDEX_CHECK_EN;
	}
}

static void sdhc_xmc4xxx_read_response(XMC_SDMMC_t *regs, struct sdhc_command *cmd)
{
	uint32_t type = cmd->response_type & SDHC_NATIVE_RESPONSE_MASK;

	if (type == SD_RSP_TYPE_R2) {
		/* The controller strips the CRC byte: shift the response back into place */
		for (int i = 3; i > 0; i--) {
			cmd->response[i] = (regs->RESPONSE[i] << 8) | (regs->RESPONSE[i - 1] >> 24);
		}
		cmd->response[0] = regs->RESPONSE[0] << 8;
	} else if (type != SD_RSP_TYPE_NONE) {
		cmd->response[0] = regs->RESPONSE[0];
	}
}

static k_timeout_t sdhc_xmc4xxx_timeout(const struct sdhc_command *cmd,
					const struct sdhc_data *data)
{
	if (cmd->timeout_ms == SDHC_TIMEOUT_FOREVER ||
	    (data != NULL && data->timeout_ms == SDHC_TIMEOUT_FOREVER)) {
		return K_FOREVER;
	}

	return K_MSEC(cmd->timeout_ms + (data != NULL ? data->timeout_ms : 0));
}

static int sdhc_xmc4xxx_transfer(const struct device *dev, struct sdhc_command *cmd,
				 struct sdhc_data *data)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_xmc4xxx_data *dev_data = dev->data;
	XMC_SDMMC_t *regs = config->regs;
	uint16_t flags = sdhc_xmc4xxx_command_flags(cmd);
	uint32_t inhibit = SDHC_PRESENT_STATE_CMD_INHIBIT;
	uint16_t mode = 0;
	int ret;

	dev_data->pending = SDHC_NORMAL_INT_STAT_CMD_COMPLETE;
	dev_data->errors = 0;
	dev_data->blocks_left = 0;

	if (data != NULL) {
		bool read = !(cmd->opcode == SD_WRITE_SINGLE_BLOCK ||
			      cmd->opcode == SD_WRITE_MULTIPLE_BLOCK ||
			      (cmd->opcode == SDIO_RW_EXTENDED &&
			       (cmd->arg & BIT(SDIO_CMD_ARG_RW_SHIFT)) != 0));

		flags |= SDHC_REG_COMMAND_DATA_PRESENT;
		dev_data->pending |= SDHC_NORMAL_INT_STAT_TRANSFER_COMPLETE;
		dev_data->buf = data->data;
		dev_data->block_size = data->block_size;
		dev_data->blocks_left = data->blocks;

		if (read) {
			mode |= SDHC_TRANSFER_MODE_READ;
		}
		if (data->blocks > 1) {
			mode |= SDHC_TRANSFER_MODE_MULTI | SDHC_TRANSFER_MODE_COUNT;
		}
		if (cmd->opcode == SD_READ_MULTIPLE_BLOCK ||
		    cmd->opcode == SD_WRITE_MULTIPLE_BLOCK) {
			mode |= SDHC_TRANSFER_MODE_MULTI | SDHC_TRANSFER_MODE_COUNT |
				SDHC_TRANSFER_MODE_AUTO_CMD12;
		}
	} else if ((flags & SDHC_REG_COMMAND_RESP_48_BUSY) == SDHC_REG_COMMAND_RESP_48_BUSY) {
		dev_data->pending |= SDHC_NORMAL_INT_STAT_TRANSFER_COMPLETE;
	}

	if (cmd->opcode == SD_STOP_TRANSMISSION) {
		flags |= SDHC_COMMAND_ABORT;
	} else if ((dev_data->pending & SDHC_NORMAL_INT_STAT_TRANSFER_COMPLETE) != 0) {
		inhibit |= SDHC_PRESENT_STATE_DAT_INHIBIT;
	}

	if (!WAIT_FOR((regs->PRESENT_STATE & inhibit) == 0, XMC4XXX_SDMMC_INHIBIT_US,
		      k_busy_wait(1))) {
		LOG_DBG("CMD%u: bus is busy", cmd->opcode);
		return -EBUSY;
	}

	k_sem_reset(&dev_data->done);
	regs->INT_STATUS_NORM = XMC4XXX_SDMMC_NORMAL_INTS;
	regs->INT_STATUS_ERR = XMC4XXX_SDMMC_ERROR_INTS;
	regs->EN_INT_SIGNAL_NORM = XMC4XXX_SDMMC_NORMAL_INTS;
	regs->EN_INT_SIGNAL_ERR = XMC4XXX_SDMMC_ERROR_INTS;

	if (data != NULL) {
		regs->BLOCK_SIZE = data->block_size;
		regs->BLOCK_COUNT = data->blocks;
	}
	regs->ARGUMENT1 = cmd->arg;
	regs->TRANSFER_MODE = mode;
	regs->COMMAND = SDHC_REG_COMMAND_MAKE(cmd->opcode, flags);

	ret = k_sem_take(&dev_data->done, sdhc_xmc4xxx_timeout(cmd, data));

	regs->EN_INT_SIGNAL_NORM = 0;
	regs->EN_INT_SIGNAL_ERR = 0;

	if (ret != 0) {
		LOG_DBG("CMD%u: no completion", cmd->opcode);
		ret = -ETIMEDOUT;
	} else if (dev_data->errors != 0) {
		LOG_DBG("CMD%u: error 0x%04x", cmd->opcode, dev_data->errors);
		ret = (dev_data->errors & (SDHC_ERROR_INT_STAT_CMD_TIMEOUT |
					   SDHC_ERROR_INT_STAT_DATA_TIMEOUT)) != 0
			      ? -ETIMEDOUT
			      : -EIO;
	} else {
		sdhc_xmc4xxx_read_response(regs, cmd);
	}

	if (ret != 0) {
		(void)sdhc_xmc4xxx_sw_reset(regs, SDHC_SW_RESET_CMD);
		(void)sdhc_xmc4xxx_sw_reset(regs, SDHC_SW_RESET_DATA);
	}

	return ret;
}

/* Bring the card back to the transfer state after a failed multiple block transfer */
static void sdhc_xmc4xxx_stop(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_command cmd = {
		.opcode = SD_STOP_TRANSMISSION,
		.response_type = SD_RSP_TYPE_R1,
		.timeout_ms = 100,
	};

	/* This fails if the card has left the data state already */
	(void)sdhc_xmc4xxx_transfer(dev, &cmd, NULL);

	(void)WAIT_FOR((config->regs->PRESENT_STATE & SDHC_PRESENT_STATE_DAT0) != 0,
		       XMC4XXX_SDMMC_STOP_BUSY, k_msleep(1));
}

static int sdhc_xmc4xxx_request(const struct device *dev, struct sdhc_command *cmd,
				struct sdhc_data *data)
{
	struct sdhc_xmc4xxx_data *dev_data = dev->data;
	unsigned int retries = cmd->retries;
	int ret;

	if (data != NULL &&
	    (data->block_size == 0 || data->blocks == 0 || data->blocks > UINT16_MAX ||
	     data->block_size > (512U << dev_data->props.host_caps.max_blk_len))) {
		return -EINVAL;
	}

	k_mutex_lock(&dev_data->lock, K_FOREVER);

	do {
		ret = sdhc_xmc4xxx_transfer(dev, cmd, data);
		if (ret != 0 && (cmd->opcode == SD_READ_MULTIPLE_BLOCK ||
				 cmd->opcode == SD_WRITE_MULTIPLE_BLOCK)) {
			sdhc_xmc4xxx_stop(dev);
		}
	} while (ret != 0 && retries-- > 0);

	if (data != NULL) {
		data->bytes_xfered = (ret == 0) ? data->block_size * data->blocks : 0;
	}

	k_mutex_unlock(&dev_data->lock);

	return ret;
}

static int sdhc_xmc4xxx_set_clock(const struct device *dev, enum sdhc_clock_speed clock)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	XMC_SDMMC_t *regs = config->regs;
	uint32_t div = 1;

	regs->CLOCK_CTRL &= ~SDHC_CLOCK_CONTROL_CARD;
	if (clock == 0) {
		regs->CLOCK_CTRL = 0;
		return 0;
	}

	while (XMC4XXX_USB_CLOCK_FREQ / div > clock) {
		div <<= 1;
	}

	/* The divider field holds half the divider, with 0 for the undivided clock */
	regs->CLOCK_CTRL = ((div >> 1) << SDHC_REG_CLOCK_CTRL_FREQ_SEL_SHIFT) |
			   SDHC_CLOCK_CONTROL_INTERNAL;

	if (!WAIT_FOR((regs->CLOCK_CTRL & SDHC_CLOCK_CONTROL_STABLE) != 0, XMC4XXX_SDMMC_CLOCK_US,
		      k_busy_wait(1))) {
		LOG_ERR("Clock is not stable");
		return -ETIMEDOUT;
	}

	regs->CLOCK_CTRL |= SDHC_CLOCK_CONTROL_CARD;
	LOG_DBG("Bus clock %u Hz", XMC4XXX_USB_CLOCK_FREQ / div);

	return 0;
}

static int sdhc_xmc4xxx_set_io(const struct device *dev, struct sdhc_io *ios)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_xmc4xxx_data *data = dev->data;
	XMC_SDMMC_t *regs = config->regs;
	uint8_t host_ctrl;
	int ret = 0;

	if (ios->clock != 0 && !IN_RANGE(ios->clock, data->props.f_min, data->props.f_max)) {
		return -EINVAL;
	}

	if (ios->signal_voltage != 0 && ios->signal_voltage != SD_VOL_3_3_V) {
		return -ENOTSUP;
	}

	if (ios->bus_mode == SDHC_BUSMODE_OPENDRAIN) {
		LOG_DBG("Open drain mode is not supported, using push-pull");
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	host_ctrl = regs->HOST_CTRL & ~(SDHC_HOST_CTRL1_WIDTH4 | SDHC_HOST_CTRL1_WIDTH8 |
					SDHC_HOST_CTRL1_HIGH_SPEED);

	switch (ios->bus_width) {
	case SDHC_BUS_WIDTH1BIT:
		break;
	case SDHC_BUS_WIDTH4BIT:
		if (config->common.bus_width < 4) {
			ret = -ENOTSUP;
		}
		host_ctrl |= SDHC_HOST_CTRL1_WIDTH4;
		break;
	case SDHC_BUS_WIDTH8BIT:
		if (config->common.bus_width < 8) {
			ret = -ENOTSUP;
		}
		host_ctrl |= SDHC_HOST_CTRL1_WIDTH8;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	switch (ios->timing) {
	case SDHC_TIMING_LEGACY:
		break;
	case SDHC_TIMING_HS:
		host_ctrl |= SDHC_HOST_CTRL1_HIGH_SPEED;
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	if (ret != 0) {
		goto out;
	}

	if (ios->power_mode == SDHC_POWER_OFF) {
		regs->POWER_CTRL = 0;
		ret = sdhc_xmc4xxx_set_clock(dev, 0);
		data->clock = 0;
		goto out;
	}

	if (ios->power_mode == SDHC_POWER_ON) {
		regs->POWER_CTRL = SDHC_POWER_CTRL_VOLTAGE_330 | SDHC_POWER_CTRL_BUS_POWER;
	}

	if (host_ctrl != regs->HOST_CTRL || ios->clock != data->clock) {
		/* The timing must not change while the bus clock runs */
		regs->CLOCK_CTRL &= ~SDHC_CLOCK_CONTROL_CARD;
		regs->HOST_CTRL = host_ctrl;
		ret = sdhc_xmc4xxx_set_clock(dev, ios->clock);
		data->clock = (ret == 0) ? ios->clock : 0;
	}

out:
	k_mutex_unlock(&data->lock);

	return ret;
}

static int sdhc_xmc4xxx_get_card_present(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;

	if (config->cd_gpio.port == NULL) {
		return 1;
	}

	return gpio_pin_get_dt(&config->cd_gpio);
}

static int sdhc_xmc4xxx_card_busy(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;

	return (config->regs->PRESENT_STATE & SDHC_PRESENT_STATE_DAT0) == 0;
}

static int sdhc_xmc4xxx_get_host_props(const struct device *dev, struct sdhc_host_props *props)
{
	struct sdhc_xmc4xxx_data *data = dev->data;

	*props = data->props;

	return 0;
}

/* The controller refuses to work without a card or on a wrong level of its card detect pin.
 * Report a writable card to it, and leave the detection to the driver.
 */
static void sdhc_xmc4xxx_force_card_present(XMC_SDMMC_t *regs)
{
	XMC_SDMMC_SetCardDetectionStatus(regs, XMC_SDMMC_CD_STATUS_INSERTED);
	XMC_SDMMC_SetCardDetectionSource(regs, XMC_SDMMC_CD_SOURCE_SW);
#ifdef SDMMC_CON_WPSEL_Msk
	/* Not available on XMC4500 */
	XMC_SDMMC_SetWriteProtectionStatus(regs, XMC_SDMMC_WP_STATUS_NO_WRITE_PROTECTION);
	XMC_SDMMC_SetWriteProtectionSource(regs, XMC_SDMMC_WP_SOURCE_SW);
#endif
}

static int sdhc_xmc4xxx_reset(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_xmc4xxx_data *data = dev->data;
	XMC_SDMMC_t *regs = config->regs;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = sdhc_xmc4xxx_sw_reset(regs, SDHC_SW_RESET_ALL);
	if (ret == 0) {
		data->clock = 0;
		sdhc_xmc4xxx_force_card_present(regs);
		regs->TIMEOUT_CTRL = SDHC_TIMEOUT_CTRL_MAX;
		regs->EN_INT_SIGNAL_NORM = 0;
		regs->EN_INT_SIGNAL_ERR = 0;
		regs->EN_INT_STATUS_NORM = XMC4XXX_SDMMC_NORMAL_INTS;
		regs->EN_INT_STATUS_ERR = XMC4XXX_SDMMC_ERROR_INTS;
	}

	k_mutex_unlock(&data->lock);

	return ret;
}

static void sdhc_xmc4xxx_init_props(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_xmc4xxx_data *data = dev->data;
	struct sdhc_host_props *props = &data->props;

	props->f_max = MIN(config->common.max_bus_freq, XMC4XXX_USB_CLOCK_FREQ);
	props->f_min = MAX(config->common.min_bus_freq,
			   XMC4XXX_USB_CLOCK_FREQ / XMC4XXX_SDMMC_MAX_DIV);
	props->power_delay = config->common.power_delay_ms;
	props->max_current_330 = config->common.max_current_330;
	props->bus_4_bit_support = config->common.bus_width >= 4;
	props->host_caps.bus_8_bit_support = config->common.bus_width >= 8;
	props->host_caps.sd_base_clk = XMC4XXX_USB_CLOCK_FREQ / MHZ(1);
	props->host_caps.vol_330_support = 1;
	props->host_caps.high_spd_support = 1;
	/* Blocks of up to 512 bytes */
	props->host_caps.max_blk_len = 0;
}

static int sdhc_xmc4xxx_init(const struct device *dev)
{
	const struct sdhc_xmc4xxx_config *config = dev->config;
	struct sdhc_xmc4xxx_data *data = dev->data;
	int ret;

	k_mutex_init(&data->lock);
	k_sem_init(&data->done, 0, 1);

	if (config->cd_gpio.port != NULL) {
		if (!gpio_is_ready_dt(&config->cd_gpio)) {
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&config->cd_gpio, GPIO_INPUT);
		if (ret < 0) {
			return ret;
		}
	}

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	ret = xmc4xxx_usb_clock_get();
	if (ret < 0) {
		LOG_ERR("48 MHz clock is not available (%d)", ret);
		return ret;
	}

	SCU_CLK->CLKSET = SCU_CLK_CLKSET_MMCCEN_Msk;
	/* Keep the clock running while the CPU sleeps */
	SCU_CLK->SLEEPCR |= SCU_CLK_SLEEPCR_MMCCR_Msk;
	XMC_SDMMC_Enable(config->regs);

	ret = sdhc_xmc4xxx_reset(dev);
	if (ret < 0) {
		return ret;
	}

	sdhc_xmc4xxx_init_props(dev);
	config->irq_config_func();

	return 0;
}

static DEVICE_API(sdhc, sdhc_xmc4xxx_api) = {
	.reset = sdhc_xmc4xxx_reset,
	.request = sdhc_xmc4xxx_request,
	.set_io = sdhc_xmc4xxx_set_io,
	.get_card_present = sdhc_xmc4xxx_get_card_present,
	.card_busy = sdhc_xmc4xxx_card_busy,
	.get_host_props = sdhc_xmc4xxx_get_host_props,
};

#define SDHC_XMC4XXX_INIT(n)                                                                       \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static void sdhc_xmc4xxx_irq_config_##n(void)                                              \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), sdhc_xmc4xxx_isr,           \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static const struct sdhc_xmc4xxx_config sdhc_xmc4xxx_config_##n = {                        \
		.regs = (XMC_SDMMC_t *)DT_INST_REG_ADDR(n),                                        \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.irq_config_func = sdhc_xmc4xxx_irq_config_##n,                                    \
		.common = SDHC_COMMON_CONFIG_DT_INST_INIT(n),                                      \
		.cd_gpio = GPIO_DT_SPEC_INST_GET_OR(n, cd_gpios, {0}),                             \
	};                                                                                         \
                                                                                                   \
	static struct sdhc_xmc4xxx_data sdhc_xmc4xxx_data_##n;                                     \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, sdhc_xmc4xxx_init, NULL, &sdhc_xmc4xxx_data_##n,                  \
			      &sdhc_xmc4xxx_config_##n, POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY,    \
			      &sdhc_xmc4xxx_api);

DT_INST_FOREACH_STATUS_OKAY(SDHC_XMC4XXX_INIT)
