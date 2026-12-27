/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_mspi

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/mspi.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <xmc_scu.h>
#include <xmc_spi.h>
#include <xmc_usic.h>

LOG_MODULE_REGISTER(mspi_xmc4xxx, CONFIG_MSPI_LOG_LEVEL);

/* Entries of the USIC FIFO used for each direction */
#define FIFO_DEPTH 16U
#define FIFO_SIZE  XMC_USIC_CH_FIFO_SIZE_16WORDS

#define MAX_WORD_BITS 16U
#define MAX_FIELD_LEN sizeof(uint32_t)

/* The transmit buffer location that a word is written to selects its data lines and direction */
#define LOCATION_FULL_DUPLEX 0U
#define LOCATION_OUTPUT      BIT(2)
#define LOCATION_DUAL        2U
#define LOCATION_QUAD        3U

/* Values of CCR.HPCEN, which determines the pins that are controlled by the channel */
#define PORT_CONTROL_NONE 0U
#define PORT_CONTROL_DUAL 2U
#define PORT_CONTROL_QUAD 3U

struct mspi_xmc4xxx_dev_cfg {
	uint32_t freq;
	enum mspi_io_mode io_mode;
	enum mspi_cpp_mode cpp;
	enum mspi_endian endian;
};

struct mspi_xmc4xxx_config {
	XMC_USIC_CH_t *usic;
	const struct pinctrl_dev_config *pcfg;
	struct mspi_xmc4xxx_dev_cfg *dev_cfgs;
	struct mspi_cfg mspicfg;
	uint8_t max_periph;
	uint8_t io1_src;
	uint8_t fifo_offset;
};

struct mspi_xmc4xxx_data {
	struct k_mutex lock;
	/* Peripheral that holds the controller and the thread that took it */
	const struct mspi_dev_id *dev_id;
	k_tid_t owner;
	uint32_t max_freq;
	uint32_t num_periph;
	/* Settings that are active in the hardware */
	struct mspi_xmc4xxx_dev_cfg active;
	uint8_t cmd_lines;
	uint8_t addr_lines;
	uint8_t data_lines;
	/* Chip enable that the last packet left asserted, the port is NULL if there is none */
	struct gpio_dt_spec held_ce;
};

static int mspi_xmc4xxx_lines(enum mspi_io_mode io_mode, uint8_t *cmd, uint8_t *addr, uint8_t *data)
{
	switch (io_mode) {
	case MSPI_IO_MODE_SINGLE:
		*cmd = 1U;
		*addr = 1U;
		*data = 1U;
		break;
	case MSPI_IO_MODE_DUAL:
		*cmd = 2U;
		*addr = 2U;
		*data = 2U;
		break;
	case MSPI_IO_MODE_DUAL_1_1_2:
		*cmd = 1U;
		*addr = 1U;
		*data = 2U;
		break;
	case MSPI_IO_MODE_DUAL_1_2_2:
		*cmd = 1U;
		*addr = 2U;
		*data = 2U;
		break;
	case MSPI_IO_MODE_QUAD:
		*cmd = 4U;
		*addr = 4U;
		*data = 4U;
		break;
	case MSPI_IO_MODE_QUAD_1_1_4:
		*cmd = 1U;
		*addr = 1U;
		*data = 4U;
		break;
	case MSPI_IO_MODE_QUAD_1_4_4:
		*cmd = 1U;
		*addr = 4U;
		*data = 4U;
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

static uint8_t mspi_xmc4xxx_location(const struct mspi_xmc4xxx_data *data, uint8_t lines,
				     bool output)
{
	uint8_t location;

	/* The input is not IO0 but IO1 if all phases use a single line, thus no port control */
	if (data->data_lines == 1U) {
		return LOCATION_FULL_DUPLEX;
	}

	switch (lines) {
	case 4U:
		location = LOCATION_QUAD;
		break;
	case 2U:
		location = LOCATION_DUAL;
		break;
	default:
		location = 0U;
		break;
	}

	return location | (output ? LOCATION_OUTPUT : 0U);
}

/* Wait until all words have been shifted out and the clock has stopped */
static void mspi_xmc4xxx_wait_idle(XMC_USIC_CH_t *usic)
{
	while (((usic->TRBSR & (USIC_CH_TRBSR_TEMPTY_Msk | USIC_CH_TRBSR_TBUS_Msk)) !=
		USIC_CH_TRBSR_TEMPTY_Msk) ||
	       ((usic->TCSR & USIC_CH_TCSR_TDV_Msk) != 0U) ||
	       ((usic->PSR_SSCMode & USIC_CH_PSR_SSCMode_MSLS_Msk) != 0U)) {
	}
}

/*
 * Words are also received while sending. As nothing reads these, the receive FIFO and the receive
 * buffers of the shift unit can both be full, and the latter move to the FIFO once it is flushed.
 */
static void mspi_xmc4xxx_discard_received(XMC_USIC_CH_t *usic)
{
	while (((usic->TRBSR & (USIC_CH_TRBSR_REMPTY_Msk | USIC_CH_TRBSR_RBUS_Msk)) !=
		USIC_CH_TRBSR_REMPTY_Msk) ||
	       ((usic->RBUFSR & (USIC_CH_RBUFSR_RDV0_Msk | USIC_CH_RBUFSR_RDV1_Msk)) != 0U)) {
		XMC_USIC_CH_RXFIFO_Flush(usic);
	}
}

/* The word length can only be changed while the channel is idle */
static void mspi_xmc4xxx_set_word_bits(XMC_USIC_CH_t *usic, uint8_t bits)
{
	XMC_SPI_CH_SetWordLength(usic, bits);
}

static void mspi_xmc4xxx_put(XMC_USIC_CH_t *usic, uint8_t location, uint16_t word)
{
	while (XMC_USIC_CH_TXFIFO_IsFull(usic)) {
	}

	usic->IN[location] = word;
}

static void mspi_xmc4xxx_send(const struct device *dev, const uint8_t *buf, uint32_t len,
			      uint8_t lines)
{
	const struct mspi_xmc4xxx_config *config = dev->config;
	XMC_USIC_CH_t *usic = config->usic;
	uint8_t location = mspi_xmc4xxx_location(dev->data, lines, true);

	if (len >= sizeof(uint16_t)) {
		mspi_xmc4xxx_set_word_bits(usic, 16U);
		for (; len >= sizeof(uint16_t); len -= sizeof(uint16_t)) {
			mspi_xmc4xxx_put(usic, location, sys_get_be16(buf));
			buf += sizeof(uint16_t);
		}
		mspi_xmc4xxx_wait_idle(usic);
	}

	if (len > 0U) {
		mspi_xmc4xxx_set_word_bits(usic, 8U);
		mspi_xmc4xxx_put(usic, location, *buf);
		mspi_xmc4xxx_wait_idle(usic);
	}
}

static void mspi_xmc4xxx_receive_words(XMC_USIC_CH_t *usic, uint8_t *buf, uint32_t count,
				       uint8_t location, bool wide)
{
	uint32_t to_send = count;

	/*
	 * The clock only runs for requested words, thus there is no overrun as long as the receive
	 * FIFO can take all of them. The transmit FIFO has the same size, so it cannot overflow.
	 */
	while (count > 0U) {
		if ((to_send > 0U) && ((count - to_send) < FIFO_DEPTH)) {
			usic->IN[location] = UINT16_MAX;
			to_send--;
		}

		if ((usic->TRBSR & USIC_CH_TRBSR_REMPTY_Msk) == 0U) {
			uint16_t word = usic->OUTR;

			if (wide) {
				sys_put_be16(word, buf);
				buf += sizeof(uint16_t);
			} else {
				*buf++ = (uint8_t)word;
			}
			count--;
		}
	}

	mspi_xmc4xxx_wait_idle(usic);
}

static void mspi_xmc4xxx_receive(const struct device *dev, uint8_t *buf, uint32_t len,
				 uint8_t lines)
{
	const struct mspi_xmc4xxx_config *config = dev->config;
	XMC_USIC_CH_t *usic = config->usic;
	uint8_t location = mspi_xmc4xxx_location(dev->data, lines, false);
	uint32_t wide_len = ROUND_DOWN(len, sizeof(uint16_t));

	mspi_xmc4xxx_discard_received(usic);

	if (wide_len > 0U) {
		mspi_xmc4xxx_set_word_bits(usic, 16U);
		mspi_xmc4xxx_receive_words(usic, buf, wide_len / sizeof(uint16_t), location, true);
	}

	if (len > wide_len) {
		mspi_xmc4xxx_set_word_bits(usic, 8U);
		mspi_xmc4xxx_receive_words(usic, &buf[wide_len], 1U, location, false);
	}
}

static void mspi_xmc4xxx_dummy(const struct device *dev, uint32_t cycles, uint8_t lines,
			       bool output)
{
	const struct mspi_xmc4xxx_config *config = dev->config;
	XMC_USIC_CH_t *usic = config->usic;
	uint8_t location = mspi_xmc4xxx_location(dev->data, lines, output);

	while (cycles > 0U) {
		uint32_t now = MIN(cycles, MAX_WORD_BITS / lines);

		mspi_xmc4xxx_set_word_bits(usic, now * lines);
		mspi_xmc4xxx_put(usic, location, UINT16_MAX);
		mspi_xmc4xxx_wait_idle(usic);
		cycles -= now;
	}
}

static void mspi_xmc4xxx_send_field(const struct device *dev, uint32_t val, uint8_t len,
				    uint8_t lines)
{
	const struct mspi_xmc4xxx_data *data = dev->data;
	uint8_t bytes[MAX_FIELD_LEN];

	if (data->active.endian == MSPI_XFER_LITTLE_ENDIAN) {
		sys_put_le32(val, bytes);
		mspi_xmc4xxx_send(dev, bytes, len, lines);
	} else {
		sys_put_be32(val, bytes);
		mspi_xmc4xxx_send(dev, &bytes[sizeof(bytes) - len], len, lines);
	}
}

static void mspi_xmc4xxx_release_ce(struct mspi_xmc4xxx_data *data)
{
	if (data->held_ce.port != NULL) {
		(void)gpio_pin_set_dt(&data->held_ce, 0);
		data->held_ce.port = NULL;
	}
}

static void mspi_xmc4xxx_packet(const struct device *dev, const struct gpio_dt_spec *ce,
				const struct mspi_xfer *xfer, const struct mspi_xfer_packet *pkt)
{
	struct mspi_xmc4xxx_data *data = dev->data;
	uint32_t dummy = (pkt->dir == MSPI_RX) ? xfer->rx_dummy : xfer->tx_dummy;

	if (ce->port != NULL) {
		(void)gpio_pin_set_dt(ce, 1);
	}

	if (xfer->ce_sw_ctrl.delay > 0U) {
		k_busy_wait(xfer->ce_sw_ctrl.delay);
	}

	mspi_xmc4xxx_send_field(dev, pkt->cmd, xfer->cmd_length, data->cmd_lines);
	mspi_xmc4xxx_send_field(dev, pkt->address, xfer->addr_length, data->addr_lines);

	if (pkt->dir == MSPI_RX) {
		/*
		 * Drive the lines high in all but the last dummy cycle. Devices that expect
		 * mode bits in these cycles then stay in their normal command mode.
		 */
		if (dummy > 1U) {
			mspi_xmc4xxx_dummy(dev, dummy - 1U, data->data_lines, true);
			dummy = 1U;
		}
		mspi_xmc4xxx_dummy(dev, dummy, data->data_lines, false);
		mspi_xmc4xxx_receive(dev, pkt->data_buf, pkt->num_bytes, data->data_lines);
	} else {
		mspi_xmc4xxx_dummy(dev, dummy, data->data_lines, true);
		mspi_xmc4xxx_send(dev, pkt->data_buf, pkt->num_bytes, data->data_lines);
	}

	if (xfer->hold_ce) {
		data->held_ce = *ce;
		return;
	}

	if (xfer->ce_sw_ctrl.delay > 0U) {
		k_busy_wait(xfer->ce_sw_ctrl.delay);
	}

	if (ce->port != NULL) {
		(void)gpio_pin_set_dt(ce, 0);
	}
	data->held_ce.port = NULL;
}

static int mspi_xmc4xxx_xfer_check(const struct mspi_xfer *xfer)
{
	if (xfer->async) {
		LOG_ERR("Asynchronous transfers are not supported");
		return -ENOTSUP;
	}

	if (xfer->xfer_mode != MSPI_PIO) {
		LOG_ERR("Only PIO transfers are supported");
		return -ENOTSUP;
	}

	if ((xfer->packets == NULL) || (xfer->num_packet == 0U) ||
	    (xfer->cmd_length > MAX_FIELD_LEN) || (xfer->addr_length > MAX_FIELD_LEN)) {
		return -EINVAL;
	}

	for (uint32_t i = 0U; i < xfer->num_packet; i++) {
		const struct mspi_xfer_packet *pkt = &xfer->packets[i];

		if ((pkt->num_bytes > 0U) && (pkt->data_buf == NULL)) {
			return -EINVAL;
		}
	}

	return 0;
}

static int mspi_xmc4xxx_transceive(const struct device *dev, const struct mspi_dev_id *dev_id,
				   const struct mspi_xfer *xfer)
{
	struct mspi_xmc4xxx_data *data = dev->data;
	const struct gpio_dt_spec *ce =
		(xfer->ce_sw_ctrl.gpio.port != NULL) ? &xfer->ce_sw_ctrl.gpio : &dev_id->ce;
	int ret;

	if ((dev_id != data->dev_id) || (data->owner != k_current_get())) {
		LOG_ERR("The device does not hold the controller");
		return -ESTALE;
	}

	ret = mspi_xmc4xxx_xfer_check(xfer);
	if (ret < 0) {
		return ret;
	}

	/* A held chip enable stays asserted only if this transfer uses the same line */
	if ((data->held_ce.port != ce->port) || (data->held_ce.pin != ce->pin)) {
		mspi_xmc4xxx_release_ce(data);
	}

	if ((xfer->ce_sw_ctrl.gpio.port != NULL) && (data->held_ce.port == NULL)) {
		ret = gpio_pin_configure_dt(&xfer->ce_sw_ctrl.gpio, GPIO_OUTPUT_INACTIVE);
		if (ret < 0) {
			return ret;
		}
	}

	for (uint32_t i = 0U; i < xfer->num_packet; i++) {
		mspi_xmc4xxx_packet(dev, ce, xfer, &xfer->packets[i]);
	}

	return 0;
}

static int mspi_xmc4xxx_dev_cfg_check(const struct device *dev, const struct mspi_dev_id *dev_id,
				      const enum mspi_dev_cfg_mask param_mask,
				      const struct mspi_dev_cfg *cfg)
{
	const struct mspi_xmc4xxx_data *data = dev->data;
	uint8_t lines;

	if (dev_id->dev_idx >= data->num_periph) {
		LOG_ERR("Invalid device index %u", dev_id->dev_idx);
		return -ENODEV;
	}

	if ((param_mask & MSPI_DEVICE_CONFIG_IO_MODE) &&
	    (mspi_xmc4xxx_lines(cfg->io_mode, &lines, &lines, &lines) < 0)) {
		LOG_ERR("Unsupported io_mode %d", cfg->io_mode);
		return -ENOTSUP;
	}

	if ((param_mask & MSPI_DEVICE_CONFIG_DATA_RATE) &&
	    (cfg->data_rate != MSPI_DATA_RATE_SINGLE)) {
		LOG_ERR("Only single data rate is supported");
		return -ENOTSUP;
	}

	if ((param_mask & MSPI_DEVICE_CONFIG_CPP) && (cfg->cpp > MSPI_CPP_MODE_3)) {
		LOG_ERR("Invalid cpp %d", cfg->cpp);
		return -EINVAL;
	}

	if ((param_mask & MSPI_DEVICE_CONFIG_CE_POL) && (dev_id->ce.port != NULL) &&
	    (((dev_id->ce.dt_flags & GPIO_ACTIVE_LOW) != 0U) !=
	     (cfg->ce_polarity == MSPI_CE_ACTIVE_LOW))) {
		LOG_ERR("ce_polarity does not match the CE GPIO flags");
		return -EINVAL;
	}

	if ((param_mask & MSPI_DEVICE_CONFIG_DQS) && cfg->dqs_enable) {
		LOG_ERR("DQS is not supported");
		return -ENOTSUP;
	}

	if ((param_mask & MSPI_DEVICE_CONFIG_FREQUENCY) &&
	    ((cfg->freq == 0U) || (cfg->freq > data->max_freq))) {
		LOG_ERR("Unsupported frequency %u, the maximum is %u", cfg->freq, data->max_freq);
		return -ENOTSUP;
	}

	return 0;
}

/* Select the highest frequency that does not exceed the requested one */
static void mspi_xmc4xxx_set_frequency(XMC_USIC_CH_t *usic, uint32_t freq)
{
	/* The baud rate generator toggles the shift clock, hence the factor of two */
	uint32_t div = DIV_ROUND_UP(XMC_SCU_CLOCK_GetPeripheralClockFrequency(), 2U * freq);
	uint32_t pdiv_max = USIC_CH_BRG_PDIV_Msk >> USIC_CH_BRG_PDIV_Pos;
	uint32_t step_max = USIC_CH_FDR_STEP_Msk >> USIC_CH_FDR_STEP_Pos;
	uint32_t prescaler = MIN(DIV_ROUND_UP(div, pdiv_max + 1U), step_max + 1U);
	uint32_t pdiv = MIN(DIV_ROUND_UP(div, prescaler) - 1U, pdiv_max);

	usic->FDR = XMC_USIC_CH_BRG_CLOCK_DIVIDER_MODE_NORMAL |
		    ((step_max + 1U - prescaler) << USIC_CH_FDR_STEP_Pos);
	usic->BRG = (usic->BRG & ~(USIC_CH_BRG_DCTQ_Msk | USIC_CH_BRG_PDIV_Msk |
				   USIC_CH_BRG_PCTQ_Msk | USIC_CH_BRG_PPPEN_Msk)) |
		    (1U << USIC_CH_BRG_DCTQ_Pos) | (pdiv << USIC_CH_BRG_PDIV_Pos);
}

static void mspi_xmc4xxx_apply(const struct device *dev, const struct mspi_xmc4xxx_dev_cfg *cfg)
{
	static const uint32_t clock_modes[] = {
		[MSPI_CPP_MODE_0] = XMC_SPI_CH_BRG_SHIFT_CLOCK_PASSIVE_LEVEL_0_DELAY_ENABLED,
		[MSPI_CPP_MODE_1] = XMC_SPI_CH_BRG_SHIFT_CLOCK_PASSIVE_LEVEL_0_DELAY_DISABLED,
		[MSPI_CPP_MODE_2] = XMC_SPI_CH_BRG_SHIFT_CLOCK_PASSIVE_LEVEL_1_DELAY_ENABLED,
		[MSPI_CPP_MODE_3] = XMC_SPI_CH_BRG_SHIFT_CLOCK_PASSIVE_LEVEL_1_DELAY_DISABLED,
	};
	const struct mspi_xmc4xxx_config *config = dev->config;
	struct mspi_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;
	uint32_t port_control;

	(void)mspi_xmc4xxx_lines(cfg->io_mode, &data->cmd_lines, &data->addr_lines,
				 &data->data_lines);

	switch (data->data_lines) {
	case 4U:
		port_control = PORT_CONTROL_QUAD;
		break;
	case 2U:
		port_control = PORT_CONTROL_DUAL;
		break;
	default:
		port_control = PORT_CONTROL_NONE;
		break;
	}

	usic->CCR = (usic->CCR & ~USIC_CH_CCR_HPCEN_Msk) | (port_control << USIC_CH_CCR_HPCEN_Pos);

	if ((cfg->freq != data->active.freq) || (cfg->cpp != data->active.cpp)) {
		(void)XMC_SPI_CH_Stop(usic);
		if (cfg->freq > 0U) {
			mspi_xmc4xxx_set_frequency(usic, cfg->freq);
		}
		XMC_SPI_CH_ConfigureShiftClockOutput(usic, clock_modes[cfg->cpp],
						     XMC_SPI_CH_BRG_SHIFT_CLOCK_OUTPUT_SCLK);
		XMC_SPI_CH_Start(usic);
	}

	data->active = *cfg;
}

static int mspi_xmc4xxx_dev_config(const struct device *dev, const struct mspi_dev_id *dev_id,
				   const enum mspi_dev_cfg_mask param_mask,
				   const struct mspi_dev_cfg *cfg)
{
	const struct mspi_xmc4xxx_config *config = dev->config;
	struct mspi_xmc4xxx_data *data = dev->data;
	struct mspi_xmc4xxx_dev_cfg *dev_cfg;
	int ret;

	ret = mspi_xmc4xxx_dev_cfg_check(dev, dev_id, param_mask, cfg);
	if (ret < 0) {
		return ret;
	}

	if ((data->dev_id != dev_id) || (data->owner != k_current_get())) {
		/* The mutex can be locked again by its owner, but would not be released then */
		if ((data->dev_id != NULL) && (data->owner == k_current_get())) {
			LOG_ERR("Device %u has not released the controller", data->dev_id->dev_idx);
			return -EBUSY;
		}

		ret = k_mutex_lock(&data->lock, K_MSEC(CONFIG_MSPI_COMPLETION_TIMEOUT_TOLERANCE));
		if (ret < 0) {
			LOG_ERR("The controller is busy");
			return -EBUSY;
		}

		data->dev_id = dev_id;
		data->owner = k_current_get();
	}

	dev_cfg = &config->dev_cfgs[dev_id->dev_idx];

	if (param_mask & MSPI_DEVICE_CONFIG_FREQUENCY) {
		dev_cfg->freq = cfg->freq;
	}
	if (param_mask & MSPI_DEVICE_CONFIG_IO_MODE) {
		dev_cfg->io_mode = cfg->io_mode;
	}
	if (param_mask & MSPI_DEVICE_CONFIG_CPP) {
		dev_cfg->cpp = cfg->cpp;
	}
	if (param_mask & MSPI_DEVICE_CONFIG_ENDIAN) {
		dev_cfg->endian = cfg->endian;
	}

	mspi_xmc4xxx_apply(dev, dev_cfg);

	return 0;
}

static int mspi_xmc4xxx_get_channel_status(const struct device *dev, uint8_t ch)
{
	struct mspi_xmc4xxx_data *data = dev->data;

	ARG_UNUSED(ch);

	if (data->dev_id == NULL) {
		return 0;
	}

	if (data->owner != k_current_get()) {
		return -EBUSY;
	}

	mspi_xmc4xxx_release_ce(data);
	data->dev_id = NULL;
	data->owner = NULL;

	return k_mutex_unlock(&data->lock);
}

static void mspi_xmc4xxx_setup(const struct device *dev)
{
	const XMC_SPI_CH_CONFIG_t spi_cfg = {
		.baudrate = MHZ(1),
	};
	const struct mspi_xmc4xxx_config *config = dev->config;
	struct mspi_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;

	XMC_SPI_CH_Init(usic, &spi_cfg);
	/* End the frame when there is no data. The chip enable does not depend on it. */
	XMC_SPI_CH_DisableFEM(usic);
	XMC_SPI_CH_SetBitOrderMsbFirst(usic);

	/* The source of IO0 only matters if there is no port control, where IO1 is the input */
	XMC_SPI_CH_SetInputSource(usic, XMC_SPI_CH_INPUT_DIN0, config->io1_src);
	XMC_SPI_CH_SetInputSource(usic, XMC_SPI_CH_INPUT_DIN1, 0U);
	XMC_SPI_CH_SetInputSource(usic, XMC_SPI_CH_INPUT_DIN2, 0U);
	XMC_SPI_CH_SetInputSource(usic, XMC_SPI_CH_INPUT_DIN3, 0U);

	XMC_USIC_CH_TXFIFO_Configure(usic, config->fifo_offset, FIFO_SIZE, 1U);
	XMC_USIC_CH_RXFIFO_Configure(usic, config->fifo_offset + FIFO_DEPTH, FIFO_SIZE, 0U);
	XMC_USIC_CH_TXFIFO_Flush(usic);
	XMC_USIC_CH_RXFIFO_Flush(usic);

	XMC_SPI_CH_Start(usic);

	/* Make sure that the next device configuration is applied */
	data->active = (struct mspi_xmc4xxx_dev_cfg){0};
}

static int mspi_xmc4xxx_config(const struct mspi_dt_spec *spec)
{
	const struct mspi_cfg *mspicfg = &spec->config;
	const struct device *dev = spec->bus;
	const struct mspi_xmc4xxx_config *config = dev->config;
	struct mspi_xmc4xxx_data *data = dev->data;
	int ret;

	if ((mspicfg->op_mode != MSPI_OP_MODE_CONTROLLER) ||
	    (mspicfg->duplex != MSPI_HALF_DUPLEX) || mspicfg->dqs_support) {
		LOG_ERR("Only half duplex controller mode without DQS is supported");
		return -ENOTSUP;
	}

	if (mspicfg->num_periph > config->max_periph) {
		LOG_ERR("Only %u peripherals can be configured", config->max_periph);
		return -ENOTSUP;
	}

	if ((mspicfg->num_ce_gpios != 0U) &&
	    ((mspicfg->ce_group == NULL) || (mspicfg->num_ce_gpios < mspicfg->num_periph))) {
		LOG_ERR("CE GPIOs are missing");
		return -EINVAL;
	}

	ret = k_mutex_lock(&data->lock, K_MSEC(CONFIG_MSPI_COMPLETION_TIMEOUT_TOLERANCE));
	if (ret < 0) {
		LOG_ERR("The controller is busy");
		return -EBUSY;
	}

	mspi_xmc4xxx_release_ce(data);

	for (uint32_t i = 0U; i < mspicfg->num_ce_gpios; i++) {
		if (!gpio_is_ready_dt(&mspicfg->ce_group[i])) {
			ret = -ENODEV;
			goto out;
		}

		ret = gpio_pin_configure_dt(&mspicfg->ce_group[i], GPIO_OUTPUT_INACTIVE);
		if (ret < 0) {
			goto out;
		}
	}

	mspi_xmc4xxx_setup(dev);

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		goto out;
	}

	data->max_freq = mspicfg->max_freq;
	data->num_periph = mspicfg->num_periph;

out:
	(void)k_mutex_unlock(&data->lock);

	return ret;
}

static int mspi_xmc4xxx_init(const struct device *dev)
{
	const struct mspi_xmc4xxx_config *config = dev->config;
	struct mspi_xmc4xxx_data *data = dev->data;
	const struct mspi_dt_spec spec = {
		.bus = dev,
		.config = config->mspicfg,
	};

	k_mutex_init(&data->lock);

	return mspi_xmc4xxx_config(&spec);
}

static DEVICE_API(mspi, mspi_xmc4xxx_api) = {
	.config = mspi_xmc4xxx_config,
	.dev_config = mspi_xmc4xxx_dev_config,
	.get_channel_status = mspi_xmc4xxx_get_channel_status,
	.transceive = mspi_xmc4xxx_transceive,
};

/* Peripherals are indexed by reg */
#define MSPI_XMC4XXX_CHECK_CHILD(node_id)                                                          \
	BUILD_ASSERT(DT_REG_ADDR(node_id) < DT_CHILD_NUM(DT_PARENT(node_id)),                      \
		     "peripheral reg must be below the number of children");

#define MSPI_XMC4XXX_DEFINE(inst)                                                                  \
	BUILD_ASSERT(DT_INST_PROP(inst, fifo_start_offset) % FIFO_DEPTH == 0,                      \
		     "fifo-start-offset must be a multiple of the FIFO size");                     \
	BUILD_ASSERT(DT_INST_PROP(inst, fifo_start_offset) + 2 * FIFO_DEPTH <= 64,                 \
		     "the FIFOs must fit into the FIFO buffer");                                   \
	DT_INST_FOREACH_CHILD(inst, MSPI_XMC4XXX_CHECK_CHILD)                                      \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
                                                                                                   \
	static struct gpio_dt_spec mspi_xmc4xxx_ce_##inst[] =                                      \
		MSPI_CE_GPIOS_DT_SPEC_INST_GET(inst);                                              \
                                                                                                   \
	static struct mspi_xmc4xxx_dev_cfg                                                         \
		mspi_xmc4xxx_dev_cfgs_##inst[MAX(1, DT_INST_CHILD_NUM(inst))];                     \
                                                                                                   \
	static const struct mspi_xmc4xxx_config mspi_xmc4xxx_config_##inst = {                     \
		.usic = (XMC_USIC_CH_t *)DT_INST_REG_ADDR(inst),                                   \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
		.dev_cfgs = mspi_xmc4xxx_dev_cfgs_##inst,                                          \
		.max_periph = ARRAY_SIZE(mspi_xmc4xxx_dev_cfgs_##inst),                            \
		.io1_src = DT_INST_ENUM_IDX(inst, io1_src),                                        \
		.fifo_offset = DT_INST_PROP(inst, fifo_start_offset),                              \
		.mspicfg =                                                                         \
			{                                                                          \
				.channel_num = inst,                                               \
				.op_mode = DT_INST_ENUM_IDX_OR(inst, op_mode,                      \
							       MSPI_OP_MODE_CONTROLLER),           \
				.duplex = DT_INST_ENUM_IDX_OR(inst, duplex, MSPI_HALF_DUPLEX),     \
				.dqs_support = DT_INST_PROP(inst, dqs_support),                    \
				.sw_multi_periph = DT_INST_PROP(inst, software_multiperipheral),   \
				.ce_group = mspi_xmc4xxx_ce_##inst,                                \
				.num_ce_gpios = ARRAY_SIZE(mspi_xmc4xxx_ce_##inst),                \
				.num_periph = DT_INST_CHILD_NUM(inst),                             \
				.max_freq = DT_INST_PROP(inst, clock_frequency),                   \
			},                                                                         \
	};                                                                                         \
                                                                                                   \
	static struct mspi_xmc4xxx_data mspi_xmc4xxx_data_##inst;                                  \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, mspi_xmc4xxx_init, NULL, &mspi_xmc4xxx_data_##inst,            \
			      &mspi_xmc4xxx_config_##inst, POST_KERNEL, CONFIG_MSPI_INIT_PRIORITY, \
			      &mspi_xmc4xxx_api);

DT_INST_FOREACH_STATUS_OKAY(MSPI_XMC4XXX_DEFINE)
