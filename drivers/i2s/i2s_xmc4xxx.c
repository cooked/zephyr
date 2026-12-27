/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief I2S driver for the USIC channels of the Infineon XMC4xxx series
 *
 * The channel has one shift unit, so both streams share the clocks and the frame format. Data is
 * moved by the interrupt handler. DMA cannot be used for transmitting, as the audio channel of a
 * word is selected by the address it is written to.
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_i2s

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <xmc_i2s.h>
#include <xmc_scu.h>
#include <xmc_usic.h>

LOG_MODULE_REGISTER(i2s_xmc4xxx, CONFIG_I2S_LOG_LEVEL);

#define USIC_IRQ_MIN  84
#define USIC_IRQ_MAX  101
#define IRQS_PER_USIC 6

/* Entries of the FIFO buffer of a USIC */
#define FIFO_BUFFER_SIZE 64U

/* Input of the DX stages that is not connected to a pin */
#define INPUT_NONE     0xffU
#define INPUT_LOOPBACK 6U /* DOUT0 of the same channel at DX0 */
#define INPUT_HIGH     7U /* constant level */

/* Locations of the transmit FIFO input. The location selects the level of the word address. */
#define TX_LEFT  0U
#define TX_RIGHT 16U

/* Receive control information in the output register of the receive FIFO */
#define RX_FIRST BIT(16) /* first USIC word after a change of the word address */
#define RX_HIGH  BIT(20) /* level of the word address */

/* The last word is finished within 3 us */
#define FINISH_TIMEOUT_US 100U

/* Polls of a status register, which take longer than one frame at 8 kHz */
#define EDGE_POLL_COUNT 5000U

#define STEP_MAX 1023U
#define PDIV_MAX 1023U

struct i2s_xmc4xxx_item {
	void *block;
	size_t size;
};

struct i2s_xmc4xxx_config {
	XMC_USIC_CH_t *usic;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_configure)(void);
	uint16_t mclk_fs;
	uint8_t service_request;
	uint8_t fifo_offset;
	/* Entries of the FIFO for each direction */
	uint8_t fifo_size;
	uint8_t din_src;
	uint8_t sck_src;
	uint8_t ws_src;
};

struct i2s_xmc4xxx_stream {
	struct i2s_config cfg;
	struct k_msgq queue;
	enum i2s_state state;
	/* Block that is transferred, NULL if there is none */
	uint8_t *block;
	size_t size;
	size_t pos;
};

/* Settings of the channel, which are common to both streams */
struct i2s_xmc4xxx_bus {
	uint32_t frame_clk_freq;
	uint8_t word_size;
	uint8_t format;
	bool controller;
	bool loopback;
};

struct i2s_xmc4xxx_data {
	struct k_spinlock lock;
	struct i2s_xmc4xxx_stream rx;
	struct i2s_xmc4xxx_stream tx;
	struct i2s_xmc4xxx_item rx_items[CONFIG_I2S_XMC4XXX_RX_BLOCK_COUNT];
	struct i2s_xmc4xxx_item tx_items[CONFIG_I2S_XMC4XXX_TX_BLOCK_COUNT];
	struct i2s_xmc4xxx_bus bus;
	bool bus_on;
	/* The start of a frame has been found */
	bool rx_synced;
	/* The reception continues until all data is sent */
	bool rx_drain;
	/* The transmission begins with the next frame, as the bus was already running */
	bool tx_wait_frame;
	/* The changes of the word address are too slow for being polled */
	bool tx_slow_clock;
	/* No further blocks are sent after the current one */
	bool tx_stop;
	/* There was no more data for the transmit FIFO */
	bool tx_exhausted;
	/* The last word has left the transmit buffer */
	bool tx_empty;
};

static bool stream_active(const struct i2s_xmc4xxx_stream *stream)
{
	return stream->state == I2S_STATE_RUNNING || stream->state == I2S_STATE_STOPPING;
}

static bool stream_is_controller(const struct i2s_xmc4xxx_stream *stream)
{
	return stream->state != I2S_STATE_NOT_READY &&
	       (stream->cfg.options & I2S_OPT_BIT_CLK_TARGET) == 0U;
}

static void stream_free_block(struct i2s_xmc4xxx_stream *stream)
{
	if (stream->block != NULL) {
		k_mem_slab_free(stream->cfg.mem_slab, stream->block);
		stream->block = NULL;
	}
}

static void stream_purge(struct i2s_xmc4xxx_stream *stream)
{
	struct i2s_xmc4xxx_item item;

	stream_free_block(stream);

	while (k_msgq_get(&stream->queue, &item, K_NO_WAIT) == 0) {
		k_mem_slab_free(stream->cfg.mem_slab, item.block);
	}
}

static bool is_left_justified(const struct i2s_xmc4xxx_bus *bus)
{
	return (bus->format & I2S_FMT_DATA_FORMAT_MASK) == I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED;
}

/* Samples are stored in 1, 2 or 4 bytes */
static size_t sample_bytes(uint8_t word_size)
{
	return (word_size == 24U) ? 4U : word_size / 8U;
}

/* The USIC has words of up to 16 bits. Longer samples are split into two words. */
static uint8_t words_per_sample(uint8_t word_size)
{
	return (word_size > 16U) ? 2U : 1U;
}

/*
 * Clock settings
 */

static int set_clocks(const struct device *dev, const struct i2s_xmc4xxx_bus *bus)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	XMC_USIC_CH_t *usic = config->usic;
	uint32_t f_periph = XMC_SCU_CLOCK_GetPeripheralClockFrequency();
	uint32_t best_error = UINT32_MAX;
	uint32_t best_step = 0U;
	uint32_t best_pdiv = 0U;
	uint32_t pdiv_min = 0U;
	uint32_t pdiv_max = PDIV_MAX;
	/* Ratio of the input frequency of the baud rate generator to the bit clock for PDIV = 0 */
	uint32_t ratio = 2U;
	uint32_t bit_clk = 2U * bus->word_size * bus->frame_clk_freq;
	uint32_t brg = 0U;
	uint32_t pctq;

	if (bus->controller) {
		if (config->mclk_fs != 0U) {
			if ((config->mclk_fs % (4U * bus->word_size)) != 0U) {
				LOG_ERR("mclk-fs is not a multiple of 4 * %u", bus->word_size);
				return -EINVAL;
			}
			pdiv_min = config->mclk_fs / (4U * bus->word_size) - 1U;
			pdiv_max = pdiv_min;
			ratio = 4U;
			brg |= USIC_CH_BRG_PPPEN_Msk;
		}

		for (uint32_t pdiv = pdiv_min; pdiv <= pdiv_max; pdiv++) {
			uint64_t clk = (uint64_t)bit_clk * ratio * (pdiv + 1U);
			uint32_t step = (uint32_t)DIV_ROUND_CLOSEST(clk * 1024U, f_periph);
			uint64_t actual;
			uint32_t error;

			if (step > STEP_MAX) {
				break;
			}

			/* Deviation from the wanted frequency in ppm */
			actual = (uint64_t)step * f_periph;
			clk *= 1024U;
			error = (uint32_t)(((actual > clk) ? actual - clk : clk - actual) *
					   1000000U / clk);
			if (step != 0U && error < best_error) {
				best_error = error;
				best_step = step;
				best_pdiv = pdiv;
			}
		}

		if (best_error > 10000U) {
			LOG_ERR("Frame clock of %u Hz is not possible", bus->frame_clk_freq);
			return -EINVAL;
		}
	}

	/* The word address changes after (PCTQ + 1) * (DCTQ + 1) bit clocks */
	pctq = (bus->word_size > 16U) ? 2U : 1U;
	brg |= (2U << USIC_CH_BRG_CTQSEL_Pos) | ((pctq - 1U) << USIC_CH_BRG_PCTQ_Pos) |
	       ((bus->word_size / pctq - 1U) << USIC_CH_BRG_DCTQ_Pos) |
	       (best_pdiv << USIC_CH_BRG_PDIV_Pos);

	/* The data has to change with the falling edge, while SCLK begins with the rising edge */
	if ((bus->format & I2S_FMT_BIT_CLK_INV) == 0U) {
		brg |= 1U << USIC_CH_BRG_SCLKCFG_Pos;
	}

	usic->BRG = brg;
	usic->FDR = (2U << USIC_CH_FDR_DM_Pos) | (best_step << USIC_CH_FDR_STEP_Pos);

	return 0;
}

/*
 * Transmission
 */

static void tx_write_frames(XMC_USIC_CH_t *usic, uint8_t word_size, const uint8_t *src,
			    size_t frames)
{
	volatile uint32_t *left = &usic->IN[TX_LEFT];
	volatile uint32_t *right = &usic->IN[TX_RIGHT];
	const uint16_t *src16 = (const uint16_t *)src;
	const uint32_t *src32 = (const uint32_t *)src;

	switch (word_size) {
	case 8:
		for (; frames > 0U; frames--) {
			*left = *src++;
			*right = *src++;
		}
		break;
	case 16:
		for (; frames > 0U; frames--) {
			*left = *src16++;
			*right = *src16++;
		}
		break;
	case 24:
		/* The shift unit ignores the upper bits */
		for (; frames > 0U; frames--) {
			*left = *src32 >> 12;
			*left = *src32++;
			*right = *src32 >> 12;
			*right = *src32++;
		}
		break;
	default:
		for (; frames > 0U; frames--) {
			*left = *src32 >> 16;
			*left = *src32++;
			*right = *src32 >> 16;
			*right = *src32++;
		}
		break;
	}
}

static uint32_t tx_fifo_level(XMC_USIC_CH_t *usic)
{
	return (usic->TRBSR & USIC_CH_TRBSR_TBFLVL_Msk) >> USIC_CH_TRBSR_TBFLVL_Pos;
}

/* No word is waiting for its transmission. The last one can still be in the shift register. */
static bool tx_is_empty(XMC_USIC_CH_t *usic)
{
	return (usic->TRBSR & (USIC_CH_TRBSR_TEMPTY_Msk | USIC_CH_TRBSR_TBUS_Msk)) ==
		       USIC_CH_TRBSR_TEMPTY_Msk &&
	       (usic->TCSR & USIC_CH_TCSR_TDV_Msk) == 0U;
}

static bool tx_has_data(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;

	return stream_active(&data->tx) && !(data->tx_exhausted && tx_is_empty(config->usic));
}

static void tx_flush(XMC_USIC_CH_t *usic)
{
	/* A word can move from the FIFO to the transmit buffer in between */
	do {
		XMC_USIC_CH_TXFIFO_Flush(usic);
		usic->FMR = 2U << USIC_CH_FMR_MTDV_Pos;
	} while (!tx_is_empty(usic));
}

/*
 * Interrupt at the changes of the word address. The generator of the word address has its own
 * events, and the DX2 stage only detects the changes of an external signal.
 */
#define WA_EVENT_ENABLE                                                                            \
	(USIC_CH_PCR_IISMode_WAREIEN_Msk | USIC_CH_PCR_IISMode_WAFEIEN_Msk |                       \
	 USIC_CH_PCR_IISMode_DX2TIEN_Msk)
#define WA_EVENT_FLAGS                                                                             \
	(USIC_CH_PSR_IISMode_WARE_Msk | USIC_CH_PSR_IISMode_WAFE_Msk |                             \
	 USIC_CH_PSR_IISMode_DX2TEV_Msk)

static void wa_event_enable(XMC_USIC_CH_t *usic, bool enable)
{
	if (enable) {
		usic->PSCR = WA_EVENT_FLAGS;
		usic->PCR_IISMode |= WA_EVENT_ENABLE;
	} else {
		usic->PCR_IISMode &= ~WA_EVENT_ENABLE;
	}
}

/* Returns true if the word address has changed. right is its level then. */
static bool wa_event_get(XMC_USIC_CH_t *usic, bool *right)
{
	uint32_t status;

	if ((usic->PCR_IISMode & WA_EVENT_ENABLE) == 0U) {
		return false;
	}

	status = usic->PSR_IISMode;
	usic->PSCR = status & WA_EVENT_FLAGS;

	switch (status & WA_EVENT_FLAGS) {
	case 0U:
		return false;
	case USIC_CH_PSR_IISMode_WARE_Msk:
		*right = true;
		break;
	case USIC_CH_PSR_IISMode_WAFE_Msk:
		*right = false;
		break;
	case USIC_CH_PSR_IISMode_DX2TEV_Msk:
		*right = (status & USIC_CH_PSR_IISMode_DX2S_Msk) != 0U;
		break;
	default:
		/* Served late, both edges have occurred */
		*right = (status & USIC_CH_PSR_IISMode_WA_Msk) != 0U;
		break;
	}

	return true;
}

/* Takes a block from the queue. Returns false if there is none. */
static bool tx_next_block(struct i2s_xmc4xxx_data *data)
{
	struct i2s_xmc4xxx_item item;

	if (k_msgq_get(&data->tx.queue, &item, K_NO_WAIT) != 0) {
		return false;
	}

	data->tx.block = item.block;
	data->tx.size = item.size;
	data->tx.pos = 0U;

	return true;
}

static void tx_fill(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *tx = &data->tx;
	XMC_USIC_CH_t *usic = config->usic;
	uint8_t word_size = data->bus.word_size;
	size_t frame_bytes = 2U * sample_bytes(word_size);
	size_t space =
		(config->fifo_size - tx_fifo_level(usic)) / (2U * words_per_sample(word_size));

	while (space > 0U) {
		size_t frames;

		if (tx->block == NULL && (data->tx_stop || !tx_next_block(data))) {
			/* Watch for the end of the last word */
			data->tx_exhausted = true;
			data->tx_empty = false;
			wa_event_enable(usic, true);
			return;
		}

		frames = MIN(space, (tx->size - tx->pos) / frame_bytes);
		tx_write_frames(usic, word_size, &tx->block[tx->pos], frames);
		tx->pos += frames * frame_bytes;
		space -= frames;

		if (tx->pos >= tx->size) {
			stream_free_block(tx);
		}
	}
}

static void tx_end(const struct device *dev, enum i2s_state state)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;

	data->tx.state = state;
	data->tx_wait_frame = false;
	data->tx_exhausted = false;
	config->usic->TBCTR &= ~USIC_CH_TBCTR_STBIEN_Msk;
	wa_event_enable(config->usic, false);
	tx_flush(config->usic);
	stream_free_block(&data->tx);
}

/*
 * If samples consist of two words, a word for the left channel that arrives during the first word
 * of this channel would be sent as the second one. Thus fill the FIFO while the transmission is
 * disabled, and enable it when the data of the right channel begins. The time until the next frame
 * can be shorter than the latency of an interrupt, so the event is polled for up to one frame. If
 * it does not occur, the external clock is slow or has stopped, and the next interrupt is used.
 */
static bool tx_enable_in_right_channel(const struct device *dev, bool wa_level)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;
	/* Left justified words are transferred while the word address has the opposite level */
	bool level = !is_left_justified(&data->bus);
	bool right;

	if (data->tx_slow_clock) {
		if (wa_level != level) {
			return false;
		}
		if ((usic->PSR_IISMode & WA_EVENT_FLAGS) == 0U) {
			usic->TCSR |= 1U << USIC_CH_TCSR_TDEN_Pos;
			return true;
		}
		/* Not slow, as there is already another change */
		data->tx_slow_clock = false;
	}

	usic->TCSR &= ~USIC_CH_TCSR_TDEN_Msk;
	tx_fill(dev);
	wa_event_enable(usic, true);

	/* A call to get the time would take too long */
	for (uint32_t i = 0U; i < EDGE_POLL_COUNT; i++) {
		if (wa_event_get(usic, &right) && right == level) {
			usic->TCSR |= 1U << USIC_CH_TCSR_TDEN_Pos;
			return true;
		}
	}

	data->tx_slow_clock = true;

	return false;
}

/* Begins the transmission while the clocks are running */
static void tx_start_at_frame(const struct device *dev, bool right)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;

	if (words_per_sample(data->bus.word_size) > 1U) {
		if (!tx_enable_in_right_channel(dev, right)) {
			return;
		}
	} else if (!right) {
		return;
	} else {
		/* The first word waits for the start of the next frame */
		tx_fill(dev);
	}

	data->tx_wait_frame = false;
	/* The events are needed to detect the end if all data is already in the FIFO */
	wa_event_enable(usic, data->tx_exhausted);
	usic->TBCTR |= USIC_CH_TBCTR_STBIEN_Msk;
}

static void tx_wait_for_frame(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;

	data->tx_wait_frame = true;
	data->tx_slow_clock = false;
	wa_event_enable(config->usic, true);
}

/* Returns false if the transmission has ended */
static bool tx_service(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;
	bool right = false;
	bool wa_event = wa_event_get(usic, &right);

	if (data->tx_wait_frame) {
		if (wa_event) {
			tx_start_at_frame(dev, right);
		}
		return true;
	}

	if (data->tx_exhausted) {
		if (!wa_event) {
			return true;
		}

		/*
		 * The last word is one of the right channel. It leaves the transmit buffer at the
		 * beginning of its transfer, which is thus over with the second change of the word
		 * address to the right channel.
		 */
		if (data->tx_empty && right) {
			if (data->tx.state == I2S_STATE_RUNNING) {
				LOG_DBG("TX underrun");
				tx_end(dev, I2S_STATE_ERROR);
			} else {
				tx_end(dev, I2S_STATE_READY);
			}
			return false;
		}

		data->tx_empty = tx_is_empty(usic);
		return true;
	}

	if (tx_is_empty(usic)) {
		/* The interrupt was served too late */
		LOG_DBG("TX FIFO underrun");
		tx_end(dev, I2S_STATE_ERROR);
		return false;
	}

	tx_fill(dev);

	return true;
}

/*
 * Reception
 */

static uint32_t rx_fifo_level(XMC_USIC_CH_t *usic)
{
	return (usic->TRBSR & USIC_CH_TRBSR_RBFLVL_Msk) >> USIC_CH_TRBSR_RBFLVL_Pos;
}

/* Sets the filling level that causes an interrupt */
static void rx_set_level(XMC_USIC_CH_t *usic, uint32_t level)
{
	/* The HAL function disables the FIFO, which is only needed to change its position */
	usic->RBCTR = (usic->RBCTR & ~USIC_CH_RBCTR_LIMIT_Msk) |
		      ((level - 1U) << USIC_CH_RBCTR_LIMIT_Pos);
}

static void rx_flush(XMC_USIC_CH_t *usic)
{
	/*
	 * Words are also received while nothing reads them. Both the FIFO and the receive buffers
	 * of the shift unit can be full, and the latter move to the FIFO once it is flushed.
	 */
	do {
		XMC_USIC_CH_RXFIFO_Flush(usic);
	} while ((usic->TRBSR & (USIC_CH_TRBSR_REMPTY_Msk | USIC_CH_TRBSR_RBUS_Msk)) !=
			 USIC_CH_TRBSR_REMPTY_Msk ||
		 (usic->RBUFSR & (USIC_CH_RBUFSR_RDV0_Msk | USIC_CH_RBUFSR_RDV1_Msk)) != 0U);
}

static void rx_end(const struct device *dev, enum i2s_state state)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;

	data->rx.state = state;
	config->usic->RBCTR &= ~USIC_CH_RBCTR_SRBIEN_Msk;
	stream_free_block(&data->rx);
}

static void rx_start(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;

	data->rx_synced = false;

	rx_flush(usic);
	usic->PSCR = USIC_CH_PSR_IISMode_DLIF_Msk;
	rx_set_level(usic, 1U);
	usic->RBCTR |= USIC_CH_RBCTR_SRBIEN_Msk;
}

/*
 * Reads complete frames from the FIFO. Returns false if a word does not have the expected word
 * address or position, which means that words were lost.
 */
static bool rx_read_frames(XMC_USIC_CH_t *usic, const struct i2s_xmc4xxx_bus *bus, uint8_t *dst,
			   size_t frames)
{
	/* Left justified words are received while the word address has the opposite level */
	const uint32_t left = is_left_justified(bus) ? RX_HIGH : 0U;
	const uint32_t right = left ^ RX_HIGH;
	volatile const uint32_t *fifo = &usic->OUTR;
	uint16_t *dst16 = (uint16_t *)dst;
	uint32_t *dst32 = (uint32_t *)dst;
	uint32_t diff = 0U;
	uint32_t word;
	uint32_t low;

	switch (bus->word_size) {
	case 8:
		for (; frames > 0U; frames--) {
			word = *fifo;
			diff |= word ^ (left | RX_FIRST);
			*dst++ = (uint8_t)word;
			word = *fifo;
			diff |= word ^ (right | RX_FIRST);
			*dst++ = (uint8_t)word;
		}
		break;
	case 16:
		for (; frames > 0U; frames--) {
			word = *fifo;
			diff |= word ^ (left | RX_FIRST);
			*dst16++ = (uint16_t)word;
			word = *fifo;
			diff |= word ^ (right | RX_FIRST);
			*dst16++ = (uint16_t)word;
		}
		break;
	case 24:
		/* The sign is extended to the unused bits */
		for (; frames > 0U; frames--) {
			word = *fifo;
			low = *fifo;
			diff |= (word ^ (left | RX_FIRST)) | (low ^ left);
			*dst32++ = (uint32_t)((int32_t)(word << 20) >> 8) | (low & 0xfffU);
			word = *fifo;
			low = *fifo;
			diff |= (word ^ (right | RX_FIRST)) | (low ^ right);
			*dst32++ = (uint32_t)((int32_t)(word << 20) >> 8) | (low & 0xfffU);
		}
		break;
	default:
		for (; frames > 0U; frames--) {
			word = *fifo;
			low = *fifo;
			diff |= (word ^ (left | RX_FIRST)) | (low ^ left);
			*dst32++ = (word << 16) | (low & 0xffffU);
			word = *fifo;
			low = *fifo;
			diff |= (word ^ (right | RX_FIRST)) | (low ^ right);
			*dst32++ = (word << 16) | (low & 0xffffU);
		}
		break;
	}

	return (diff & (RX_HIGH | RX_FIRST)) == 0U;
}

/* Discards words until the start of a frame */
static void rx_synchronize(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;
	uint32_t start = RX_FIRST | (is_left_justified(&data->bus) ? RX_HIGH : 0U);

	while (rx_fifo_level(usic) > 0U) {
		/* OUTDR does not remove the word from the FIFO */
		if ((usic->OUTDR & (RX_HIGH | RX_FIRST)) == start) {
			data->rx_synced = true;
			return;
		}
		(void)usic->OUTR;
	}
}

/* Passes a complete block to the application. Returns false if the reception has ended. */
static bool rx_finish_block(const struct device *dev)
{
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *rx = &data->rx;
	struct i2s_xmc4xxx_item item = {
		.block = rx->block,
		.size = rx->cfg.block_size,
	};

	if (k_msgq_put(&rx->queue, &item, K_NO_WAIT) != 0) {
		LOG_DBG("RX queue overrun");
		rx_end(dev, I2S_STATE_ERROR);
		return false;
	}
	rx->block = NULL;
	rx->pos = 0U;

	if (rx->state == I2S_STATE_STOPPING && !(data->rx_drain && tx_has_data(dev))) {
		rx_end(dev, I2S_STATE_READY);
		return false;
	}

	return true;
}

/* Returns false if the reception has ended */
static bool rx_service(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *rx = &data->rx;
	XMC_USIC_CH_t *usic = config->usic;
	uint8_t word_size = data->bus.word_size;
	uint32_t frame_words = 2U * words_per_sample(word_size);
	size_t frame_bytes = 2U * sample_bytes(word_size);
	uint32_t level;

	if (!data->rx_synced) {
		rx_synchronize(dev);
	}

	do {
		size_t frames = rx_fifo_level(usic) / frame_words;

		if (!data->rx_synced) {
			frames = 0U;
		}

		while (frames > 0U) {
			size_t count;

			/* A new block is only needed when there is data for it */
			if (rx->block == NULL) {
				if (k_mem_slab_alloc(rx->cfg.mem_slab, (void **)&rx->block,
						     K_NO_WAIT) != 0) {
					rx->block = NULL;
					LOG_DBG("RX overrun");
					rx_end(dev, I2S_STATE_ERROR);
					return false;
				}
				rx->pos = 0U;
			}

			count = MIN(frames, (rx->cfg.block_size - rx->pos) / frame_bytes);
			if (!rx_read_frames(usic, &data->bus, &rx->block[rx->pos], count)) {
				LOG_DBG("RX words lost");
				rx_end(dev, I2S_STATE_ERROR);
				return false;
			}
			rx->pos += count * frame_bytes;
			frames -= count;

			if (rx->pos >= rx->cfg.block_size && !rx_finish_block(dev)) {
				return false;
			}
		}

		if ((usic->PSR_IISMode & USIC_CH_PSR_IISMode_DLIF_Msk) != 0U) {
			LOG_DBG("RX FIFO overrun");
			rx_end(dev, I2S_STATE_ERROR);
			return false;
		}

		/*
		 * The end of a block has to cause an interrupt, as the clocks can stop then. The
		 * interrupt occurs when the level exceeds the limit, so check it again afterwards.
		 */
		if (data->rx_synced) {
			level = MIN((rx->cfg.block_size - rx->pos) / frame_bytes * frame_words,
				    config->fifo_size / 2U);
		} else {
			level = 1U;
		}
		rx_set_level(usic, level);
	} while (rx_fifo_level(usic) >= level && data->rx_synced);

	return true;
}

/*
 * Shared part
 */

static void bus_get(const struct i2s_xmc4xxx_data *data, const struct i2s_xmc4xxx_stream *stream,
		    struct i2s_xmc4xxx_bus *bus)
{
	const struct i2s_xmc4xxx_stream *clk = stream;

	if (stream_is_controller(&data->tx)) {
		clk = &data->tx;
	} else if (stream_is_controller(&data->rx)) {
		clk = &data->rx;
	} else {
		/* Both streams are targets */
	}

	bus->controller = stream_is_controller(clk);
	bus->frame_clk_freq = clk->cfg.frame_clk_freq;
	bus->word_size = stream->cfg.word_size;
	bus->format = stream->cfg.format;
	bus->loopback = (data->rx.state != I2S_STATE_NOT_READY) &&
			(data->rx.cfg.options & I2S_OPT_LOOPBACK) != 0U;
}

static bool bus_equal(const struct i2s_xmc4xxx_bus *a, const struct i2s_xmc4xxx_bus *b)
{
	return a->controller == b->controller && a->word_size == b->word_size &&
	       a->format == b->format && a->loopback == b->loopback &&
	       (!a->controller || a->frame_clk_freq == b->frame_clk_freq);
}

/*
 * A word that was interrupted by the last stop is continued as soon as the shift clock runs again,
 * which consumes the first word to be sent. Complete it with a fast internal clock. The shift clock
 * needs the word address generator, which is stopped at the end of a frame.
 */
static void bus_finish_word(XMC_USIC_CH_t *usic)
{
	usic->SCTR = 3U << USIC_CH_SCTR_TRM_Pos;
	usic->TCSR = 0U;
	usic->FDR = (2U << USIC_CH_FDR_DM_Pos) | (STEP_MAX << USIC_CH_FDR_STEP_Pos);
	/* The clock output is connected to the DX1 stage, whose input has a constant level */
	usic->BRG = USIC_CH_BRG_SCLKOSEL_Msk | (1U << USIC_CH_BRG_SCLKCFG_Pos) |
		    (2U << USIC_CH_BRG_CTQSEL_Pos) | (7U << USIC_CH_BRG_DCTQ_Pos) |
		    (3U << USIC_CH_BRG_PDIV_Pos);
	usic->DXCR[1] = INPUT_HIGH << USIC_CH_DX1CR_DSEL_Pos;
	usic->DXCR[2] = 0U;
	usic->PCR_IISMode = USIC_CH_PCR_IISMode_DTEN_Msk;
	usic->PSCR = UINT32_MAX;

	XMC_USIC_CH_SetMode(usic, XMC_USIC_CH_OPERATING_MODE_I2S);

	usic->PCR_IISMode |= USIC_CH_PCR_IISMode_WAGEN_Msk;
	if (!WAIT_FOR((usic->PSR_IISMode & USIC_CH_PSR_IISMode_WARE_Msk) != 0U, FINISH_TIMEOUT_US,
		      NULL)) {
		LOG_ERR("Word address does not start");
	}
	usic->PCR_IISMode &= ~USIC_CH_PCR_IISMode_WAGEN_Msk;
	if (!WAIT_FOR((usic->PSR_IISMode & USIC_CH_PSR_IISMode_END_Msk) != 0U, FINISH_TIMEOUT_US,
		      NULL)) {
		LOG_ERR("Word address does not stop");
	}

	XMC_USIC_CH_SetMode(usic, XMC_USIC_CH_OPERATING_MODE_IDLE);
}

static int bus_start(const struct device *dev, const struct i2s_xmc4xxx_bus *bus)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;
	uint8_t din_src = bus->loopback ? INPUT_LOOPBACK : config->din_src;
	bool ws_inverted = (bus->format & I2S_FMT_FRAME_CLK_INV) != 0U;
	uint32_t pcr;
	int ret;

	if (stream_active(&data->rx) && din_src == INPUT_NONE) {
		LOG_ERR("No data input");
		return -EINVAL;
	}
	if (!bus->controller && (config->sck_src == INPUT_NONE || config->ws_src == INPUT_NONE)) {
		LOG_ERR("No clock inputs");
		return -EINVAL;
	}

	bus_finish_word(usic);

	ret = set_clocks(dev, bus);
	if (ret < 0) {
		return ret;
	}

	data->bus = *bus;

	usic->SCTR =
		(3U << USIC_CH_SCTR_TRM_Pos) | USIC_CH_SCTR_SDIR_Msk |
		((bus->word_size - 1U) << USIC_CH_SCTR_FLE_Pos) |
		((bus->word_size / words_per_sample(bus->word_size) - 1U) << USIC_CH_SCTR_WLE_Pos);
	usic->TCSR = USIC_CH_TCSR_WAMD_Msk | (1U << USIC_CH_TCSR_TDEN_Pos) | USIC_CH_TCSR_TDSSM_Msk;

	if (din_src != INPUT_NONE) {
		usic->DXCR[0] = (din_src << USIC_CH_DX0CR_DSEL_Pos) | USIC_CH_DX0CR_INSW_Msk;
	}

	if (bus->controller) {
		usic->DXCR[1] = 0U;
		usic->DXCR[2] = 0U;
	} else {
		usic->DXCR[1] =
			(config->sck_src << USIC_CH_DX1CR_DSEL_Pos) | USIC_CH_DX1CR_INSW_Msk;
		if ((bus->format & I2S_FMT_BIT_CLK_INV) == 0U) {
			usic->DXCR[1] |= USIC_CH_DX1CR_DPOL_Msk;
		}
		usic->DXCR[2] = (config->ws_src << USIC_CH_DX2CR_DSEL_Pos) |
				USIC_CH_DX2CR_INSW_Msk |
				(3U << USIC_CH_DX2CR_CM_Pos); /* events at both edges */
		if (ws_inverted) {
			usic->DXCR[2] |= USIC_CH_DX2CR_DPOL_Msk;
		}
	}

	/*
	 * The data follows the word address with a delay of TDEL + 1 bit clocks. A left justified
	 * word has to begin together with a change of the word address, for which the delay begins
	 * with the previous change. The audio channel is still selected by the level at the
	 * beginning of the delay. The left channel, which belongs to the level 0, is therefore
	 * transferred while the word address is 1, as this format requires.
	 */
	pcr = USIC_CH_PCR_IISMode_DTEN_Msk;
	if (is_left_justified(bus)) {
		pcr |= (bus->word_size - 1U) << USIC_CH_PCR_IISMode_TDEL_Pos;
	}
	if (ws_inverted) {
		pcr |= USIC_CH_PCR_IISMode_SELINV_Msk;
	}
	usic->PCR_IISMode = pcr;
	usic->PSCR = UINT32_MAX;

	XMC_USIC_CH_SetMode(usic, XMC_USIC_CH_OPERATING_MODE_I2S);

	tx_flush(usic);
	data->bus_on = true;

	if (stream_active(&data->rx)) {
		rx_start(dev);
	}
	if (stream_active(&data->tx)) {
		if (!bus->controller) {
			/* The frames of the external clock controller can already be running */
			tx_wait_for_frame(dev);
		} else {
			data->tx_wait_frame = false;
			tx_fill(dev);
			usic->TBCTR |= USIC_CH_TBCTR_STBIEN_Msk;
		}
	}
	if (bus->controller) {
		usic->PCR_IISMode |= USIC_CH_PCR_IISMode_WAGEN_Msk;
	}

	return 0;
}

/* Stops the clocks if no active stream needs them */
static void bus_update(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	bool rx_active = stream_active(&data->rx);
	bool tx_active = stream_active(&data->tx);
	bool needed;

	if (!data->bus_on) {
		return;
	}

	if (data->bus.controller) {
		needed = (rx_active && stream_is_controller(&data->rx)) ||
			 (tx_active && stream_is_controller(&data->tx));
	} else {
		needed = rx_active || tx_active;
	}
	if (needed) {
		return;
	}

	if (rx_active) {
		(void)rx_service(dev);
	}

	config->usic->RBCTR &= ~USIC_CH_RBCTR_SRBIEN_Msk;
	config->usic->TBCTR &= ~USIC_CH_TBCTR_STBIEN_Msk;
	XMC_USIC_CH_SetMode(config->usic, XMC_USIC_CH_OPERATING_MODE_IDLE);
	data->bus_on = false;
}

static void i2s_xmc4xxx_isr(const struct device *dev)
{
	struct i2s_xmc4xxx_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	bool ended = false;

	if (data->bus_on) {
		if (stream_active(&data->rx)) {
			ended = !rx_service(dev);
		}
		if (stream_active(&data->tx) && !tx_service(dev)) {
			ended = true;
		}
		if (ended) {
			bus_update(dev);
		}
	}

	k_spin_unlock(&data->lock, key);
}

/*
 * API
 */

static int check_config(const struct i2s_config *cfg)
{
	uint8_t format = cfg->format & I2S_FMT_DATA_FORMAT_MASK;
	const i2s_opt_t target = I2S_OPT_BIT_CLK_TARGET | I2S_OPT_FRAME_CLK_TARGET;

	if (format != I2S_FMT_DATA_FORMAT_I2S && format != I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED) {
		LOG_ERR("Unsupported data format");
		return -EINVAL;
	}
	if ((cfg->format & I2S_FMT_DATA_ORDER_LSB) != 0U) {
		LOG_ERR("Unsupported bit order");
		return -EINVAL;
	}
	if (cfg->word_size != 8U && cfg->word_size != 16U && cfg->word_size != 24U &&
	    cfg->word_size != 32U) {
		LOG_ERR("Unsupported word size");
		return -EINVAL;
	}
	if (cfg->channels != 2U) {
		LOG_ERR("Unsupported number of channels");
		return -EINVAL;
	}
	if ((cfg->options & target) != 0U && (cfg->options & target) != target) {
		LOG_ERR("Both clocks need the same direction");
		return -EINVAL;
	}
	if ((cfg->options & I2S_OPT_PINGPONG) != 0U) {
		LOG_ERR("Ping pong mode is not supported");
		return -EINVAL;
	}
	if (cfg->mem_slab == NULL || cfg->block_size == 0U ||
	    cfg->block_size > cfg->mem_slab->info.block_size ||
	    (cfg->block_size % (2U * sample_bytes(cfg->word_size))) != 0U) {
		LOG_ERR("Invalid memory slab or block size");
		return -EINVAL;
	}

	return 0;
}

static int i2s_xmc4xxx_configure(const struct device *dev, enum i2s_dir dir,
				 const struct i2s_config *cfg)
{
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *streams[] = {&data->rx, &data->tx};
	k_spinlock_key_t key;
	int ret;

	if (dir != I2S_DIR_RX && dir != I2S_DIR_TX && dir != I2S_DIR_BOTH) {
		return -EINVAL;
	}

	if (cfg->frame_clk_freq != 0U) {
		ret = check_config(cfg);
		if (ret < 0) {
			return ret;
		}
	}

	key = k_spin_lock(&data->lock);

	ret = 0;
	for (int i = 0; i < ARRAY_SIZE(streams); i++) {
		if ((dir == I2S_DIR_BOTH || dir == (enum i2s_dir)i) &&
		    streams[i]->state != I2S_STATE_READY &&
		    streams[i]->state != I2S_STATE_NOT_READY) {
			ret = -EINVAL;
		}
	}

	for (int i = 0; i < ARRAY_SIZE(streams) && ret == 0; i++) {
		if (dir != I2S_DIR_BOTH && dir != (enum i2s_dir)i) {
			continue;
		}

		stream_purge(streams[i]);
		if (cfg->frame_clk_freq == 0U) {
			streams[i]->state = I2S_STATE_NOT_READY;
		} else {
			streams[i]->cfg = *cfg;
			streams[i]->state = I2S_STATE_READY;
		}
	}

	k_spin_unlock(&data->lock, key);

	/* Logging can take longer than the FIFO lasts, thus not while the interrupt is locked */
	if (ret < 0) {
		LOG_ERR("Stream is active");
	}

	return ret;
}

static const struct i2s_config *i2s_xmc4xxx_config_get(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *stream;

	if (dir == I2S_DIR_RX) {
		stream = &data->rx;
	} else if (dir == I2S_DIR_TX) {
		stream = &data->tx;
	} else {
		return NULL;
	}

	return (stream->state == I2S_STATE_NOT_READY) ? NULL : &stream->cfg;
}

static int i2s_xmc4xxx_read(const struct device *dev, void **mem_block, size_t *size)
{
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *rx = &data->rx;
	struct i2s_xmc4xxx_item item;
	k_timeout_t timeout;
	int ret;

	if (rx->state == I2S_STATE_NOT_READY) {
		return -EIO;
	}

	timeout = (rx->state == I2S_STATE_ERROR) ? K_NO_WAIT : SYS_TIMEOUT_MS(rx->cfg.timeout);
	ret = k_msgq_get(&rx->queue, &item, timeout);
	if (ret < 0) {
		if (rx->state == I2S_STATE_ERROR) {
			return -EIO;
		}
		return (ret == -ENOMSG) ? -EBUSY : ret;
	}

	*mem_block = item.block;
	*size = item.size;

	return 0;
}

static int i2s_xmc4xxx_write(const struct device *dev, void *mem_block, size_t size)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *tx = &data->tx;
	struct i2s_xmc4xxx_item item = {
		.block = mem_block,
		.size = size,
	};
	k_spinlock_key_t key;
	int ret;

	if (tx->state != I2S_STATE_READY && tx->state != I2S_STATE_RUNNING) {
		return -EIO;
	}
	if (size == 0U || size > tx->cfg.block_size ||
	    (size % (2U * sample_bytes(tx->cfg.word_size))) != 0U) {
		LOG_ERR("Invalid block size %zu", size);
		return -EINVAL;
	}

	ret = k_msgq_put(&tx->queue, &item, SYS_TIMEOUT_MS(tx->cfg.timeout));
	if (ret < 0) {
		return (ret == -ENOMSG) ? -EBUSY : ret;
	}

	key = k_spin_lock(&data->lock);
	/*
	 * Continue a transmission that has run out of data. If the last word is already being
	 * sent, it is too late for a continuous stream, and the underrun will be reported.
	 */
	if (tx->state == I2S_STATE_RUNNING && data->bus_on && data->tx_exhausted &&
	    !data->tx_empty && !tx_is_empty(config->usic)) {
		data->tx_exhausted = false;
		wa_event_enable(config->usic, false);
		tx_fill(dev);
	}
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int trigger_start(const struct device *dev, bool use_rx, bool use_tx)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	struct i2s_xmc4xxx_stream *rx = &data->rx;
	struct i2s_xmc4xxx_stream *tx = &data->tx;
	struct i2s_xmc4xxx_bus bus;
	int ret = 0;

	if ((use_rx && rx->state != I2S_STATE_READY) || (use_tx && tx->state != I2S_STATE_READY)) {
		return -EIO;
	}
	if (use_tx && k_msgq_num_used_get(&tx->queue) == 0U) {
		return -ENOMEM;
	}

	bus_get(data, use_tx ? tx : rx, &bus);

	/* The settings have to match those of the other stream if that one is active */
	if (use_rx && (use_tx || stream_active(tx))) {
		struct i2s_xmc4xxx_bus other;

		bus_get(data, rx, &other);
		if (!use_tx) {
			bus_get(data, tx, &bus);
		}
		if (!bus_equal(&bus, &other)) {
			ret = -EINVAL;
		}
	} else if (use_tx && stream_active(rx)) {
		struct i2s_xmc4xxx_bus other;

		bus_get(data, rx, &other);
		if (!bus_equal(&bus, &other)) {
			ret = -EINVAL;
		}
	} else {
		/* Only one stream is used */
	}
	if (ret == 0 && data->bus_on && !bus_equal(&bus, &data->bus)) {
		ret = -EINVAL;
	}
	if (ret < 0) {
		return ret;
	}

	if (use_rx) {
		rx->state = I2S_STATE_RUNNING;
		rx->pos = 0U;
	}
	if (use_tx) {
		tx->state = I2S_STATE_RUNNING;
		data->tx_stop = false;
		data->tx_exhausted = false;
		data->tx_empty = false;
	}

	if (data->bus_on) {
		if (use_rx) {
			if (!data->bus.loopback && config->din_src == INPUT_NONE) {
				rx->state = I2S_STATE_READY;
				return -EINVAL;
			}
			rx_start(dev);
		}
		if (use_tx) {
			tx_wait_for_frame(dev);
		}
	} else if (!bus.controller || (use_rx && stream_is_controller(rx)) ||
		   (use_tx && stream_is_controller(tx))) {
		ret = bus_start(dev, &bus);
		if (ret < 0) {
			if (use_rx) {
				rx->state = I2S_STATE_READY;
			}
			if (use_tx) {
				tx->state = I2S_STATE_READY;
			}
		}
	} else {
		/* The stream begins when the other stream starts the clocks */
	}

	return ret;
}

static int trigger_stop(const struct device *dev, bool use_rx, bool use_tx, bool drain)
{
	struct i2s_xmc4xxx_data *data = dev->data;

	if ((use_rx && data->rx.state != I2S_STATE_RUNNING) ||
	    (use_tx && data->tx.state != I2S_STATE_RUNNING)) {
		return -EIO;
	}

	if (use_rx) {
		data->rx.state = I2S_STATE_STOPPING;
		data->rx_drain = drain && use_tx;
	}
	if (use_tx) {
		data->tx.state = I2S_STATE_STOPPING;

		/* If the transmission has not begun yet, the first block becomes the current one */
		if (!drain && data->tx.block == NULL && !data->tx_exhausted &&
		    (!data->bus_on || data->tx_wait_frame)) {
			(void)tx_next_block(data);
		}
		data->tx_stop = !drain;
	}

	return 0;
}

static void trigger_drop(const struct device *dev, bool use_rx, bool use_tx)
{
	struct i2s_xmc4xxx_data *data = dev->data;

	if (use_rx) {
		rx_end(dev, I2S_STATE_READY);
		stream_purge(&data->rx);
	}
	if (use_tx) {
		tx_end(dev, I2S_STATE_READY);
		stream_purge(&data->tx);
	}

	bus_update(dev);
}

static int i2s_xmc4xxx_trigger(const struct device *dev, enum i2s_dir dir, enum i2s_trigger_cmd cmd)
{
	struct i2s_xmc4xxx_data *data = dev->data;
	bool use_rx = dir == I2S_DIR_RX || dir == I2S_DIR_BOTH;
	bool use_tx = dir == I2S_DIR_TX || dir == I2S_DIR_BOTH;
	bool rx_error;
	bool tx_error;
	k_spinlock_key_t key;
	int ret = 0;

	if (!use_rx && !use_tx) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);

	switch (cmd) {
	case I2S_TRIGGER_START:
		ret = trigger_start(dev, use_rx, use_tx);
		break;
	case I2S_TRIGGER_STOP:
	case I2S_TRIGGER_DRAIN:
		ret = trigger_stop(dev, use_rx, use_tx, cmd == I2S_TRIGGER_DRAIN);
		break;
	case I2S_TRIGGER_DROP:
		if ((use_rx && data->rx.state == I2S_STATE_NOT_READY) ||
		    (use_tx && data->tx.state == I2S_STATE_NOT_READY)) {
			ret = -EIO;
			break;
		}
		trigger_drop(dev, use_rx, use_tx);
		break;
	case I2S_TRIGGER_PREPARE:
		rx_error = use_rx && data->rx.state == I2S_STATE_ERROR;
		tx_error = use_tx && data->tx.state == I2S_STATE_ERROR;
		if (!rx_error && !tx_error) {
			ret = -EIO;
			break;
		}
		trigger_drop(dev, rx_error, tx_error);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	k_spin_unlock(&data->lock, key);

	if (ret == -ENOMEM) {
		LOG_ERR("No data to transmit");
	} else if (ret == -EINVAL) {
		LOG_ERR("Invalid trigger, or the settings of the streams do not match");
	} else {
		/* Success, or not possible in the current state */
	}

	return ret;
}

static enum i2s_state i2s_xmc4xxx_get_state(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_xmc4xxx_data *data = dev->data;

	switch (dir) {
	case I2S_DIR_RX:
		return data->rx.state;
	case I2S_DIR_TX:
		return data->tx.state;
	default:
		return I2S_STATE_UNKNOWN;
	}
}

static int i2s_xmc4xxx_init(const struct device *dev)
{
	const struct i2s_xmc4xxx_config *config = dev->config;
	struct i2s_xmc4xxx_data *data = dev->data;
	XMC_USIC_CH_t *usic = config->usic;
	uint32_t sr = config->service_request;
	XMC_USIC_CH_FIFO_SIZE_t size = (config->fifo_size == 32U) ? XMC_USIC_CH_FIFO_SIZE_32WORDS
								  : XMC_USIC_CH_FIFO_SIZE_16WORDS;

	k_msgq_init(&data->rx.queue, (char *)data->rx_items, sizeof(struct i2s_xmc4xxx_item),
		    ARRAY_SIZE(data->rx_items));
	k_msgq_init(&data->tx.queue, (char *)data->tx_items, sizeof(struct i2s_xmc4xxx_item),
		    ARRAY_SIZE(data->tx_items));

	XMC_USIC_CH_Enable(usic);

	/* The transmit FIFO causes an interrupt when it is less than half full */
	XMC_USIC_CH_TXFIFO_Configure(usic, config->fifo_offset, size, config->fifo_size / 2U);
	XMC_USIC_CH_RXFIFO_Configure(usic, config->fifo_offset + config->fifo_size, size, 0U);
	/* Add the word address and the start of a frame to the received words */
	usic->RBCTR |= USIC_CH_RBCTR_LOF_Msk | USIC_CH_RBCTR_RCIM_Msk;

	XMC_USIC_CH_TXFIFO_SetInterruptNodePointer(
		usic, XMC_USIC_CH_TXFIFO_INTERRUPT_NODE_POINTER_STANDARD, sr);
	XMC_USIC_CH_RXFIFO_SetInterruptNodePointer(
		usic, XMC_USIC_CH_RXFIFO_INTERRUPT_NODE_POINTER_STANDARD, sr);
	XMC_USIC_CH_SetInterruptNodePointer(usic, XMC_USIC_CH_INTERRUPT_NODE_POINTER_PROTOCOL, sr);

	config->irq_configure();

	return pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
}

static DEVICE_API(i2s, i2s_xmc4xxx_driver_api) = {
	.configure = i2s_xmc4xxx_configure,
	.config_get = i2s_xmc4xxx_config_get,
	.read = i2s_xmc4xxx_read,
	.write = i2s_xmc4xxx_write,
	.trigger = i2s_xmc4xxx_trigger,
	.get_state = i2s_xmc4xxx_get_state,
};

#define I2S_XMC4XXX_INPUT(inst, prop)                                                              \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, prop), (DT_INST_ENUM_IDX(inst, prop)), (INPUT_NONE))

#define I2S_XMC4XXX_INIT(inst)                                                                     \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
	BUILD_ASSERT(DT_INST_PROP(inst, fifo_start_offset) % DT_INST_PROP(inst, fifo_size) == 0,   \
		     "fifo-start-offset must be a multiple of fifo-size");                         \
	BUILD_ASSERT(DT_INST_PROP(inst, fifo_start_offset) + 2 * DT_INST_PROP(inst, fifo_size) <=  \
			     FIFO_BUFFER_SIZE,                                                     \
		     "the FIFOs must fit into the FIFO buffer");                                   \
	BUILD_ASSERT(IN_RANGE(DT_INST_IRQN(inst), USIC_IRQ_MIN, USIC_IRQ_MAX),                     \
		     "the interrupt must be one of a USIC");                                       \
                                                                                                   \
	static void i2s_xmc4xxx_irq_configure_##inst(void)                                         \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), i2s_xmc4xxx_isr,      \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}                                                                                          \
                                                                                                   \
	static const struct i2s_xmc4xxx_config i2s_xmc4xxx_config_##inst = {                       \
		.usic = (XMC_USIC_CH_t *)DT_INST_REG_ADDR(inst),                                   \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
		.irq_configure = i2s_xmc4xxx_irq_configure_##inst,                                 \
		.mclk_fs = DT_INST_PROP_OR(inst, mclk_fs, 0),                                      \
		.service_request = (DT_INST_IRQN(inst) - USIC_IRQ_MIN) % IRQS_PER_USIC,            \
		.fifo_offset = DT_INST_PROP(inst, fifo_start_offset),                              \
		.fifo_size = DT_INST_PROP(inst, fifo_size),                                        \
		.din_src = I2S_XMC4XXX_INPUT(inst, din_src),                                       \
		.sck_src = I2S_XMC4XXX_INPUT(inst, sck_src),                                       \
		.ws_src = I2S_XMC4XXX_INPUT(inst, ws_src),                                         \
	};                                                                                         \
                                                                                                   \
	static struct i2s_xmc4xxx_data i2s_xmc4xxx_data_##inst;                                    \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, i2s_xmc4xxx_init, NULL, &i2s_xmc4xxx_data_##inst,              \
			      &i2s_xmc4xxx_config_##inst, POST_KERNEL, CONFIG_I2S_INIT_PRIORITY,   \
			      &i2s_xmc4xxx_driver_api);

DT_INST_FOREACH_STATUS_OKAY(I2S_XMC4XXX_INIT)
