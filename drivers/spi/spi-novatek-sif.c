// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Evan Zane <evan.zean@fastmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define SIF_MODE_REG			0x00
#define SIF_CONF0_REG			0x04
#define SIF_CONF1_REG			0x08
#define SIF_CONF2_REG			0x0c
#define SIF_CLKCTRL0_REG		0x10
#define SIF_TXSIZE0_REG			0x1c
#define SIF_STS_REG			0x2c
#define SIF_DATA_REG(index)		(0x30 + (index) * 4)
#define SIF_DATASEL_REG			0x3c
#define SIF_TIMING_REG(channel)		(0x50 + ((channel) / 2) * 4)
#define SIF_DMA_CTRL0_REG(channel)	(0x60 + (channel) * 0x20)
#define SIF_DMA_CTRL1_REG(channel)	(0x64 + (channel) * 0x20)
#define SIF_DMA_ADDR_REG(channel)	(0x70 + (channel) * 0x20)
#define SIF_INT_DES_REG			0x98
#define SIF_INTEN0_REG			0x9c
#define SIF_INTEN1_REG			0xa0
#define SIF_INTSTS0_REG			0xa4
#define SIF_INTSTS1_REG			0xa8

/* SIF_MODE bit fields */
#define SIF_MODE_CH0			GENMASK(3, 0)
#define SIF_MODE_00			0x0
#define SIF_MODE_01			0x1
#define SIF_MODE_02			0x2
#define SIF_MODE_03			0x3
#define SIF_MODE_04			0x4
#define SIF_MODE_05			0x5
#define SIF_MODE_06			0x6
#define SIF_MODE_07			0x7
#define SIF_MODE_CH1			GENMASK(7, 4)
#define SIF_MODE_CH2			GENMASK(11, 8)
#define SIF_MODE_CH3			GENMASK(15, 12)
#define SIF_MODE_DEFAULT \
	(FIELD_PREP_CONST(SIF_MODE_CH0, SIF_MODE_04) | \
	 FIELD_PREP_CONST(SIF_MODE_CH1, SIF_MODE_04) | \
	 FIELD_PREP_CONST(SIF_MODE_CH2, SIF_MODE_04) | \
	 FIELD_PREP_CONST(SIF_MODE_CH3, SIF_MODE_04))

/* SIF_CONF0 bit fields */
#define SIF_CONF0_START(channel)	BIT(channel)
#define SIF_CONF0_RESTART(channel)	BIT(16 + (channel))

/* SIF_CONF1 bit fields */
#define SIF_CONF1_DIR(channel)		BIT(channel)
#define SIF_CONF1_CONT(channel)		BIT(4 + (channel))

/* SIF_CONF2 bit fields */
#define SIF_CONF2_ADDRESS_BITS0		GENMASK(7, 0)

/* SIF_CLKCTRL0 bit fields */
#define SIF_CLKCTRL0_CH0		GENMASK(7, 0)

/* SIF_TXSIZE0 bit fields */
#define SIF_TXSIZE0_CH0			GENMASK(7, 0)

/* SIF_STS bit fields */
#define SIF_STS_CHANNEL_BUSY(channel)	BIT(channel)
#define SIF_STS_BUSY			GENMASK(3, 0)

/* SIF_DATASEL bit fields */
#define SIF_DATASEL_CHANNEL		GENMASK(1, 0)

/* SIF_TIMING bit fields */
#define SIF_TIMING_SENH			GENMASK(6, 4)
#define SIF_TIMING_SENS			GENMASK(11, 8)

/* SIF_DMA_CTRL0 bit fields */
#define SIF_DMA_CTRL0_EN		BIT(0)
#define SIF_DMA_CTRL0_SYNC_EN		BIT(4)
#define SIF_DMA_CTRL0_BURST_NUMBER	GENMASK(13, 12)
#define SIF_DMA_CTRL0_DELAY		BIT(28)
#define SIF_DMA_CTRL0_DISABLE \
	FIELD_PREP_CONST(SIF_DMA_CTRL0_EN, 0)
#define SIF_DMA_CTRL0_START \
	(FIELD_PREP_CONST(SIF_DMA_CTRL0_EN, 1) | \
	 FIELD_PREP_CONST(SIF_DMA_CTRL0_SYNC_EN, 0) | \
	 FIELD_PREP_CONST(SIF_DMA_CTRL0_BURST_NUMBER, 0) | \
	 FIELD_PREP_CONST(SIF_DMA_CTRL0_DELAY, 0))

/* SIF_DMA_CTRL1 bit fields */
#define SIF_DMA_CTRL1_SIZE1		GENMASK(15, 0)

/* SIF_DMA_ADDR bit fields */
#define SIF_DMA_ADDR_START		GENMASK(29, 0)

/* SIF_INT_DES bit fields */
#define SIF_INT_DES_CPU1		GENMASK(3, 0)
#define SIF_INT_DES_CPU2		GENMASK(19, 16)
#define SIF_INT_DES_DEFAULT \
	(FIELD_PREP_CONST(SIF_INT_DES_CPU1, 0xf) | \
	 FIELD_PREP_CONST(SIF_INT_DES_CPU2, 0xf))

/* SIF_INTEN0 bit fields */
#define SIF_INTEN0_DATA_EMPTY		GENMASK(3, 0)
#define SIF_INTEN0_TX_END		GENMASK(7, 4)
#define SIF_INTEN0_DMA_END		GENMASK(25, 24)
#define SIF_INTEN0_DISABLE \
	(FIELD_PREP_CONST(SIF_INTEN0_DATA_EMPTY, 0x0) | \
	 FIELD_PREP_CONST(SIF_INTEN0_TX_END, 0x0) | \
	 FIELD_PREP_CONST(SIF_INTEN0_DMA_END, 0x0))

/* SIF_INTSTS0 bit fields */
#define SIF_INTSTS0_DATA_EMPTY(channel)	BIT(channel)
#define SIF_INTSTS0_DATA_EMPTY_ALL	GENMASK(3, 0)
#define SIF_INTSTS0_TX_END(channel)	BIT(4 + (channel))
#define SIF_INTSTS0_TX_END_ALL		GENMASK(7, 4)
#define SIF_INTSTS0_DMA_END		GENMASK(25, 24)
#define SIF_INTSTS0_CLEAR \
	(FIELD_PREP_CONST(SIF_INTSTS0_DATA_EMPTY_ALL, 0xf) | \
	 FIELD_PREP_CONST(SIF_INTSTS0_TX_END_ALL, 0xf) | \
	 FIELD_PREP_CONST(SIF_INTSTS0_DMA_END, 0x3))

#define SIF_MAX_BITS			255
#define SIF_DATA_WORDS			9
#define SIF_WINDOW_WORDS		3
#define SIF_DMA_ALIGN			4
#define SIF_DMA_MIN_BITS		128
#define SIF_DMA_MAX_BYTES		round_down(FIELD_MAX(SIF_DMA_CTRL1_SIZE1), SIF_DMA_ALIGN)
#define SIF_DMA_MAX_WORDS		(SIF_DMA_MAX_BYTES / sizeof(u32))

#define SIF_CHANNELS			4
#define SIF_DMA_CHANNELS		2

#define SIF_RESET_DELAY_US		10
#define SIF_POLL_DELAY_US		1
#define SIF_TIMEOUT_US			100000
#define SIF_DMA_TIMEOUT_MARGIN_MS	200

struct nt9856x_sif {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *reset;
	struct completion complete;
	void *dma_buf;
	dma_addr_t dma_addr;
	uint dma_len;
	uint dma_channel;
	int irq;

	u32 modes;
	bool dma_enabled;
	bool dma_active;
	bool reset_asserted;
	bool fault;
	bool clock_enabled;
};

struct nt9856x_sif_config {
	u32 divider;
	u32 timing;
	uint bits;
	bool dma;
};

static const u8 nt9856x_sif_modes[] = {
	SIF_MODE_04, SIF_MODE_01,
	SIF_MODE_05, SIF_MODE_00,
	SIF_MODE_06, SIF_MODE_03,
	SIF_MODE_07, SIF_MODE_02,
};

static void nt9856x_sif_mask_irq(struct nt9856x_sif *sif)
{
	writel(SIF_INTEN0_DISABLE, sif->base + SIF_INTEN0_REG);
	writel(SIF_INTEN0_DISABLE, sif->base + SIF_INTEN1_REG);
	readl(sif->base + SIF_INTEN0_REG);
	if (sif->irq >= 0)
		synchronize_irq(sif->irq);
}

static void nt9856x_sif_release_dma(struct nt9856x_sif *sif)
{
	if (!sif->dma_buf || sif->dma_active)
		return;

	dma_unmap_single(sif->dev, sif->dma_addr, sif->dma_len, DMA_TO_DEVICE);
	kfree(sif->dma_buf);
	sif->dma_buf = NULL;
}

static int nt9856x_sif_recover(struct nt9856x_sif *sif)
{
	u32 status;
	int ret;

	sif->fault = true;
	nt9856x_sif_mask_irq(sif);
	if (!sif->reset_asserted) {
		ret = reset_control_assert(sif->reset);
		if (ret)
			return ret;
		sif->reset_asserted = true;
		udelay(SIF_RESET_DELAY_US);
	}

	sif->dma_active = false;
	nt9856x_sif_release_dma(sif);

	ret = reset_control_deassert(sif->reset);
	if (ret)
		return ret;
	sif->reset_asserted = false;

	writel(SIF_INTEN0_DISABLE, sif->base + SIF_INTEN0_REG);
	writel(SIF_INTEN0_DISABLE, sif->base + SIF_INTEN1_REG);

	writel(SIF_INT_DES_DEFAULT, sif->base + SIF_INT_DES_REG);

	writel(SIF_INTSTS0_CLEAR, sif->base + SIF_INTSTS0_REG);
	writel(SIF_INTSTS0_CLEAR, sif->base + SIF_INTSTS1_REG);

	writel(sif->modes, sif->base + SIF_MODE_REG);

	ret = readl_poll_timeout(sif->base + SIF_STS_REG,
				 status, !(status & SIF_STS_BUSY),
				 SIF_POLL_DELAY_US, SIF_TIMEOUT_US);
	if (!ret)
		sif->fault = false;

	return ret;
}

static int nt9856x_sif_delay_ticks(const struct spi_delay *delay, ulong rate, u32 divider,
				   uint limit, u32 *ticks)
{
	u64 ns;
	u64 count;

	if (delay->unit == SPI_DELAY_UNIT_SCK) {
		count = (u64)delay->value * 2;
	} else {
		switch (delay->unit) {
		case SPI_DELAY_UNIT_USECS:
			ns = (u64)delay->value * NSEC_PER_USEC;
			break;
		case SPI_DELAY_UNIT_NSECS:
			ns = delay->value;
			break;
		default:
			return -EINVAL;
		}
		count = DIV_ROUND_UP_ULL(ns * rate, (u64)NSEC_PER_SEC * divider);
	}

	if (count > limit)
		return -EOPNOTSUPP;
	*ticks = count;

	return 0;
}

static int nt9856x_sif_config(struct nt9856x_sif *sif, struct spi_device *spi,
			      struct spi_transfer *xfer, struct nt9856x_sif_config *config)
{
	ulong rate = clk_get_rate(sif->clk);
	uint words = xfer->len / spi_bpw_to_bytes(xfer->bits_per_word);
	u32 setup;
	u32 hold;
	int ret;

	if (!rate || !xfer->speed_hz)
		return -EINVAL;
	config->divider = DIV_ROUND_UP_ULL(rate, 2ULL * xfer->speed_hz);
	if (!config->divider || config->divider > FIELD_MAX(SIF_CLKCTRL0_CH0) + 1)
		return -EINVAL;
	xfer->effective_speed_hz = rate / (2 * config->divider);

	config->bits = words * xfer->bits_per_word;
	config->dma = sif->dma_enabled && spi_get_chipselect(spi, 0) < SIF_DMA_CHANNELS &&
		      config->bits >= SIF_DMA_MIN_BITS;
	if (config->dma ? words > SIF_DMA_MAX_WORDS : config->bits > SIF_MAX_BITS)
		return -EMSGSIZE;

	ret = nt9856x_sif_delay_ticks(&spi->cs_setup, rate, config->divider,
				      FIELD_MAX(SIF_TIMING_SENS), &setup);
	if (ret)
		return ret;

	ret = nt9856x_sif_delay_ticks(&spi->cs_hold, rate, config->divider,
				      FIELD_MAX(SIF_TIMING_SENH), &hold);
	if (ret)
		return ret;

	config->timing = FIELD_PREP(SIF_TIMING_SENS, setup) | FIELD_PREP(SIF_TIMING_SENH, hold);

	return 0;
}

static size_t nt9856x_sif_max_transfer_size(struct spi_device *spi)
{
	struct nt9856x_sif *sif = spi_controller_get_devdata(spi->controller);

	if (sif->dma_enabled && spi_get_chipselect(spi, 0) < SIF_DMA_CHANNELS)
		return SIF_DMA_MAX_BYTES;

	return SIF_MAX_BITS;
}

static int nt9856x_sif_setup(struct spi_device *spi)
{
	struct nt9856x_sif *sif = spi_controller_get_devdata(spi->controller);
	uint channel = spi_get_chipselect(spi, 0);
	uint mode = spi->mode & (SPI_CPHA | SPI_CPOL);
	u32 mask = SIF_MODE_CH0 << (channel * 4);

	if (!sif->clock_enabled)
		return -ESHUTDOWN;
	if (sif->fault)
		return -EIO;

	if (spi->cs_inactive.value && spi->cs_inactive.unit == SPI_DELAY_UNIT_SCK)
		return -EOPNOTSUPP;

	if (spi->mode & SPI_CS_HIGH)
		mode += ARRAY_SIZE(nt9856x_sif_modes) / 2;
	sif->modes &= ~mask;
	sif->modes |= field_prep(mask, nt9856x_sif_modes[mode]);
	writel(sif->modes, sif->base + SIF_MODE_REG);

	return 0;
}

static int nt9856x_sif_prepare_message(struct spi_controller *host, struct spi_message *message)
{
	struct nt9856x_sif *sif = spi_controller_get_devdata(host);
	struct spi_device *spi = message->spi;
	struct nt9856x_sif_config config;
	struct spi_transfer *xfer;
	int ret;

	if (sif->fault)
		return -EIO;

	/* Separate starts release CS, so the core must not split a CS-held transaction. */
	list_for_each_entry(xfer, &message->transfers, transfer_list) {
		if (!xfer->len || !xfer->tx_buf || xfer->cs_off ||
		    xfer->delay.value || xfer->word_delay.value)
			return -EOPNOTSUPP;

		if (xfer->cs_change == list_is_last(&xfer->transfer_list, &message->transfers))
			return -EOPNOTSUPP;

		ret = nt9856x_sif_config(sif, spi, xfer, &config);
		if (ret)
			return ret;
	}

	return nt9856x_sif_setup(spi);
}

static u32 nt9856x_sif_word(const u8 *tx, uint bytes)
{
	switch (bytes) {
	case 1:
		return *tx;
	case 2:
		return get_unaligned((const u16 *)tx);
	default:
		return get_unaligned((const u32 *)tx);
	}
}

static void nt9856x_sif_pack(struct spi_transfer *xfer, bool lsb, u32 *data)
{
	const u8 *tx = xfer->tx_buf;
	uint bytes = spi_bpw_to_bytes(xfer->bits_per_word);
	uint bit = 0;
	uint offset;
	uint i;
	u32 word;

	for (offset = 0; offset < xfer->len; offset += bytes) {
		word = nt9856x_sif_word(tx + offset, bytes);

		/* SPI words are right aligned; the SIF MSB shifter starts at DR bit 31. */
		for (i = 0; i < xfer->bits_per_word; i++, bit++) {
			uint src = lsb ? i : xfer->bits_per_word - 1 - i;
			uint dst = lsb ? bit % 32 : 31 - bit % 32;

			data[bit / 32] |= ((word >> src) & 1) << dst;
		}
	}
}

static int nt9856x_sif_prepare_dma(struct nt9856x_sif *sif, struct spi_device *spi,
				   struct spi_transfer *xfer)
{
	const u8 *tx = xfer->tx_buf;
	uint bytes = spi_bpw_to_bytes(xfer->bits_per_word);
	uint words = xfer->len / bytes;
	uint len = words * sizeof(u32);
	dma_addr_t addr;
	__le32 *data;
	uint i;
	int ret;

	data = kmalloc(len, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	/* DMA consumes one aligned word per SPI word, including the first address phase. */
	for (i = 0; i < words; i++) {
		u32 word = nt9856x_sif_word(tx + i * bytes, bytes);

		if (!(spi->mode & SPI_LSB_FIRST))
			word <<= 32 - xfer->bits_per_word;
		data[i] = cpu_to_le32(word);
	}

	addr = dma_map_single(sif->dev, data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(sif->dev, addr)) {
		ret = -ENOMEM;
		goto out_free_data;
	}
	if (!IS_ALIGNED(addr, SIF_DMA_ALIGN)) {
		dma_unmap_single(sif->dev, addr, len, DMA_TO_DEVICE);
		ret = -EINVAL;
		goto out_free_data;
	}

	sif->dma_buf = data;
	sif->dma_addr = addr;
	sif->dma_len = len;

	return 0;

out_free_data:
	kfree(data);
	return ret;
}

static int nt9856x_sif_stop_dma(struct nt9856x_sif *sif)
{
	uint channel = sif->dma_channel;
	u32 value;
	int ret;

	if (!sif->dma_active)
		return 0;

	nt9856x_sif_mask_irq(sif);
	writel(SIF_DMA_CTRL0_DISABLE, sif->base + SIF_DMA_CTRL0_REG(channel));
	ret = readl_poll_timeout(sif->base + SIF_DMA_CTRL0_REG(channel),
				 value, !(value & SIF_DMA_CTRL0_EN),
				 SIF_POLL_DELAY_US, SIF_TIMEOUT_US);
	if (!ret)
		ret = readl_poll_timeout(sif->base + SIF_STS_REG,
					 value, !(value & SIF_STS_CHANNEL_BUSY(channel)),
					 SIF_POLL_DELAY_US, SIF_TIMEOUT_US);
	if (ret) {
		sif->fault = true;
		ret = reset_control_assert(sif->reset);
		if (ret) {
			dev_err(sif->dev, "DMA not stopped, retaining buffer\n");
			return ret;
		}
		sif->reset_asserted = true;
		udelay(SIF_RESET_DELAY_US);
	}
	sif->dma_active = false;

	return 0;
}

static irqreturn_t nt9856x_sif_irq(int irq, void *data)
{
	struct nt9856x_sif *sif = data;
	u32 status = readl(sif->base + SIF_INTSTS0_REG);
	u32 enabled = readl(sif->base + SIF_INTEN0_REG);

	status &= enabled & SIF_INTSTS0_DMA_END;
	if (!status)
		return IRQ_NONE;

	writel(SIF_INTEN0_DISABLE, sif->base + SIF_INTEN0_REG);
	writel(status, sif->base + SIF_INTSTS0_REG);
	complete(&sif->complete);

	return IRQ_HANDLED;
}

static int nt9856x_sif_dma_transfer(struct nt9856x_sif *sif, struct spi_device *spi,
				    struct spi_transfer *xfer, uint bits)
{
	uint channel = spi_get_chipselect(spi, 0);
	u32 end = FIELD_PREP(SIF_INTSTS0_DMA_END, BIT(channel));
	u32 value;
	uint timeout;
	ulong completed;
	int ret;

	reinit_completion(&sif->complete);
	writel(end, sif->base + SIF_INTSTS0_REG);

	writel(FIELD_PREP(SIF_DMA_ADDR_START, sif->dma_addr),
	       sif->base + SIF_DMA_ADDR_REG(channel));
	writel(FIELD_PREP(SIF_DMA_CTRL1_SIZE1, sif->dma_len),
	       sif->base + SIF_DMA_CTRL1_REG(channel));

	writel(FIELD_PREP(SIF_INTEN0_DMA_END, BIT(channel)), sif->base + SIF_INTEN0_REG);
	sif->dma_channel = channel;
	sif->dma_active = true;
	writel(SIF_DMA_CTRL0_START, sif->base + SIF_DMA_CTRL0_REG(channel));

	timeout = DIV_ROUND_UP_ULL((u64)bits * 2 * MSEC_PER_SEC, xfer->effective_speed_hz);
	timeout += SIF_DMA_TIMEOUT_MARGIN_MS;
	completed = wait_for_completion_timeout(&sif->complete, msecs_to_jiffies(timeout));
	nt9856x_sif_mask_irq(sif);
	if (!completed) {
		ret = -ETIMEDOUT;
		goto out_stop_dma;
	}

	ret = readl_poll_timeout(sif->base + SIF_DMA_CTRL0_REG(channel),
				 value, !(value & SIF_DMA_CTRL0_EN),
				 SIF_POLL_DELAY_US, SIF_TIMEOUT_US);
	if (ret)
		goto out_stop_dma;

	ret = readl_poll_timeout(sif->base + SIF_STS_REG,
				 value, !(value & SIF_STS_CHANNEL_BUSY(channel)),
				 SIF_POLL_DELAY_US, SIF_TIMEOUT_US);
	if (ret)
		goto out_stop_dma;
	sif->dma_active = false;
	goto out_release_dma;

out_stop_dma:
	nt9856x_sif_stop_dma(sif);
out_release_dma:
	nt9856x_sif_release_dma(sif);
	return ret;
}

static int nt9856x_sif_transfer_one(struct spi_controller *host, struct spi_device *spi,
				    struct spi_transfer *xfer)
{
	struct nt9856x_sif *sif = spi_controller_get_devdata(host);
	struct nt9856x_sif_config config;
	u32 data[SIF_DATA_WORDS] = {};
	uint channel = spi_get_chipselect(spi, 0);
	uint shift = channel * 8;
	uint timing_shift = (channel % 2) * 16;
	u32 empty = SIF_INTSTS0_DATA_EMPTY(channel);
	u32 end = SIF_INTSTS0_TX_END(channel);
	u32 status;
	u32 value;
	u32 command;
	uint offset;
	uint i;
	int ret;

	if (sif->fault)
		return -EIO;

	ret = nt9856x_sif_config(sif, spi, xfer, &config);
	if (ret)
		return ret;

	if (config.dma) {
		ret = nt9856x_sif_prepare_dma(sif, spi, xfer);
		if (ret) {
			if (config.bits > SIF_MAX_BITS)
				return ret;
			config.dma = false;
		}
	}

	value = readl(sif->base + SIF_CLKCTRL0_REG);
	value &= ~(SIF_CLKCTRL0_CH0 << shift);
	value |= FIELD_PREP(SIF_CLKCTRL0_CH0, config.divider - 1) << shift;
	writel(value, sif->base + SIF_CLKCTRL0_REG);

	value = readl(sif->base + SIF_CONF1_REG);
	value &= ~SIF_CONF1_DIR(channel);
	if (channel < SIF_DMA_CHANNELS) {
		value &= ~SIF_CONF1_CONT(channel);
		if (config.dma)
			value |= SIF_CONF1_CONT(channel);
	}
	if (!(spi->mode & SPI_LSB_FIRST))
		value |= SIF_CONF1_DIR(channel);
	writel(value, sif->base + SIF_CONF1_REG);

	value = readl(sif->base + SIF_TIMING_REG(channel));
	value &= ~((SIF_TIMING_SENS | SIF_TIMING_SENH) << timing_shift);
	value |= config.timing << timing_shift;
	writel(value, sif->base + SIF_TIMING_REG(channel));

	value = readl(sif->base + SIF_TXSIZE0_REG);
	value &= ~(SIF_TXSIZE0_CH0 << shift);
	value |= FIELD_PREP(SIF_TXSIZE0_CH0,
			    config.dma ? xfer->bits_per_word : config.bits) << shift;
	writel(value, sif->base + SIF_TXSIZE0_REG);

	if (config.dma) {
		value = readl(sif->base + SIF_CONF2_REG);
		value &= ~(SIF_CONF2_ADDRESS_BITS0 << shift);
		value |= FIELD_PREP(SIF_CONF2_ADDRESS_BITS0, xfer->bits_per_word) << shift;
		writel(value, sif->base + SIF_CONF2_REG);

		return nt9856x_sif_dma_transfer(sif, spi, xfer, config.bits);
	}

	nt9856x_sif_pack(xfer, spi->mode & SPI_LSB_FIRST, data);

	writel(empty | end, sif->base + SIF_INTSTS0_REG);
	command = SIF_CONF0_START(channel);
	for (offset = 0; offset * 32 < config.bits; offset += SIF_WINDOW_WORDS) {
		writel(FIELD_PREP(SIF_DATASEL_CHANNEL, channel), sif->base + SIF_DATASEL_REG);
		for (i = 0; i < SIF_WINDOW_WORDS; i++)
			writel(data[offset + i], sif->base + SIF_DATA_REG(i));

		writel(command, sif->base + SIF_CONF0_REG);
		ret = readl_poll_timeout(sif->base + SIF_INTSTS0_REG,
					 status, status & (empty | end),
					 SIF_POLL_DELAY_US, SIF_TIMEOUT_US);
		if (ret)
			return ret;

		if (status & end) {
			if ((offset + SIF_WINDOW_WORDS) * 32 < config.bits)
				return -EIO;
			writel(empty | end, sif->base + SIF_INTSTS0_REG);
			return 0;
		}

		writel(empty, sif->base + SIF_INTSTS0_REG);
		command = SIF_CONF0_RESTART(channel);
	}

	return -EIO;
}

static void nt9856x_sif_handle_err(struct spi_controller *host, struct spi_message *message)
{
	struct nt9856x_sif *sif = spi_controller_get_devdata(host);
	int ret;

	/* Reset terminates stalled PIO and confirms DMA has relinquished its buffer. */
	ret = nt9856x_sif_recover(sif);
	if (ret)
		dev_err(&host->dev, "failed to recover controller: %d\n", ret);
}

static int nt9856x_sif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *host;
	struct nt9856x_sif *sif;
	ulong rate;
	int irq = -1;
	int ret;

	host = devm_spi_alloc_host(dev, sizeof(*sif));
	if (!host)
		return -ENOMEM;
	sif = spi_controller_get_devdata(host);
	sif->dev = dev;
	sif->irq = -1;
	sif->modes = SIF_MODE_DEFAULT;
	init_completion(&sif->complete);

	sif->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sif->base))
		return PTR_ERR(sif->base);

	sif->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sif->clk))
		return dev_err_probe(dev, PTR_ERR(sif->clk), "failed to get clock\n");

	sif->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(sif->reset))
		return dev_err_probe(dev, PTR_ERR(sif->reset), "failed to get reset\n");

	if (!device_property_read_bool(dev, "novatek,no-dma")) {
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(30));
		if (ret) {
			dev_warn(dev, "DMA unavailable, using PIO\n");
		} else {
			irq = platform_get_irq(pdev, 0);
			if (irq < 0)
				return irq;
			sif->dma_enabled = true;
		}
	}

	ret = clk_prepare_enable(sif->clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clock\n");
	sif->clock_enabled = true;

	ret = nt9856x_sif_recover(sif);
	if (ret)
		goto out_assert_reset;

	rate = clk_get_rate(sif->clk);
	if (!rate) {
		ret = -EINVAL;
		goto out_assert_reset;
	}
	host->min_speed_hz = DIV_ROUND_UP(rate, 2 * (FIELD_MAX(SIF_CLKCTRL0_CH0) + 1));
	host->max_speed_hz = rate / 2;

	host->mode_bits = SPI_CPOL | SPI_CPHA | SPI_CS_HIGH | SPI_LSB_FIRST;
	host->bits_per_word_mask = SPI_BPW_RANGE_MASK(1, 32);
	host->flags = SPI_CONTROLLER_HALF_DUPLEX | SPI_CONTROLLER_NO_RX;
	host->num_chipselect = SIF_CHANNELS;
	host->max_native_cs = SIF_CHANNELS;

	host->max_transfer_size = nt9856x_sif_max_transfer_size;
	host->setup = nt9856x_sif_setup;
	host->prepare_message = nt9856x_sif_prepare_message;
	host->transfer_one = nt9856x_sif_transfer_one;
	host->handle_err = nt9856x_sif_handle_err;
	platform_set_drvdata(pdev, host);

	if (sif->dma_enabled) {
		ret = devm_request_irq(dev, irq, nt9856x_sif_irq, 0, dev_name(dev), sif);
		if (ret)
			goto out_assert_reset;
		sif->irq = irq;
	}

	ret = spi_register_controller(host);
	if (!ret)
		return 0;

	nt9856x_sif_mask_irq(sif);
	if (sif->irq >= 0) {
		devm_free_irq(dev, sif->irq, sif);
		sif->irq = -1;
	}

out_assert_reset:
	reset_control_assert(sif->reset);
	clk_disable_unprepare(sif->clk);
	sif->clock_enabled = false;
	return ret;
}

static void nt9856x_sif_remove(struct platform_device *pdev)
{
	struct spi_controller *host = platform_get_drvdata(pdev);
	struct nt9856x_sif *sif = spi_controller_get_devdata(host);
	int ret;

	spi_unregister_controller(host);

	mutex_lock(&host->io_mutex);
	if (sif->clock_enabled) {
		nt9856x_sif_stop_dma(sif);
		nt9856x_sif_mask_irq(sif);
	}
	if (sif->irq >= 0) {
		devm_free_irq(&pdev->dev, sif->irq, sif);
		sif->irq = -1;
	}

	if (!sif->reset_asserted) {
		ret = reset_control_assert(sif->reset);
		if (!ret) {
			sif->reset_asserted = true;
			udelay(SIF_RESET_DELAY_US);
			sif->dma_active = false;
		}
	}
	if (sif->dma_active) {
		dev_err(&pdev->dev, "DMA not stopped, retaining buffer\n");
		goto out_unlock;
	}

	nt9856x_sif_release_dma(sif);
	if (sif->clock_enabled)
		clk_disable_unprepare(sif->clk);
	sif->clock_enabled = false;

out_unlock:
	mutex_unlock(&host->io_mutex);
}

#ifdef CONFIG_PM_SLEEP
static int nt9856x_sif_suspend(struct device *dev)
{
	struct spi_controller *host = dev_get_drvdata(dev);
	struct nt9856x_sif *sif = spi_controller_get_devdata(host);
	int ret;

	ret = spi_controller_suspend(host);
	if (ret) {
		spi_controller_resume(host);
		return ret;
	}

	mutex_lock(&host->io_mutex);
	if (sif->fault) {
		ret = -EIO;
		goto out_unlock;
	}
	if (sif->dma_active) {
		ret = -EBUSY;
		goto out_unlock;
	}

	nt9856x_sif_mask_irq(sif);

	clk_disable_unprepare(sif->clk);
	sif->clock_enabled = false;

out_unlock:
	mutex_unlock(&host->io_mutex);
	if (ret)
		spi_controller_resume(host);
	return ret;
}

static int nt9856x_sif_resume(struct device *dev)
{
	struct spi_controller *host = dev_get_drvdata(dev);
	struct nt9856x_sif *sif = spi_controller_get_devdata(host);
	int ret;

	mutex_lock(&host->io_mutex);
	ret = clk_prepare_enable(sif->clk);
	if (ret)
		goto out_unlock;
	sif->clock_enabled = true;

	ret = nt9856x_sif_recover(sif);
	if (ret)
		goto out_disable_clock;

	mutex_unlock(&host->io_mutex);

	return spi_controller_resume(host);

out_disable_clock:
	clk_disable_unprepare(sif->clk);
	sif->clock_enabled = false;
out_unlock:
	mutex_unlock(&host->io_mutex);
	return ret;
}
#endif

static const struct dev_pm_ops nt9856x_sif_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(nt9856x_sif_suspend, nt9856x_sif_resume)
};

static const struct of_device_id nt9856x_sif_of_match[] = {
	{ .compatible = "novatek,nt9856x-sif" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt9856x_sif_of_match);

static struct platform_driver nt9856x_sif_driver = {
	.probe = nt9856x_sif_probe,
	.remove = nt9856x_sif_remove,
	.driver = {
		.name = "spi-novatek-sif",
		.of_match_table = nt9856x_sif_of_match,
		.pm = &nt9856x_sif_pm_ops,
	},
};
module_platform_driver(nt9856x_sif_driver);

MODULE_AUTHOR("Evan Zane <evan.zean@fastmail.com>");
MODULE_DESCRIPTION("Novatek NT9856x SIF SPI controller");
MODULE_LICENSE("GPL");
