/*
 * Copyright (c) 2015 Intel Corporation.
 * Copyright (c) 2023 Synopsys, Inc. All rights reserved.
 * Copyright (c) 2023 Meta Platforms
 * Copyright (c) 2024 Alif Semiconductor
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT snps_designware_spi

/* spi_dw.c - Designware SPI driver implementation */

#define LOG_LEVEL CONFIG_SPI_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(spi_dw);

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/arch/cpu.h>

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/pm/device.h>

#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <zephyr/pm/device.h>
#include <zephyr/pm/policy.h>


#ifdef CONFIG_IOAPIC
#include <zephyr/drivers/interrupt_controller/ioapic.h>
#endif

#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/spi/rtio.h>
#include <zephyr/irq.h>

#include "spi_dw.h"
#include "spi_context.h"

#ifdef CONFIG_PINCTRL
#include <zephyr/drivers/pinctrl.h>
#endif

#ifdef CONFIG_SPI_DW_USE_DMA
#include <zephyr/drivers/dma.h>
#define SPI_DW_DMA_FULL_DUPLEX 2
#include <zephyr/sys/reboot.h>
#define SPI_DW_DMA_SEMAPHORE_COUNT SPI_DW_DMA_FULL_DUPLEX
/* DMA only for transfers of at least this many bytes. A DMA setup costs more
 * than the interrupt path for short transfers such as 1..5-byte flash
 * commands and status polls, while long transfers gain from DMA.
 */
#define SPI_DW_DMA_MIN_BYTES 64U
#endif

static inline bool spi_dw_is_slave(struct spi_dw_data *spi)
{
	return (IS_ENABLED(CONFIG_SPI_SLAVE) &&
		spi_context_is_slave(&spi->ctx));
}

static int finish_transfer(const struct device *dev, int error)
{
	struct spi_dw_data *spi = dev->data;
	struct spi_context *ctx = &spi->ctx;
#ifdef CONFIG_SPI_DW_USE_DMA
	const struct spi_dw_config *info = dev->config;
#endif
	/* The synchronous owner drains the final frame with interrupts enabled. */
	uint32_t drain_start = k_cycle_get_32();

	while (!error && test_bit_sr_busy(dev)) {
		if (k_cyc_to_us_floor32(k_cycle_get_32() - drain_start) >= 10000U) {
			error = -ETIMEDOUT;
			break; /* continue through controller/CS/context cleanup */
		}
	}

	/* Disabling interrupts */
	write_imr(dev, DW_SPI_IMR_MASK);
	/* Disabling the controller */
	clear_bit_ssienr(dev);

#ifdef CONFIG_SPI_DW_USE_DMA
	if (info->dma_rx.enabled || info->dma_tx.enabled) {
		/* Disable DMA */
		write_dmacr(dev, 0);
	}
#endif
	if (!spi_dw_is_slave(spi)) {
		if (spi_cs_is_gpio(ctx->config)) {
			spi_context_cs_control(ctx, false);
		} else {
			write_ser(dev, 0);
		}
	} else {
		uint32_t reg_data = read_ctrlr0(dev);

		reg_data &= (spi->dwc_ssi) ? ~DWC_SSI_SPI_CTRLR0_SLV_OE : ~DW_SPI_CTRLR0_SLV_OE;
		write_ctrlr0(dev, reg_data);
	}

	LOG_DBG("SPI transaction completed %s error",
		    error ? "with" : "without");

	return error;
}

static void completed(const struct device *dev, int error)
{
	struct spi_dw_data *spi = dev->data;
	struct spi_context *ctx = &spi->ctx;

	if (!error && (spi_context_tx_on(ctx) || spi_context_rx_on(ctx))) {
		return;
	}

	/* Stop FIFO interrupts before signaling. For synchronous transfers
	 * the owning thread waits for the wire to drain with IRQs enabled.
	 */
	write_imr(dev, DW_SPI_IMR_MASK);
#ifdef CONFIG_SPI_ASYNC
	if (ctx->asynchronous) {
		error = finish_transfer(dev, error);
		pm_device_busy_clear(dev);
	}
#endif
	spi_context_complete(ctx, dev, error);
}

static void push_data(const struct device *dev)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	uint32_t data = 0U;
	uint32_t f_tx;

	if (spi_context_rx_on(&spi->ctx)) {
		f_tx = info->fifo_depth - read_txflr(dev) -
			read_rxflr(dev);
		if ((int)f_tx < 0) {
			f_tx = 0U; /* if rx-fifo is full, hold off tx */
		}
	} else {
		f_tx = info->fifo_depth - read_txflr(dev);
	}

	while (f_tx) {
		if (spi_context_tx_buf_on(&spi->ctx)) {
			switch (spi->dfs) {
			case 1:
				data = UNALIGNED_GET((uint8_t *)
						     (spi->ctx.tx_buf));
				break;
			case 2:
				data = UNALIGNED_GET((uint16_t *)
						     (spi->ctx.tx_buf));
				break;
			case 4:
				data = UNALIGNED_GET((uint32_t *)
						     (spi->ctx.tx_buf));
				break;
			}
		} else if (spi_context_rx_on(&spi->ctx)) {
			/* No need to push more than necessary */
			if ((int)(spi->ctx.rx_len - spi->fifo_diff) <= 0) {
				break;
			}

			data = 0U;
		} else if (spi_context_tx_on(&spi->ctx)) {
			data = 0U;
		} else {
			/* Nothing to push anymore */
			break;
		}

		write_dr(dev, data);

		spi_context_update_tx(&spi->ctx, spi->dfs, 1);
		spi->fifo_diff++;

		f_tx--;
	}

	if (!spi_context_tx_on(&spi->ctx)) {
		/* prevents any further interrupts demanding TX fifo fill */
		write_txftlr(dev, 0);
	}
}

static void pull_data(const struct device *dev)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;

	while (test_bit_sr_rfne(dev)) {
		uint32_t data = read_dr(dev);

		if (spi_context_rx_buf_on(&spi->ctx)) {
			switch (spi->dfs) {
			case 1:
				UNALIGNED_PUT(data, (uint8_t *)spi->ctx.rx_buf);
				break;
			case 2:
				UNALIGNED_PUT(data, (uint16_t *)spi->ctx.rx_buf);
				break;
			case 4:
				UNALIGNED_PUT(data, (uint32_t *)spi->ctx.rx_buf);
				break;
			}
		}

		if (spi_context_rx_on(&spi->ctx)) {
			spi_context_update_rx(&spi->ctx, spi->dfs, 1);
		}

		spi->fifo_diff--;
	}

	if (!spi->ctx.rx_len && spi->ctx.tx_len &&
	    spi->ctx.tx_len < info->fifo_depth) {
		write_rxftlr(dev, spi->ctx.tx_len - 1);
	} else if (spi->ctx.rx_len && read_rxftlr(dev) >= spi->ctx.rx_len) {
		write_rxftlr(dev, spi->ctx.rx_len - 1);
	}
}

#ifdef CONFIG_SPI_DW_USE_DMA
static void spi_dw_dma_callback(const struct device *dma_dev, void *user_data,
	uint32_t channel, int status)
{
	const struct device *dev = (const struct device *)user_data;
	struct spi_dw_data *spi = dev->data;

	/*
	 * Always preserve the first error in dma_cb_status.
	 * Always signal the waiting thread for both RX and TX completions.
	 */
	if (status < 0) {
		LOG_ERR("SPI:%p dma:%p ch:%d callback error: %d", dev, dma_dev, channel, status);
	}

	if (spi->dma_cb_status == 0) {
		spi->dma_cb_status = status;
	}
	k_sem_give(&spi->dma_sem);
}

/**
 * Enable DMA channels based on transfer requirements
 */
static void spi_dw_dma_enable_channels(const struct device *dev,
				      const struct spi_buf_set *tx_bufs,
				      const struct spi_buf_set *rx_bufs)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t reg_data = read_dmacr(dev);

	/* Determine buffer counts safely */
	size_t tx_count = tx_bufs ? tx_bufs->count : 0;
	size_t rx_count = rx_bufs ? rx_bufs->count : 0;

	if (info->dma_tx.enabled && tx_count) {
		reg_data |= DW_SPI_DMACR_TDMAE;
	}
	if (info->dma_rx.enabled && rx_count) {
		reg_data |= DW_SPI_DMACR_RDMAE;
	}

	clear_bit_ssienr(dev);
	write_dmacr(dev, reg_data);
	set_bit_ssienr(dev);
}

/**
 * Calculate optimal burst length that divides evenly into chunk size
 */
static uint32_t spi_dw_dma_calculate_burst_length(uint32_t default_burst, size_t chunk)
{
	uint32_t burst_length = default_burst ? default_burst : 1;

	/* Adjust burst length to be a factor of chunk size */
	while (chunk % burst_length) {
		burst_length--;
	}

	return burst_length;
}

/**
 * Check if there's more data to transfer
 */
static bool spi_dw_dma_has_more_data(const struct spi_dw_dma_state *state)
{
	return (state->tx_idx < state->tx_count) || (state->rx_idx < state->rx_count);
}

/**
 * Setup RX DMA channel for current chunk
 */
/* Shared dummy words: helpers and the transfer loop must compare the same addresses. */
static uint32_t dummy_tx = 0xFF, dummy_rx;

static int spi_dw_dma_setup_rx_channel(const struct device *dev,
				       struct dma_config *dma_cfg,
				       struct dma_block_config *dma_block_cfg,
				       void *rx_ptr, size_t chunk)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t burstlen;
	int ret;

	if (rx_ptr == &dummy_rx) {
		burstlen = 1;
	} else {
		uint32_t dw_spi_rxftlr_dflt = (info->fifo_depth * 1) / 2;

		burstlen = spi_dw_dma_calculate_burst_length(dw_spi_rxftlr_dflt, chunk);
	}

	write_dmardlr(dev, burstlen - 1);
	dma_cfg->dest_burst_length = burstlen;
	dma_cfg->source_burst_length = burstlen;
	dma_cfg->channel_direction = PERIPHERAL_TO_MEMORY;
	dma_cfg->dma_slot = info->dma_rx.periph;
	dma_block_cfg->source_address = (mm_reg_t)DEVICE_MMIO_GET(dev) + DW_SPI_REG_DR;
	dma_block_cfg->dest_address = (uintptr_t)rx_ptr;
	dma_block_cfg->dest_addr_adj = (rx_ptr == &dummy_rx) ?
		DMA_ADDR_ADJ_NO_CHANGE : DMA_ADDR_ADJ_INCREMENT;
	dma_block_cfg->source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;

	ret = dma_config(info->dma_dev, info->dma_rx.ch, dma_cfg);
	if (ret < 0) {
		LOG_ERR("SPI:%p dma_config %p failed %d\n", dev, info->dma_dev, ret);
		return ret;
	}

	ret = dma_start(info->dma_dev, info->dma_rx.ch);
	if (ret < 0) {
		LOG_ERR("SPI:%p dma_start %p failed %d\n", dev, info->dma_dev, ret);
		return ret;
	}

	return 0;
}

/**
 * Setup TX DMA channel for current chunk
 */
static int spi_dw_dma_setup_tx_channel(const struct device *dev,
				       struct dma_config *dma_cfg,
				       struct dma_block_config *dma_block_cfg,
				       const void *tx_ptr, size_t chunk)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t dw_spi_txftlr_dflt = (info->fifo_depth * 1) / 2;
	uint32_t burst_length;
	int ret;

	write_dmatdlr(dev, dw_spi_txftlr_dflt);
	dma_cfg->channel_direction = MEMORY_TO_PERIPHERAL;
	dma_cfg->dma_slot = info->dma_tx.periph;

	if (tx_ptr == &dummy_tx) {
		dma_cfg->source_burst_length = dma_cfg->dest_burst_length = 1;
	} else {
		burst_length = spi_dw_dma_calculate_burst_length(dw_spi_txftlr_dflt, chunk);

		dma_cfg->source_burst_length = burst_length;
		dma_cfg->dest_burst_length = burst_length;
	}

	dma_block_cfg->source_address = (uintptr_t)tx_ptr;
	dma_block_cfg->dest_address = (mm_reg_t)DEVICE_MMIO_GET(dev) + DW_SPI_REG_DR;
	dma_block_cfg->dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	dma_block_cfg->source_addr_adj = (tx_ptr == &dummy_tx) ?
		DMA_ADDR_ADJ_NO_CHANGE : DMA_ADDR_ADJ_INCREMENT;

	ret = dma_config(info->dma_dev, info->dma_tx.ch, dma_cfg);

	if (ret < 0) {
		LOG_ERR("SPI:%p dma_config %p failed %d\n", dev, info->dma_dev, ret);
		return ret;
	}

	ret = dma_start(info->dma_dev, info->dma_tx.ch);
	if (ret < 0) {
		LOG_ERR("SPI:%p dma_start %p failed %d\n", dev, info->dma_dev, ret);
		return ret;
	}

	return 0;
}

/**
 * Wait for DMA completion and check for errors
 */
static int spi_dw_dma_wait_completion(const struct device *dev,
				      const struct spi_dw_dma_state *state, k_timepoint_t deadline)
{
	struct spi_dw_data *spi = dev->data;
	uint8_t expected_completions = (state->is_tx_req && state->is_rx_req) ?
		SPI_DW_DMA_FULL_DUPLEX : 1;

	for (uint8_t i = 0; i < expected_completions; i++) {
		if (k_sem_take(&spi->dma_sem, sys_timepoint_timeout(deadline))) {
			/* Caller stops DMA channels and releases SPI ownership */
			return -ETIMEDOUT;
		}

		/* Check for IRQ error first, then DMA error */
		if (spi->ctx.sync_status < 0) {
			return spi->ctx.sync_status;
		} else if (spi->dma_cb_status < 0) {
			return spi->dma_cb_status;
		}
	}

	return 0;
}

/**
 * Clean up DMA resources on error
 */
static void spi_dw_dma_cleanup(const struct device *dev, int error)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;

	if (error < 0) {
		/* Quiesce the peripheral request source before stopping either channel. */
		write_dmacr(dev, 0);
		int rx = info->dma_rx.enabled ? dma_stop(info->dma_dev, info->dma_rx.ch) : 0;
		int tx = info->dma_tx.enabled ? dma_stop(info->dma_dev, info->dma_tx.ch) : 0;

		if (rx < 0 || tx < 0) {
			/* A live DMA engine can still access the caller's buffers.
			 * An ordinary error return would hand those buffers back.
			 */
			sys_reboot(SYS_REBOOT_COLD);
		}
	}

	completed(dev, error);
	spi->dma_cb_status = 0;
}

static int spi_dw_dma_transceive(const struct device *dev,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	struct spi_dw_dma_state *state = &spi->dma_state;
	int ret = 0;
	/* Dummy DMA addresses are shared with the channel setup helpers. */

	/* Initialize transfer state in device data */
	state->tx_idx = 0;
	state->rx_idx = 0;
	state->tx_off = 0;
	state->rx_off = 0;
	state->tx_count = tx_bufs ? tx_bufs->count : 0;
	state->rx_count = rx_bufs ? rx_bufs->count : 0;

	state->is_fullduplex = state->tx_count && state->rx_count;
	state->is_tx_req = state->is_fullduplex || state->tx_count;
	state->is_rx_req = state->is_fullduplex || state->rx_count;

	/* Share one deadline across all chunks and both channel callbacks. */
	uint64_t bytes = MAX(spi_context_total_tx_len(&spi->ctx),
			     spi_context_total_rx_len(&spi->ctx));
	uint32_t rate = spi->ctx.config->frequency;
	uint64_t wire_ms = rate ? DIV_ROUND_UP(bytes * 8000U, rate) : 0;
	k_timepoint_t deadline = sys_timepoint_calc(K_MSEC(1000 + 2 * wire_ms));

	/* Enable DMA channels */
	spi_dw_dma_enable_channels(dev, tx_bufs, rx_bufs);

	/* Do a dummy write in case of rx only */
	if (!spi_dw_is_slave(spi) && (!tx_bufs || !tx_bufs->buffers)) {
		write_dr(dev, 0x0);
	}

	/* Main transfer loop */
	while (spi_dw_dma_has_more_data(state)) {
		/* Reset semaphore before each chunk transfer */
		k_sem_reset(&spi->dma_sem);
		const struct spi_buf *txb = (tx_bufs && state->tx_idx < state->tx_count) ?
						&tx_bufs->buffers[state->tx_idx] : NULL;
		const struct spi_buf *rxb = (rx_bufs && state->rx_idx < state->rx_count) ?
						&rx_bufs->buffers[state->rx_idx] : NULL;
		size_t tx_len = txb ? txb->len - state->tx_off : 0;
		size_t rx_len = rxb ? rxb->len - state->rx_off : 0;
		if (sys_timepoint_expired(deadline)) {
			ret = -ETIMEDOUT;
			goto dma_out;
		}
		if (tx_len % spi->dfs || rx_len % spi->dfs) {
			ret = -EINVAL; /* a partial frame cannot advance the chunk loop */
			goto dma_out;
		}
		size_t tx_words = tx_len / spi->dfs;
		size_t rx_words = rx_len / spi->dfs;
		size_t chunk = (tx_words && rx_words) ?
					MIN(tx_words, rx_words) : (tx_words ? tx_words : rx_words);

		if (chunk == 0) {
			if (tx_len == 0 && txb) {
				state->tx_idx++;
				state->tx_off = 0;
			}
			if (rx_len == 0 && rxb) {
				state->rx_idx++;
				state->rx_off = 0;
			}
			continue;
		}

		const void *tx_ptr = (txb && txb->buf) ?
					(uint8_t *)txb->buf + state->tx_off : (uint8_t *)&dummy_tx;
		void *rx_ptr = (rxb && rxb->buf) ?
					(uint8_t *)rxb->buf + state->rx_off : (uint8_t *)&dummy_rx;

		/* Setup DMA for this chunk */
		struct dma_config dma_cfg = { 0 };
		struct dma_block_config dma_block_cfg = { 0 };

		dma_cfg.block_count = 1U;
		dma_cfg.dma_callback = spi_dw_dma_callback;
		dma_cfg.error_callback_dis = 1U;
		dma_cfg.user_data = (void *)dev;
		dma_cfg.head_block = &dma_block_cfg;
		dma_cfg.source_data_size = dma_cfg.dest_data_size = spi->dfs;
		dma_block_cfg.block_size = chunk * spi->dfs;

		if (info->dma_rx.enabled && state->is_rx_req) {
			ret = spi_dw_dma_setup_rx_channel(dev, &dma_cfg,
							 &dma_block_cfg, rx_ptr, chunk);
			if (ret < 0) {
				goto dma_out;
			}
		}

		if (info->dma_tx.enabled && state->is_tx_req) {
			ret = spi_dw_dma_setup_tx_channel(dev, &dma_cfg,
							 &dma_block_cfg, tx_ptr, chunk);
			if (ret < 0) {
				goto dma_out;
			}
		}

		/* Wait for DMA completion and check for errors */
		ret = spi_dw_dma_wait_completion(dev, state, deadline);
		if (ret < 0) {
			goto dma_out;
		}

		state->tx_off += chunk * spi->dfs;
		state->rx_off += chunk * spi->dfs;

		/* Update spi->ctx for TX and RX after each chunk (chunk is in words) */
		if (state->is_tx_req) {
			spi_context_update_tx(&spi->ctx, spi->dfs, chunk);
		}
		if (state->is_rx_req) {
			spi_context_update_rx(&spi->ctx, spi->dfs, chunk);
		}

		if (state->tx_off >= (txb ? txb->len : 0)) {
			state->tx_idx++;
			state->tx_off = 0;
		}
		if (state->rx_off >= (rxb ? rxb->len : 0)) {
			state->rx_idx++;
			state->rx_off = 0;
		}
	}

dma_out:
	spi_dw_dma_cleanup(dev, ret);
	return ret;
}
#endif /* CONFIG_SPI_DW_USE_DMA */

static int spi_dw_configure(const struct device *dev,
			    struct spi_dw_data *spi,
			    const struct spi_config *config)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t ctrlr0 = 0U, clk_freq;
	int32_t ret;

	LOG_DBG("%p (prev %p)", config, spi->ctx.config);

	if (spi_context_configured(&spi->ctx, config)) {
		/* Nothing to do */
		return 0;
	}

	/*
	 * set clock frequency from clock_frequency property if valid,
	 * otherwise, get clock frequency from clock manager
	 */
	clk_freq = info->clock_frequency;

	if (!clk_freq) {
		if (!device_is_ready(info->clock_dev)) {
			LOG_ERR("Clock dev not ready");
			return -EINVAL;
		}
		ret = clock_control_configure(info->clock_dev, info->clock_subsys, NULL);
		if (ret != 0) {
			return -EINVAL;
		}
		ret = clock_control_on(info->clock_dev, info->clock_subsys);
		if (ret != 0 && ret != -EALREADY) {
			return -EINVAL;
		}
		ret = clock_control_get_rate(info->clock_dev,
					   info->clock_subsys,
					   &clk_freq);
		if (ret != 0) {
			LOG_ERR("Failed to get clock rate (err %d)", ret);
			return -EINVAL;
		}
		LOG_INF("clk control config clk freq :%u", clk_freq);
	}

	if (config->operation & SPI_HALF_DUPLEX) {
		LOG_ERR("Half-duplex not supported");
		return -ENOTSUP;
	}

	/* Verify if requested op mode is relevant to this controller */
	if (config->operation & SPI_OP_MODE_SLAVE) {
		if (!(info->serial_target)) {
			LOG_ERR("Slave mode not supported");
			return -ENOTSUP;
		}
	} else {
		if (info->serial_target) {
			LOG_ERR("Master mode not supported");
			return -ENOTSUP;
		}
	}

	if ((config->operation & SPI_TRANSFER_LSB) ||
	    (IS_ENABLED(CONFIG_SPI_EXTENDED_MODES) &&
	     (config->operation & (SPI_LINES_DUAL |
				   SPI_LINES_QUAD | SPI_LINES_OCTAL)))) {
		LOG_ERR("Unsupported configuration");
		return -EINVAL;
	}

	if (!(config->operation & SPI_OP_MODE_SLAVE) && !config->frequency) {
		LOG_ERR("Master mode requires non-zero frequency");
		return -EINVAL;
	}

	if (info->max_xfer_size < SPI_WORD_SIZE_GET(config->operation)) {
		LOG_ERR("Max xfer size is %u, word size of %u not allowed",
			info->max_xfer_size, SPI_WORD_SIZE_GET(config->operation));
		return -ENOTSUP;
	}

	/* Word size */
	if (info->max_xfer_size == 32) {
		if (spi->dwc_ssi) {
			ctrlr0 |= DW_SPI_CTRLR0_DFS_16(SPI_WORD_SIZE_GET(config->operation));
		} else {
			ctrlr0 |= DW_SPI_CTRLR0_DFS_32(SPI_WORD_SIZE_GET(config->operation));
		}
	} else {
		ctrlr0 |= DW_SPI_CTRLR0_DFS_16(SPI_WORD_SIZE_GET(config->operation));
	}

	/* Setting SSI_IS_MST in CTRLR0 if it is dwc_ssi on AHB */
	if (!(config->operation & SPI_OP_MODE_SLAVE) && spi->dwc_ssi) {
		ctrlr0 |= DWC_SSI_SPI_IS_MST_BIT;
	}

	/* Determine how many bytes are required per-frame */
	spi->dfs = SPI_WS_TO_DFS(SPI_WORD_SIZE_GET(config->operation));

	/* SPI mode */
	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPOL) {
		ctrlr0 |= (spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_SCPOL : DW_SPI_CTRLR0_SCPOL;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPHA) {
		ctrlr0 |= (spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_SCPH : DW_SPI_CTRLR0_SCPH;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_LOOP) {
		ctrlr0 |= (spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_SRL : DW_SPI_CTRLR0_SRL;
	}

	/* BAUDR accepts even divisors from 2 to 65534. Rounding down
	 * overspeeds the part, and a truncated zero suppresses SCLK.
	 */
	uint32_t divider = 0;

	if (!(config->operation & SPI_OP_MODE_SLAVE)) {
		uint32_t minimum = clk_freq / config->frequency +
				   (clk_freq % config->frequency != 0);

		if (!clk_freq || minimum > 65534U) {
			return -EINVAL;
		}
		divider = MAX(2U, (minimum + 1U) & ~1U);
	}

	/* Installing the configuration */
	write_ctrlr0(dev, ctrlr0);

	/* At this point, it's mandatory to set this on the context! */
	spi->ctx.config = config;

	LOG_DBG("clk freq :%u", clk_freq);

	if (!spi_dw_is_slave(spi)) {
		/* Baud rate and Slave select, for master only */
		write_baudr(dev, divider);
		write_ser(dev, 1 << config->slave);
	}

	if (spi_dw_is_slave(spi)) {
		LOG_DBG("Installed slave config %p:"
			    " ws/dfs %u/%u, mode %u/%u/%u",
			    config,
			    SPI_WORD_SIZE_GET(config->operation), spi->dfs,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPOL) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPHA) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_LOOP) ? 1 : 0);
	} else {
		LOG_DBG("Installed master config %p: freq %uHz (div = %u),"
			    " ws/dfs %u/%u, mode %u/%u/%u, slave %u",
			    config, config->frequency,
			    SPI_DW_CLK_DIVIDER(info->clock_frequency,
					       config->frequency),
			    SPI_WORD_SIZE_GET(config->operation), spi->dfs,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPOL) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPHA) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_LOOP) ? 1 : 0,
			    config->slave);
	}

	return 0;
}

static uint32_t spi_dw_compute_ndf(const struct spi_buf *rx_bufs,
				   size_t rx_count, uint8_t dfs)
{
	uint32_t len = 0U;

	for (; rx_count; rx_bufs++, rx_count--) {
		if (len > (UINT16_MAX - rx_bufs->len)) {
			goto error;
		}

		len += rx_bufs->len;
	}

	if (len) {
		return (len / dfs) - 1;
	}
error:
	return UINT32_MAX;
}

static void spi_dw_update_txftlr(const struct device *dev,
				 struct spi_dw_data *spi)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t dw_spi_txftlr_dflt = (info->fifo_depth * 1) / 2;
	uint32_t reg_data = dw_spi_txftlr_dflt;

	if (spi_dw_is_slave(spi)) {
		if (!spi->ctx.tx_len) {
			reg_data = 0U;
		} else if (spi->ctx.tx_len < dw_spi_txftlr_dflt) {
			reg_data = spi->ctx.tx_len - 1;
		}
	}

	LOG_DBG("TxFTLR: %u", reg_data);

	write_txftlr(dev, reg_data);
}

#ifdef CONFIG_PM_DEVICE
static int spi_dw_resume(const struct device *dev);

static bool *spi_restore_pending(const struct device *dev)
{
#define RESTORE_SLOT(inst)                                                     \
	if (dev == DEVICE_DT_INST_GET(inst)) {                                 \
		static bool pending;                                           \
		return &pending;                                               \
	}
	DT_INST_FOREACH_STATUS_OKAY(RESTORE_SLOT)
#undef RESTORE_SLOT
	CODE_UNREACHABLE;
}

static int spi_ensure_active(const struct device *dev)
{
	enum pm_device_state state;
	int err = pm_device_state_get(dev, &state);

	if (err) {
		return err;
	}
	if (state == PM_DEVICE_STATE_SUSPENDED) {
		return pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME);
	}
	if (state != PM_DEVICE_STATE_ACTIVE) {
		return -EIO;
	}
	return *spi_restore_pending(dev) ? spi_dw_resume(dev) : 0;
}
#endif

static int transceive(const struct device *dev,
		      const struct spi_config *config,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	uint32_t tmod = DW_SPI_CTRLR0_TMOD_TX_RX;
	uint32_t dw_spi_rxftlr_dflt = (info->fifo_depth * 1) / 2;
	uint32_t reg_data;
	int ret;

	spi_context_lock(&spi->ctx, asynchronous, cb, userdata, config);
	pm_device_busy_set(dev);
#ifdef CONFIG_PM_DEVICE
	ret = spi_ensure_active(dev);
	if (ret) {
		/* Pins or clocks may still be unavailable. Drop ownership
		 * without attempting another GPIO or register access.
		 */
		pm_device_busy_clear(dev);
		spi->ctx.owner = NULL;
		k_sem_give(&spi->ctx.lock);
		return ret;
	}
#endif
	clear_bit_ssienr(dev);
	k_sem_reset(&spi->ctx.sync);
	spi->ctx.sync_status = 0;

	/* Configure */
	ret = spi_dw_configure(dev, spi, config);
	if (ret) {
		goto out;
	}

	if (!rx_bufs || !rx_bufs->buffers) {
		tmod = (spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_TMOD_TX : DW_SPI_CTRLR0_TMOD_TX;
	} else if (!tx_bufs || !tx_bufs->buffers) {
		tmod = (spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_TMOD_RX : DW_SPI_CTRLR0_TMOD_RX;
	}

	/* ToDo: add a way to determine EEPROM mode */

	if (tmod >= ((spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_TMOD_RX : DW_SPI_CTRLR0_TMOD_RX) &&
	    !spi_dw_is_slave(spi)) {
		reg_data = spi_dw_compute_ndf(rx_bufs->buffers,
					      rx_bufs->count,
					      spi->dfs);
		if (reg_data == UINT32_MAX) {
			ret = -EINVAL;
			goto out;
		}

		write_ctrlr1(dev, reg_data);
	} else {
		write_ctrlr1(dev, 0);
	}

	if (spi_dw_is_slave(spi)) {
		/* Enabling MISO line relevantly */
		if ((tmod == DW_SPI_CTRLR0_TMOD_RX) || (tmod == DWC_SSI_SPI_CTRLR0_TMOD_RX)) {
			tmod |= (spi->dwc_ssi) ? DWC_SSI_SPI_CTRLR0_SLV_OE : DW_SPI_CTRLR0_SLV_OE;
		} else {
			tmod &= (spi->dwc_ssi) ? ~DWC_SSI_SPI_CTRLR0_SLV_OE : ~DW_SPI_CTRLR0_SLV_OE;
		}
	}

	/* Updating TMOD in CTRLR0 register */
	reg_data = read_ctrlr0(dev);
	reg_data &= (spi->dwc_ssi) ? ~DWC_SSI_SPI_CTRLR0_TMOD_RESET : ~DW_SPI_CTRLR0_TMOD_RESET;
	reg_data |= tmod;

	/* Updating SSTE */
	if (spi->dwc_ssi) {
		if (info->slv_slct_toggle) {
			reg_data |= DWC_SSI_CTRLR0_SSTE;
		} else {
			reg_data &= ~DWC_SSI_CTRLR0_SSTE;
		}
	} else {
		if (info->slv_slct_toggle) {
			reg_data |= DW_SPI_CTRLR0_SSTE;
		} else {
			reg_data &= ~DW_SPI_CTRLR0_SSTE;
		}
	}

	write_ctrlr0(dev, reg_data);

	/* Set buffers info */
	spi_context_buffers_setup(&spi->ctx, tx_bufs, rx_bufs, spi->dfs);
#ifdef CONFIG_SPI_DW_USE_DMA
	bool use_dma = !asynchronous && (!tx_bufs || !tx_bufs->count || info->dma_tx.enabled) &&
		       (!rx_bufs || !rx_bufs->count || info->dma_rx.enabled) &&
		       MAX(spi_context_total_tx_len(&spi->ctx),
			   spi_context_total_rx_len(&spi->ctx)) >= SPI_DW_DMA_MIN_BYTES; /* bytes */
#endif

	spi->fifo_diff = 0U;

	/* Tx Threshold */
	spi_dw_update_txftlr(dev, spi);

	/* Does Rx thresholds needs to be lower? */
	reg_data = dw_spi_rxftlr_dflt;

	if (spi_dw_is_slave(spi)) {
		if (spi->ctx.rx_len &&
		    spi->ctx.rx_len <= dw_spi_rxftlr_dflt) {
			reg_data = spi->ctx.rx_len - 1;
		}
	} else {
		if (spi->ctx.rx_len && spi->ctx.rx_len < info->fifo_depth) {
			reg_data = spi->ctx.rx_len - 1;
		}
	}

	/* Rx Threshold */
	write_rxftlr(dev, reg_data);

	/* Enable interrupts */
	reg_data = DW_SPI_IMR_UNMASK;
	if ((!tx_bufs || !tx_bufs->buffers)) {
		reg_data &= DW_SPI_IMR_MASK_TX;
	}
	if ((!rx_bufs || !rx_bufs->buffers)) {
		reg_data &= DW_SPI_IMR_MASK_RX;
	}

#ifdef CONFIG_SPI_DW_USE_DMA
	if (use_dma && info->dma_tx.enabled && tx_bufs && tx_bufs->buffers) {
		reg_data &= ~(DW_SPI_IMR_TXEIM);
	}
	if (use_dma && info->dma_rx.enabled && rx_bufs && rx_bufs->buffers) {
		reg_data &= ~(DW_SPI_IMR_RXFIM);
	}
#endif

	if (!spi_dw_is_slave(spi)) {
		write_imr(dev, reg_data);

		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, true);
		} else {
			write_ser(dev, BIT(config->slave));
		}
	} else {
		/*
		 * In slave mode, keep interrupts masked until after SSI is
		 * enabled and the TX FIFO is prefilled.  Some controllers fault
		 * on DR writes while SSIENR is 0, but waiting for TXEIS leaves
		 * a window where the master can clock an empty TX FIFO.
		 */
		write_imr(dev, DW_SPI_IMR_MASK);
	}

	LOG_DBG("Enabling controller");
	set_bit_ssienr(dev);

	if (spi_dw_is_slave(spi)) {
		if (spi_context_tx_on(&spi->ctx)
#ifdef CONFIG_SPI_DW_USE_DMA
		    && !use_dma
#endif
		    ) {
			push_data(dev);
		}

		write_imr(dev, reg_data);
	}

	/* Do a dummy write in case of rx only */
	if (!spi_dw_is_slave(spi) && (!tx_bufs || !tx_bufs->buffers)) {
		write_dr(dev, 0x0);
	}

#ifdef CONFIG_SPI_DW_USE_DMA
	if (use_dma) {
		ret = spi_dw_dma_transceive(dev, tx_bufs, rx_bufs);
	}
#endif

	if (!ret) {
		ret = spi_context_wait_for_completion(&spi->ctx);
	}
	if (!asynchronous) {
		if (ret == -ETIMEDOUT) {
			unsigned int key = irq_lock();

			write_imr(dev, DW_SPI_IMR_MASK);
			clear_bit_ssienr(dev);
			clear_interrupts(dev);
			k_sem_reset(&spi->ctx.sync);
			irq_unlock(key);
		}
		ret = finish_transfer(dev, ret);
	}

out:
	/* Sync caller owns the bus through cleanup. An async transfer
	 * clears its busy flag in completed(), before invoking its callback.
	 */
	if (asynchronous && ret == 0) {
		return 0;
	}
	pm_device_busy_clear(dev);
	if (ret < 0) {
		spi_context_unlock_unconditionally(&spi->ctx);
	} else {
		spi_context_release(&spi->ctx, ret);
	}

	return ret;
}

static int spi_dw_transceive(const struct device *dev,
			     const struct spi_config *config,
			     const struct spi_buf_set *tx_bufs,
			     const struct spi_buf_set *rx_bufs)
{
	LOG_DBG("%p, %p, %p", dev, tx_bufs, rx_bufs);

	return transceive(dev, config, tx_bufs, rx_bufs, false, NULL, NULL);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_dw_transceive_async(const struct device *dev,
				   const struct spi_config *config,
				   const struct spi_buf_set *tx_bufs,
				   const struct spi_buf_set *rx_bufs,
				   spi_callback_t cb,
				   void *userdata)
{
	LOG_DBG("%p, %p, %p, %p, %p", dev, tx_bufs, rx_bufs, cb, userdata);

	return transceive(dev, config, tx_bufs, rx_bufs, true, cb, userdata);
}
#endif /* CONFIG_SPI_ASYNC */

static int spi_dw_release(const struct device *dev,
			  const struct spi_config *config)
{
	struct spi_dw_data *spi = dev->data;

	if (!spi_context_configured(&spi->ctx, config)) {
		return -EINVAL;
	}

	spi_context_unlock_unconditionally(&spi->ctx);

	return 0;
}

void spi_dw_isr(const struct device *dev)
{
	uint32_t int_status;
	int error = 0;

	int_status = read_isr(dev);
	if (!int_status) {
		/* Stale NVIC pending after abort */
		return;
	}

	LOG_DBG("SPI %p int_status 0x%x - (tx: %d, rx: %d)", dev, int_status,
		read_txflr(dev), read_rxflr(dev));

	if (int_status & DW_SPI_ISR_ERRORS_MASK) {
		error = -EIO;
#ifdef CONFIG_SPI_DW_USE_DMA
		const struct spi_dw_config *info = dev->config;
		struct spi_dw_data *spi = dev->data;

		if ((info->dma_rx.enabled || info->dma_tx.enabled) && read_dmacr(dev) != 0U) {
			/* Only set sync_status and signal thread context,
			 * do not call dma_stop here
			 */
			spi->ctx.sync_status = error;
			clear_interrupts(dev);
			/* Disabling interrupts */
			write_imr(dev, DW_SPI_IMR_MASK);
			k_sem_give(&spi->dma_sem);
			LOG_ERR("SPI %p int_status 0x%x - (tx: %d, rx: %d)", dev, int_status,
				read_dmatdlr(dev), read_dmardlr(dev));
			return;
		}
#endif
		goto out;
	}

	if (int_status & DW_SPI_ISR_RXFIS) {
		pull_data(dev);
	}

	if (int_status & DW_SPI_ISR_TXEIS) {
		push_data(dev);
	}

out:
	clear_interrupts(dev);
	completed(dev, error);
}

static DEVICE_API(spi, dw_spi_api) = {
	.transceive = spi_dw_transceive,
#ifdef CONFIG_SPI_ASYNC
	.transceive_async = spi_dw_transceive_async,
#endif /* CONFIG_SPI_ASYNC */
#ifdef CONFIG_SPI_RTIO
	.iodev_submit = spi_rtio_iodev_default_submit,
#endif
	.release = spi_dw_release,
};

int spi_dw_init(const struct device *dev)
{
	int err;
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;

#ifdef CONFIG_PINCTRL
	pinctrl_apply_state(info->pcfg, PINCTRL_STATE_DEFAULT);
#endif

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	info->config_func();

	/* Masking interrupt and making sure controller is disabled */
	write_imr(dev, DW_SPI_IMR_MASK);
	clear_bit_ssienr(dev);

	/* update rx sample delay */
	write_rxdly(dev, info->rx_delay);

	LOG_DBG("Designware SPI driver initialized on device: %p", dev);

#ifdef CONFIG_SPI_DW_USE_DMA
	if (info->dma_rx.enabled || info->dma_tx.enabled) {
		if (!device_is_ready(info->dma_dev)) {
			LOG_ERR("SPI DMA %s not ready", info->dma_dev->name);
			return -ENODEV;
		}
	}

	k_sem_init(&spi->dma_sem, 0, SPI_DW_DMA_SEMAPHORE_COUNT);
#endif

	err = spi_context_cs_configure_all(&spi->ctx);
	if (err < 0) {
		return err;
	}

	spi_context_unlock_unconditionally(&spi->ctx);

	return 0;
}

#if defined CONFIG_PM_DEVICE

/** SPI DW: Suspend */
static int spi_dw_suspend(const struct device *dev)
{
	int ret;
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;

	/* The system PM rollback list excludes the device whose suspend
	 * failed. Keep a restore obligation even after a partial suspend.
	 */
	if (*spi_restore_pending(dev)) {
		ret = spi_dw_resume(dev);
		if (ret) {
			return ret;
		}
	}
	*spi_restore_pending(dev) = true;
	spi->ctx.config = NULL;
	/* Masking interrupt */
	write_imr(dev, DW_SPI_IMR_MASK);

	/* Disable the controller */
	clear_bit_ssienr(dev);

#if defined(CONFIG_PINCTRL)
	/* Apply sleep pin configuration if available */
	if (info->pcfg != NULL) {
		ret = pinctrl_apply_state(info->pcfg, PINCTRL_STATE_SLEEP);
		if (ret < 0 && ret != -ENOENT) {
			/* Ignore -ENOENT (sleep state not defined) */
			LOG_ERR("pin apply pin for: %s ", dev->name);
			return ret;
		}
	}
#endif

	if (info->clock_dev != NULL) {
		ret = clock_control_off(info->clock_dev, info->clock_subsys);
		if (ret != 0 && ret != -EALREADY) {
			LOG_ERR("clk disable failed [%d]", ret);
			return -EINVAL;
		}
	}

	/* clear config */
	spi->ctx.config = NULL;

	LOG_DBG("PM: Suspended %s", dev->name);

	return 0;
}

/** SPI DW: Resume */
static int spi_dw_resume(const struct device *dev)
{
	int ret;
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;

#if defined(CONFIG_PINCTRL)
	/* Apply sleep pin configuration if available */
	if (info->pcfg != NULL) {
		ret = pinctrl_apply_state(info->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0 && ret != -ENOENT) {
			/* Ignore -ENOENT (sleep state not defined) */
			LOG_ERR("pin apply failed [%d]", ret);
			return ret;
		}
	}
#endif
	if (info->clock_dev != NULL) {
		ret = clock_control_on(info->clock_dev, info->clock_subsys);
		if (ret != 0 && ret != -EALREADY) {
			LOG_ERR("clk enable failed [%d]", ret);
			return -EINVAL;
		}
	}

	clear_bit_ssienr(dev);

	/* update rx sample delay */
	write_rxdly(dev, info->rx_delay);

	ret = spi_context_cs_configure_all(&spi->ctx);
	if (ret < 0) {
		return ret;
	}

	spi_context_cs_control(&spi->ctx, false);
	*spi_restore_pending(dev) = false;

	LOG_DBG("PM: Resumed %s", dev->name);

	return 0;
}

/**
 * @brief SPI DW PM device action handler
 *
 * Handles power management state transitions for the SPI device.
 * Coordinates with power domain via PM framework.
 *
 * @param dev SPI device struct
 * @param action PM device action
 *
 * @return 0 if successful, negative errno otherwise
 */
static int spi_dw_pm_action(const struct device *dev, enum pm_device_action action)
{
	int ret = 0;

	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		/* Device is powered - restore SPI state */
		ret = spi_dw_resume(dev);
		break;

	case PM_DEVICE_ACTION_SUSPEND:
		/* Save SPI state and prepare for power down */
		ret = spi_dw_suspend(dev);
		break;

	case PM_DEVICE_ACTION_TURN_OFF:
	case PM_DEVICE_ACTION_TURN_ON:
		/* Power domain handling is automatic via PM framework */
		break;

	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}
#endif /* CONFIG_PM_DEVICE */


#define SPI_DW_INST_DMA_IS_ENABLED(inst)                                       \
			UTIL_OR(DT_INST_DMAS_HAS_NAME(inst, txdma),            \
				DT_INST_DMAS_HAS_NAME(inst, rxdma))

#define SPI_DW_DMA_INIT(inst)                                                          \
	IF_ENABLED(DT_INST_DMAS_HAS_NAME(inst, txdma),                                 \
		(.dma_tx.enabled = 1,                                                  \
		 .dma_tx.ch = DT_INST_DMAS_CELL_BY_NAME(inst, txdma, channel),         \
		 .dma_tx.periph = DT_INST_DMAS_CELL_BY_NAME(inst, txdma, periph),))    \
	IF_ENABLED(DT_INST_DMAS_HAS_NAME(inst, rxdma),                                 \
		(.dma_rx.enabled = 1,                                                  \
		 .dma_rx.ch = DT_INST_DMAS_CELL_BY_NAME(inst, rxdma, channel),         \
		 .dma_rx.periph = DT_INST_DMAS_CELL_BY_NAME(inst, rxdma, periph),))    \
	COND_CODE_1(DT_INST_DMAS_HAS_NAME(inst, txdma),                                \
		(.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(inst, txdma)),),   \
		(.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(inst, rxdma)),))


#define SPI_CFG_IRQS_SINGLE_ERR_LINE(inst)					\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rx_avail, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, tx_req, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, tx_req, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, err_int, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, err_int, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, tx_req, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, err_int, irq));

#define SPI_CFG_IRQS_MULTIPLE_ERR_LINES(inst)					\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rx_avail, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, tx_req, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, tx_req, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, txo_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, txo_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rxo_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rxo_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rxu_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rxu_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, mst_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, mst_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, tx_req, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, txo_err, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rxo_err, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rxu_err, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, mst_err, irq));

#define SPI_DW_IRQ_HANDLER(inst)                                   \
void spi_dw_irq_config_##inst(void)                                \
{                                                                  \
COND_CODE_1(IS_EQ(DT_NUM_IRQS(DT_DRV_INST(inst)), 1),              \
	(IRQ_CONNECT(DT_INST_IRQN(inst),                           \
		DT_INST_IRQ(inst, priority),                       \
		spi_dw_isr, DEVICE_DT_INST_GET(inst),              \
		0);                                                \
	irq_enable(DT_INST_IRQN(inst));),                          \
	(COND_CODE_1(IS_EQ(DT_NUM_IRQS(DT_DRV_INST(inst)), 3),     \
		(SPI_CFG_IRQS_SINGLE_ERR_LINE(inst)),		   \
		(SPI_CFG_IRQS_MULTIPLE_ERR_LINES(inst)))))	   \
}

#define SPI_DW_INIT(inst)                                                                   \
	IF_ENABLED(CONFIG_PINCTRL, (PINCTRL_DT_INST_DEFINE(inst);))                         \
	SPI_DW_IRQ_HANDLER(inst);                                                           \
	static struct spi_dw_data spi_dw_data_##inst = {                                    \
		SPI_CONTEXT_INIT_LOCK(spi_dw_data_##inst, ctx),                             \
		SPI_CONTEXT_INIT_SYNC(spi_dw_data_##inst, ctx),                             \
		SPI_CONTEXT_CS_GPIOS_INITIALIZE(DT_DRV_INST(inst), ctx)                     \
		SPI_UPDATE_DWC_SSI_FLAG(DT_DRV_INST(inst), dwc_ssi)			    \
	};                                                                                  \
	static const struct spi_dw_config spi_dw_config_##inst = {                             \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(inst)),                                       \
		COND_CODE_1(                                                                   \
			DT_NODE_HAS_PROP(DT_INST_PHANDLE(inst, clocks), clock_frequency),      \
			(                                                                      \
				.clock_frequency =                                             \
					DT_INST_PROP_BY_PHANDLE(inst, clocks, clock_frequency),\
				.clock_dev = NULL,                                             \
				.clock_subsys = NULL,                                          \
			),                                                                     \
			(                                                                      \
				.clock_frequency = 0,                                          \
				.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(inst)),         \
				.clock_subsys =                                                \
					(clock_control_subsys_t)DT_INST_PHA(inst, clocks, clkid),\
			)                                                                        \
		)                                                                                \
		.config_func = spi_dw_irq_config_##inst,                                    \
		.serial_target = DT_INST_PROP(inst, serial_target),                         \
		.fifo_depth = DT_INST_PROP(inst, fifo_depth),                               \
		.max_xfer_size = DT_INST_PROP(inst, max_xfer_size),                         \
		.rx_delay = DT_INST_PROP(inst, rx_delay),                                   \
		.slv_slct_toggle = DT_INST_PROP(inst, slv_slct_toggle),                     \
		IF_ENABLED(CONFIG_PINCTRL, (.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),)) \
		COND_CODE_1(DT_INST_PROP(inst, aux_reg),                                    \
			(.read_func = aux_reg_read,                                         \
			.write_func = aux_reg_write,                                        \
			.set_bit_func = aux_reg_set_bit,                                    \
			.clear_bit_func = aux_reg_clear_bit,                                \
			.test_bit_func = aux_reg_test_bit,),                                \
			(.read_func = reg_read,                                             \
			.write_func = reg_write,                                            \
			.set_bit_func = reg_set_bit,                                        \
			.clear_bit_func = reg_clear_bit,                                    \
			.test_bit_func = reg_test_bit,))                                    \
		IF_ENABLED(CONFIG_SPI_DW_USE_DMA,					    \
		    (COND_CODE_1(SPI_DW_INST_DMA_IS_ENABLED(inst),			    \
		    (SPI_DW_DMA_INIT(inst)), ())))					    \
	};                                                                                  \
	PM_DEVICE_DT_INST_DEFINE(inst, spi_dw_pm_action);				    \
	SPI_DEVICE_DT_INST_DEFINE(inst,                                                     \
		spi_dw_init,                                                                \
		PM_DEVICE_DT_INST_GET(inst),                                                \
		&spi_dw_data_##inst,                                                        \
		&spi_dw_config_##inst,                                                      \
		POST_KERNEL,                                                                \
		CONFIG_SPI_INIT_PRIORITY,                                                   \
		&dw_spi_api);

DT_INST_FOREACH_STATUS_OKAY(SPI_DW_INIT)
