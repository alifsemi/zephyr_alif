/*
 * Copyright (C) 2024 Alif Semiconductor.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT issi_xspi_flash_controller

#include <string.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/flash/alif_flash_api_extensions.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>

#include "flash_ospi_is25wx.h"

LOG_MODULE_REGISTER(OSPI_FLASH, CONFIG_FLASH_LOG_LEVEL);

#define OSPI_FLASH_NODE DT_NODELABEL(ospi_flash)
#define OSPI_CTRL_NODE  DT_PARENT(OSPI_FLASH_NODE)

#define OSPI_AES_REG_NODE_NAME aes_reg

#define ADDR_IS_SEC_ALIGNED(addr, _bits) ((addr)&BIT_MASK(_bits))
#define FLASH_SEC_SIZE_BIT               12

static void flash_alif_ospi_irq_config_func(const struct device *dev);

static int get_dfs(int block_size)
{
	switch (block_size) {
	case 1:
		return OSPI_DFS_BITS_8;
	case 2:
		return OSPI_DFS_BITS_16;
	case 4:
		return OSPI_DFS_BITS_32;
	default:
		return 0;
	}
}

static inline int32_t err_map_alif_hal_to_zephyr(int32_t err)
{
	int e_code;

	switch (err) {
	case OSPI_ERR_NONE:
		e_code = 0;
		break;
	case OSPI_ERR_INVALID_PARAM:
	case OSPI_ERR_INVALID_HANDLE:
		e_code = -EINVAL;
		break;
	case OSPI_ERR_INVALID_STATE:
		e_code = -EPERM;
		break;
	case OSPI_ERR_CTRL_BUSY:
		e_code = -EBUSY;
		break;
	default:
		e_code = -EIO;
	}

	return e_code;
}

static void hal_event_update(uint32_t event_status, void *user_data)
{
	struct alif_flash_ospi_dev_data *dev_data = (struct alif_flash_ospi_dev_data *)user_data;

	k_event_post(&dev_data->event_f, event_status);
}

/* Serialize teardown with an ISR that may still be using the transfer buffers. */
static void flash_ospi_abort(const struct device *dev)
{
	const struct alif_flash_ospi_config *cfg = dev->config;
	struct alif_flash_ospi_dev_data *data = dev->data;
	struct ospi_regs *regs = (struct ospi_regs *)cfg->regs;
	k_spinlock_key_t key = k_spin_lock(&data->irq_lock);

	ospi_mask_interrupts(regs);
	ospi_disable(regs);
	(void)regs->OSPI_ICR;
	ospi_control_ss(regs, DT_PROP(OSPI_CTRL_NODE, cs_pin), SPI_SS_STATE_DISABLE);
	k_spin_unlock(&data->irq_lock, key);
	k_event_clear(&data->event_f, OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);
}

/* Resume runs with IRQs locked. Limit polling even if kernel ticks stop. */
static int flash_ospi_wait_event(const struct device *dev, k_timepoint_t deadline)
{
	struct alif_flash_ospi_dev_data *data = dev->data;
	uint32_t events = OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST;
	uint32_t match = 0;

	if (data->poll_mode) {
		for (uint32_t i = 0; i < OSPI_PM_POLL_LIMIT; i++) {
			alif_hal_ospi_irq_handler(data->ospi_handle);
			match = k_event_wait(&data->event_f, events, false, K_NO_WAIT);
			if (match != 0U || sys_timepoint_expired(deadline)) {
				break;
			}
		}
	} else {
		match = k_event_wait(&data->event_f, events, false,
			sys_timepoint_timeout(deadline));
	}

	if (match != OSPI_EVENT_TRANSFER_COMPLETE) {
		flash_ospi_abort(dev);
		return match == 0U ? -ETIMEDOUT : -EIO;
	}

	return 0;
}

static int flash_ospi_set_cs(const struct device *dev, int activate, k_timepoint_t deadline)
{
	struct alif_flash_ospi_dev_data *data = dev->data;
	uint32_t attempts = 0;
	int ret;

	do {
		ret = alif_hal_ospi_cs_enable(data->ospi_handle, activate);
		if (ret != OSPI_ERR_CTRL_BUSY) {
			ret = err_map_alif_hal_to_zephyr(ret);
			return ret;
		}
	} while (!sys_timepoint_expired(deadline) &&
		 (!data->poll_mode || ++attempts < OSPI_PM_POLL_LIMIT));

	if (activate == SLAVE_DE_ACTIVATE) {
		flash_ospi_abort(dev);
	}
	return -ETIMEDOUT;
}

static int set_cs_pin(const struct device *dev, int activate)
{
	k_timepoint_t deadline = sys_timepoint_calc(K_MSEC(OSPI_TRANSFER_TIMEOUT_MS));
	int ret;

	ret = flash_ospi_set_cs(dev, activate, deadline);
	return ret;
}

static int32_t read_status_reg(const struct device *dev, uint8_t command, uint8_t *stat,
			       k_timepoint_t deadline)
{
	k_timepoint_t transfer_end = sys_timepoint_calc(K_MSEC(OSPI_TRANSFER_TIMEOUT_MS));
	int32_t ret;
	uint32_t cmd_buf[2] = {0};

	struct alif_flash_ospi_dev_data *dev_data = dev->data;

	/* A single stalled transfer must not consume the entire chip-erase budget. */
	if (sys_timepoint_cmp(transfer_end, deadline) < 0) {
		deadline = transfer_end;
	}

	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_0_BITS;
	dev_data->trans_conf.ddr_enable = OSPI_DDR_ENABLE;
	dev_data->trans_conf.wait_cycles = 8;

	cmd_buf[0] = command;
	*stat = OSPI_FLASH_CMD_READ_STATUS_ERR;

	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = flash_ospi_set_cs(dev, SLAVE_ACTIVATE, deadline);
	if (ret != 0) {
		return ret;
	}

	k_event_clear(&dev_data->event_f, OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

	if (sys_timepoint_expired(deadline)) {
		flash_ospi_abort(dev);
		return -ETIMEDOUT;
	}

	ret = alif_hal_ospi_transfer(dev_data->ospi_handle, &cmd_buf[0], &cmd_buf[1], 1);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		flash_ospi_set_cs(dev, SLAVE_DE_ACTIVATE, deadline);
		return ret;
	}

	ret = flash_ospi_wait_event(dev, deadline);
	if (ret != 0) {
		return ret;
	}

	ret = flash_ospi_set_cs(dev, SLAVE_DE_ACTIVATE, deadline);
	if (ret != 0) {
		return ret;
	}

	*stat = (uint8_t)cmd_buf[1];
	return ret;
}

/*
 * Clear latched flash errors while the device is ready.
 */
static int flash_ospi_clear_flag_status(const struct device *dev)
{
	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	uint32_t cmd = CMD_CLEAR_FLAG_STATUS;
	int ret, cs_ret;

	dev_data->trans_conf.frame_size = OSPI_DFS_BITS_16;
	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_0_BITS;
	dev_data->trans_conf.wait_cycles = 0;

	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_cs_pin(dev, SLAVE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	k_event_clear(&dev_data->event_f, OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);
	ret = alif_hal_ospi_send(dev_data->ospi_handle, &cmd, 1U);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		goto out;
	}

	ret = flash_ospi_wait_event(dev, sys_timepoint_calc(K_MSEC(OSPI_TRANSFER_TIMEOUT_MS)));
	if (ret != 0) {
		return ret;
	}

out:
	cs_ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	if (ret == 0) {
		ret = cs_ret;
	}
	return ret;
}

/*
 * Poll until ready or the elapsed-time limit expires.
 */
static int flash_ospi_poll_ready_status(const struct device *dev, k_timeout_t poll_delay,
				      uint8_t *val, uint32_t timeout_ms)
{
	const struct alif_flash_ospi_dev_data *data = dev->data;
	k_timepoint_t deadline = sys_timepoint_calc(K_MSEC(timeout_ms));
	uint32_t retries = DIV_ROUND_UP(timeout_ms * 1000U, OSPI_POLL_INTERVAL_US);
	int ret;

	do {
		ret = read_status_reg(dev, CMD_READ_FLAG_STATUS, val, deadline);
		if (ret != 0) {
			return ret;
		}

		if ((*val & FLAG_STATUS_READY) != 0U) {
			return 0;
		}

		if (sys_timepoint_expired(deadline)) {
			return -ETIMEDOUT;
		}

		/* System resume can run with interrupts locked and ticks stopped. */
		if (data->poll_mode) {
			if (--retries == 0U) {
				return -ETIMEDOUT;
			}
			k_busy_wait(OSPI_POLL_INTERVAL_US);
			continue;
		}

		k_timeout_t remaining = sys_timepoint_timeout(deadline);

		k_sleep(remaining.ticks < poll_delay.ticks ? remaining : poll_delay);
		if (sys_timepoint_expired(deadline)) {
			return -ETIMEDOUT;
		}
	} while (true);
}

/*
 * Wait for completion and report program or erase errors.
 */
static int flash_ospi_wait_ready(const struct device *dev, k_timeout_t poll_delay,
				 uint32_t timeout_ms)
{
	uint8_t val;
	int ret;

	ret = flash_ospi_poll_ready_status(dev, poll_delay, &val, timeout_ms);
	if (ret != 0) {
		return ret;
	}

	if ((val & FLAG_STATUS_ERROR) != 0U) {
		LOG_ERR("Flash status error [0x%02x]", val);
		return -EIO;
	}

	return 0;
}

static int set_write_enable(const struct device *dev, int dfs)
{
	uint32_t cmd_buf;
	uint8_t val = 0;

	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	int ret;

	/*Prepare for Tx*/
	dev_data->trans_conf.frame_size = dfs;

	/*Prepare Interface for Initialize Flash*/
	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	k_event_clear(&dev_data->event_f, OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

	/*Select Slave*/
	ret = set_cs_pin(dev, SLAVE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	cmd_buf = CMD_WRITE_ENABLE;

	LOG_DBG("Enable Flash for Write ");

	ret = alif_hal_ospi_send(dev_data->ospi_handle, &cmd_buf, 1U);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = flash_ospi_wait_event(dev, sys_timepoint_calc(K_MSEC(OSPI_TRANSFER_TIMEOUT_MS)));
	if (ret != 0) {
		return ret;
	}

	/*De-Select*/
	ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	/* Read Flag status works after switched to Octal-DDR */
	if (dev_data->ISSI_Flags & FLASH_POWER) {
		LOG_DBG("read flash status reg");
		ret = read_status_reg(dev, CMD_READ_STATUS, &val,
				      sys_timepoint_calc(K_MSEC(OSPI_READY_TIMEOUT_MS)));
		if ((ret == 0) && ((val & OSPI_FLASH_CMD_READ_STATUS_ERR) == 0)) {
			return -EIO;
		}
	}
	return ret;
}

/*
 * Clear stale errors before enabling a new program or erase operation.
 */
static int flash_ospi_prepare_write(const struct device *dev)
{
	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	uint8_t val;
	int ret;

	dev_data->trans_conf.frame_size = OSPI_DFS_BITS_16;
	ret = flash_ospi_poll_ready_status(dev, K_USEC(OSPI_POLL_INTERVAL_US),
					&val, OSPI_READY_TIMEOUT_MS);
	if (ret != 0) {
		return ret;
	}

	/* Clear stale errors before checking for remaining error flags. */
	ret = flash_ospi_clear_flag_status(dev);
	if (ret != 0) {
		return ret;
	}

	ret = flash_ospi_poll_ready_status(dev, K_USEC(OSPI_POLL_INTERVAL_US),
						&val, OSPI_READY_TIMEOUT_MS);
	if (ret != 0) {
		return ret;
	}

	if ((val & FLAG_STATUS_ERROR) != 0U) {
		return -EIO;
	}

	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_0_BITS;
	dev_data->trans_conf.wait_cycles = 0;

	ret = set_write_enable(dev, OSPI_DFS_BITS_16);
	return ret;
}

#ifdef CONFIG_ALIF_OSPI_FLASH_XIP
/* Acquire exclusive access and enable memory-mapped XiP reads at runtime. */
static int flash_ospi_is25wx_xip_enable(const struct device *dev)
{
	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	uint8_t val;
	int ret;

	if ((dev_data->ISSI_Flags & FLASH_POWER) == 0U) {
		return -ENODEV;
	}

	ret = k_sem_take(&dev_data->sem,
			 dev_data->poll_mode ? K_NO_WAIT : K_MSEC(OSPI_LOCK_TIMEOUT_MS));
	if (ret != 0) {
		return ret;
	}

	/* A timed-out program or erase may still be in progress. */
	dev_data->trans_conf.frame_size = OSPI_DFS_BITS_16;
	ret = flash_ospi_poll_ready_status(dev, K_USEC(OSPI_POLL_INTERVAL_US),
					 &val, OSPI_READY_TIMEOUT_MS);
	if (ret != 0) {
		k_sem_give(&dev_data->sem);
		return ret;
	}

	ret = alif_hal_ospi_xip_enable(dev_data->ospi_handle);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		k_sem_give(&dev_data->sem);
	}

	return ret;
}

/*
 * Disable memory-mapped XiP access at runtime and release exclusive access.
 */
static int flash_ospi_is25wx_xip_disable(const struct device *dev)
{
	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	int ret;

	ret = alif_hal_ospi_xip_disable(dev_data->ospi_handle);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	k_sem_give(&dev_data->sem);
	return 0;
}
#endif /* CONFIG_ALIF_OSPI_FLASH_XIP */

#ifdef CONFIG_FLASH_EX_OP_ENABLED
static int flash_is25wx_ex_op(const struct device *dev, uint16_t code,
			      const uintptr_t in, void *out)
{
	ARG_UNUSED(in);
	ARG_UNUSED(out);

	switch (code) {
#ifdef CONFIG_ALIF_OSPI_FLASH_XIP
	case FLASH_ALIF_EX_OP_XIP_ENABLE:
		return flash_ospi_is25wx_xip_enable(dev);
	case FLASH_ALIF_EX_OP_XIP_DISABLE:
		return flash_ospi_is25wx_xip_disable(dev);
#endif
	default:
		return -ENOTSUP;
	}
}
#endif /* CONFIG_FLASH_EX_OP_ENABLED */

/*
 * Octal DDR alignment requirements (from ISSI IS25WX datasheet):
 *
 * "When accessing cell array (Read/Program), minimum transferred data
 * size is 2-bytes in DDR mode, so the LSB of starting address must be
 * always '0'."
 *
 * "Octal DDR operation requires bus transition in even number, therefore
 * for program operation, the following restriction apply:
 *  - If there is a need to program from odd starting address, keep the
 *    even input address and the input data shall start with 'FFh'.
 *  - If there is a need to program with odd ending address, simply
 *    provide an extra data with 'FFh' in the last falling edge of clock."
 *
 * Implementation (applies to both read and write paths):
 *  - Prefix handler: rounds start address down to even, pads leading
 *    byte(s) with 0xFF (erase value, no-op for flash programming).
 *  - Suffix handler: pads trailing odd byte with 0xFF to complete the
 *    2-byte transfer.
 */
static int flash_is25wx_ospi_read(const struct device *dev, off_t address, void *buffer,
				size_t length)
{
	uint32_t cmd[4], data_cnt, event;
	uint8_t *data_ptr;
	uint8_t val;
	int32_t ret;

	const struct alif_flash_ospi_config *dev_cfg = dev->config;
	const struct flash_parameters *f_param = &dev_cfg->flash_param;
	struct alif_flash_ospi_dev_data *dev_data = dev->data;

	/*Verify Address boundary*/
	if ((address > (f_param->num_of_sector * f_param->sector_size)) || (address < 0) ||
	    (buffer == NULL) ||
	    ((address + length) > (f_param->num_of_sector * f_param->sector_size))) {
		return -EINVAL;
	}

	/* Lock */
	ret = k_sem_take(&dev_data->sem, K_MSEC(OSPI_LOCK_TIMEOUT_MS));
	if (ret != 0) {
		return ret;
	}

	/* Wait for flash readiness before accessing the array. */
	dev_data->trans_conf.frame_size = OSPI_DFS_BITS_16;

	ret = flash_ospi_poll_ready_status(dev, K_USEC(OSPI_POLL_INTERVAL_US),
					 &val, OSPI_READY_TIMEOUT_MS);
	if (ret != 0) {
		goto out;
	}

	LOG_DBG("read address %u length to read %d", (uint32_t) address, length);

	data_ptr = (uint8_t *) buffer;

	/* Handle prefix bytes if start address is not block-aligned.
	 * Read one full block from the aligned-down address into a temp
	 * buffer, then copy only the bytes after the offset to the caller.
	 */
	size_t addr_offset = address & (f_param->write_block_size - 1);

	if (addr_offset != 0 && length > 0) {
		uint8_t temp_buf[4] = {0};
		size_t prefix = f_param->write_block_size - addr_offset;

		if (prefix > length) {
			prefix = length;
		}

		uint32_t aligned_addr = address & ~(f_param->write_block_size - 1);

		dev_data->trans_conf.wait_cycles = 16;
		dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
		dev_data->trans_conf.frame_size = dev_cfg->rw_dfs;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle,
						     &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		cmd[0] = CMD_READ_DATA;
		cmd[1] = aligned_addr;
		k_event_clear(&dev_data->event_f,
			      OSPI_EVENT_TRANSFER_COMPLETE |
			      OSPI_EVENT_DATA_LOST);

		ret = alif_hal_ospi_transfer(dev_data->ospi_handle,
					     cmd, temp_buf, 1);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			goto out;
		}

		event = k_event_wait(&dev_data->event_f,
				     OSPI_EVENT_TRANSFER_COMPLETE |
				     OSPI_EVENT_DATA_LOST,
				     false, K_FOREVER);
		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Read: Incomplete Event [%d]", event);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		memcpy(data_ptr, temp_buf + addr_offset, prefix);

		address += prefix;
		data_ptr += prefix;
		length -= prefix;
	}

	/* number of block count */
	size_t aligned_len = length & ~(f_param->write_block_size - 1);
	size_t remaining = length - aligned_len;

	dev_data->trans_conf.wait_cycles = 16;
	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
	dev_data->trans_conf.frame_size = dev_cfg->rw_dfs;

	/* Prepare Interface and update Configuration */
	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		goto out;
	}

	size_t blocks = aligned_len / f_param->write_block_size;

	while (blocks) {
		ret = set_cs_pin(dev, SLAVE_ACTIVATE);
		if (ret != 0) {
			break;
		}

		data_cnt = OSPI_MAX_RX_COUNT;
		if (data_cnt > blocks) {
			data_cnt = blocks;
		}

		/* Prepare command with address */
		cmd[0] = CMD_READ_DATA;
		cmd[1] = address;

		k_event_clear(&dev_data->event_f,
				  OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

		ret = alif_hal_ospi_transfer(dev_data->ospi_handle, cmd, data_ptr, data_cnt);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			break;
		}

		event = k_event_wait(&dev_data->event_f,
					 OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST, false,
					 K_FOREVER);

		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Read: Incomplete Event [%d]", event);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			break;
		}

		ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
		if (ret != 0) {
			break;
		}

		blocks -= data_cnt;

		/* Update address and data offset with configured block size*/
		address += (data_cnt * f_param->write_block_size);
		data_ptr += (data_cnt * f_param->write_block_size);
	}

	/* Handle remaining odd bytes if any:
	 * read one full block into a temp buffer,then copy only the needed bytes.
	 * write_block_size is 1, 2, or 4 so temp_buf[4] is always large enough.
	 */
	if (ret == 0 && remaining > 0) {
		uint8_t temp_buf[4] = {0};

		dev_data->trans_conf.wait_cycles = 16;
		dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
		dev_data->trans_conf.frame_size = dev_cfg->rw_dfs;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle,
						     &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		cmd[0] = CMD_READ_DATA;
		cmd[1] = address;
		k_event_clear(&dev_data->event_f,
			      OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

		ret = alif_hal_ospi_transfer(dev_data->ospi_handle, cmd, temp_buf, 1);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			goto out;
		}

		event = k_event_wait(&dev_data->event_f,
				     OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST,
				     false, K_FOREVER);
		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Read: Incomplete Event [%d]", event);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		memcpy(data_ptr, temp_buf, remaining);
	}

out:
	/* Timeout recovery already stopped the transfer. */
	if (ret != -ETIMEDOUT) {
		set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	}

	k_sem_give(&dev_data->sem);
	return ret;
}

static int flash_is25wx_ospi_write(const struct device *dev, off_t address, const void *buffer,
				 size_t length)
{
	const uint8_t *data_ptr;
	int32_t ret;
	uint32_t event, data_cnt, index, i, cnt, data_i = 0;

	const struct alif_flash_ospi_config *dev_cfg = dev->config;
	const struct flash_parameters *f_param = &dev_cfg->flash_param;
	struct alif_flash_ospi_dev_data *dev_data = dev->data;

	LOG_DBG("write address %u length to write %d", (uint32_t) address, length);

	/*Verify Address boundary*/
	if ((address > (f_param->num_of_sector * f_param->sector_size)) || (buffer == NULL) ||
	    (address < 0) ||
	    ((address + length) > (f_param->num_of_sector * f_param->sector_size))) {
		return -EINVAL;
	}

	ret = k_sem_take(&dev_data->sem, K_MSEC(OSPI_LOCK_TIMEOUT_MS));
	if (ret != 0) {
		return ret;
	}

	data_ptr = (uint8_t *) buffer;

	/* Handle prefix bytes if start address is not word-aligned.
	 * Write one full block at the aligned-down address, placing user
	 * data at the correct byte offset within the word.  Padding with
	 * erase_value (0xFF) is a no-op for flash programming.
	 */
	size_t addr_offset = address & (f_param->write_block_size - 1);

	if (addr_offset != 0 && length > 0) {
		uint8_t temp_buf[4];
		size_t prefix = f_param->write_block_size - addr_offset;

		if (prefix > length) {
			prefix = length;
		}

		memset(temp_buf, f_param->erase_value, sizeof(temp_buf));
		memcpy(temp_buf + addr_offset, data_ptr, prefix);

		uint32_t aligned_addr = address & ~(f_param->write_block_size - 1);

		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = 0;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle,
						     &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			goto out;
		}

		ret = flash_ospi_prepare_write(dev);
		if (ret != 0) {
			goto out;
		}

		dev_data->cmd_buf[0] = CMD_PAGE_PROGRAM;
		dev_data->cmd_buf[1] = aligned_addr;

		switch (dev_cfg->rw_dfs) {
		case OSPI_DFS_BITS_8:
			dev_data->cmd_buf[2] = temp_buf[0];
			break;
		case OSPI_DFS_BITS_16: {
			uint16_t v;

			memcpy(&v, temp_buf, sizeof(v));
			dev_data->cmd_buf[2] = v;
			break;
		}
		case OSPI_DFS_BITS_32: {
			uint32_t v;

			memcpy(&v, temp_buf, sizeof(v));
			dev_data->cmd_buf[2] = v;
			break;
		}
		}

		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
		dev_data->trans_conf.frame_size = dev_cfg->rw_dfs;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle,
						     &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		k_event_clear(&dev_data->event_f,
			      OSPI_EVENT_TRANSFER_COMPLETE |
			      OSPI_EVENT_DATA_LOST);

		ret = alif_hal_ospi_send(dev_data->ospi_handle,
					 dev_data->cmd_buf, 3);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			goto out;
		}

		event = k_event_wait(&dev_data->event_f,
				     OSPI_EVENT_TRANSFER_COMPLETE |
				     OSPI_EVENT_DATA_LOST,
				     false, K_FOREVER);
		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Write: Incomplete Event [%d]", event);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		/* Wait for flash to complete programming */
		ret = flash_ospi_wait_ready(dev, K_USEC(OSPI_POLL_INTERVAL_US),
					    OSPI_PROGRAM_TIMEOUT_MS);
		if (ret != 0) {
			goto out;
		}

		address += prefix;
		data_ptr += prefix;
		length -= prefix;
	}

	/* number of block count for the now-aligned middle portion */
	size_t aligned_len = length & ~(f_param->write_block_size - 1);
	size_t remaining = length - aligned_len;

	cnt = aligned_len / f_param->write_block_size;

	while (ret == 0 && cnt) {
		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = 0;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			break;
		}

		ret = flash_ospi_prepare_write(dev);
		if (ret != 0) {
			break;
		}

		data_cnt = (OSPI_MAX_TX_COUNT - ((address / f_param->write_block_size) %
							OSPI_MAX_TX_COUNT));
		if (data_cnt > cnt) {
			data_cnt = cnt;
		}

		/* Prepare command with address */
		dev_data->cmd_buf[0] = CMD_PAGE_PROGRAM;
		dev_data->cmd_buf[1] = address;

		index = 2;

		for (i = 0; i < data_cnt; i++) {
			switch (dev_cfg->rw_dfs) {
			case OSPI_DFS_BITS_8:
				dev_data->cmd_buf[index++] = data_ptr[data_i];
				break;
			case OSPI_DFS_BITS_16: {
				uint16_t v;

				memcpy(&v, data_ptr + (data_i * sizeof(uint16_t)), sizeof(v));
				dev_data->cmd_buf[index++] = v;
				break;
			}
			case OSPI_DFS_BITS_32: {
				uint32_t v;

				memcpy(&v, data_ptr + (data_i * sizeof(uint32_t)), sizeof(v));
				dev_data->cmd_buf[index++] = v;
				break;
			}
			}
			data_i++;
		}

		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
		dev_data->trans_conf.frame_size = dev_cfg->rw_dfs;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			break;
		}

		ret = set_cs_pin(dev, SLAVE_ACTIVATE);
		if (ret != 0) {
			break;
		}

		k_event_clear(&dev_data->event_f,
			      OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

		ret = alif_hal_ospi_send(dev_data->ospi_handle, dev_data->cmd_buf, data_cnt + 2);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			break;
		}

		event = k_event_wait(&dev_data->event_f,
				     OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST, false,
				     K_FOREVER);

		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Write: Incomplete Event [%d]", event);
			/* De-Select slave */
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			break;
		}

		/* Update address offset with configured block size */
		address += (data_cnt * f_param->write_block_size);
		cnt -= data_cnt;

		ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
		if (ret != 0) {
			break;
		}

		/* Read status until device ready */
		ret = flash_ospi_wait_ready(dev, K_USEC(OSPI_POLL_INTERVAL_US),
					    OSPI_PROGRAM_TIMEOUT_MS);

		if (ret != 0) {
			break;
		}
	}

	/* Handle remaining odd bytes: pad with erase_value and write one
	 * full block. Writing erase_value (0xFF) to flash is a no-op since
	 * flash programming can only turn bits 1->0.
	 */
	if (ret == 0 && remaining > 0) {
		uint8_t temp_buf[4];

		memset(temp_buf, f_param->erase_value, sizeof(temp_buf));
		memcpy(temp_buf, data_ptr + (aligned_len), remaining);

		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = 0;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle,
						     &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			goto out;
		}

		ret = flash_ospi_prepare_write(dev);
		if (ret != 0) {
			goto out;
		}

		dev_data->cmd_buf[0] = CMD_PAGE_PROGRAM;
		dev_data->cmd_buf[1] = address;

		/* Pack one word from temp_buf */
		switch (dev_cfg->rw_dfs) {
		case OSPI_DFS_BITS_8:
			dev_data->cmd_buf[2] = temp_buf[0];
			break;
		case OSPI_DFS_BITS_16: {
			uint16_t v;

			memcpy(&v, temp_buf, sizeof(v));
			dev_data->cmd_buf[2] = v;
			break;
		}
		case OSPI_DFS_BITS_32: {
			uint32_t v;

			memcpy(&v, temp_buf, sizeof(v));
			dev_data->cmd_buf[2] = v;
			break;
		}
		}

		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
		dev_data->trans_conf.frame_size = dev_cfg->rw_dfs;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle,
						     &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		k_event_clear(&dev_data->event_f,
			      OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

		/* cmd(1) + addr(1) + data(1) = 3 words */
		ret = alif_hal_ospi_send(dev_data->ospi_handle,
					 dev_data->cmd_buf, 3);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			goto out;
		}

		event = k_event_wait(&dev_data->event_f,
				     OSPI_EVENT_TRANSFER_COMPLETE |
				     OSPI_EVENT_DATA_LOST,
				     false, K_FOREVER);
		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Write: Incomplete Event [%d]", event);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			goto out;
		}

		ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
		if (ret != 0) {
			goto out;
		}

		/* Wait for flash to complete programming */
		ret = flash_ospi_wait_ready(dev, K_USEC(OSPI_POLL_INTERVAL_US),
					    OSPI_PROGRAM_TIMEOUT_MS);
		if (ret != 0) {
			goto out;
		}
	}

out:
	/* Timeout recovery already stopped the transfer. */
	if (ret != -ETIMEDOUT) {
		set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	}

	k_sem_give(&dev_data->sem);
	return ret;
}

static int erase_chip(const struct device *dev)
{
	int ret;
	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	uint32_t cmd[2];

	dev_data->trans_conf.wait_cycles = 0;
	dev_data->trans_conf.addr_len = 0;

	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_cs_pin(dev, SLAVE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	cmd[0] = CMD_BULK_ERASE;

	ret = alif_hal_ospi_send(dev_data->ospi_handle, cmd, 1);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	return 0;
}

static int erase_sector(const struct device *dev, uint32_t addr)
{
	int ret;
	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	uint32_t cmd[2];

	dev_data->trans_conf.wait_cycles = 0;
	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;

	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_cs_pin(dev, SLAVE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	cmd[0] = CMD_SECTOR_ERASE;
	cmd[1] = addr;

	ret = alif_hal_ospi_send(dev_data->ospi_handle, cmd, ARRAY_SIZE(cmd));
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	return 0;
}

static int flash_is25wx_ospi_erase(const struct device *dev, off_t addr, size_t len)
{
	int ret;
	uint32_t event;

	struct alif_flash_ospi_dev_data *dev_data = dev->data;
	const struct alif_flash_ospi_config *dev_config = dev->config;
	const struct flash_parameters *f_param = &dev_config->flash_param;

	/* address range should be within the flash size*/
	if ((addr < 0 || addr > (f_param->num_of_sector * f_param->sector_size)) ||
	    ((addr + len) > (f_param->num_of_sector * f_param->sector_size))) {
		return -EINVAL;
	}

	/* Length should be a multiple of sector size and valid */
	if ((len % f_param->sector_size) != 0 || len == 0) {
		return -EINVAL;
	}

	/* Address should be aligned */
	if (ADDR_IS_SEC_ALIGNED(addr, FLASH_SEC_SIZE_BIT)) {
		return -EINVAL;
	}

	ret = k_sem_take(&dev_data->sem, K_MSEC(OSPI_LOCK_TIMEOUT_MS));
	if (ret != 0) {
		return ret;
	}

	LOG_DBG("write address %u length for erase %d", (uint32_t) addr, len);

	while (len) {
		dev_data->trans_conf.wait_cycles = 0;
		dev_data->trans_conf.addr_len = 0;

		ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
		if (ret != 0) {
			ret = err_map_alif_hal_to_zephyr(ret);
			break;
		}

		ret = flash_ospi_prepare_write(dev);
		if (ret != 0) {
			break;
		}

		k_event_clear(&dev_data->event_f,
			      OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

		if (len == (dev_config->flash_param.sector_size *
				dev_config->flash_param.num_of_sector)) {
			ret = erase_chip(dev);
			if (ret != 0) {
				break;
			}
			len -= dev_config->flash_param.sector_size *
			       dev_config->flash_param.num_of_sector;
		} else {
			ret = erase_sector(dev, addr);
			if (ret != 0) {
				break;
			}
			len -= dev_config->flash_param.sector_size;
			addr += dev_config->flash_param.sector_size;
		}

		event = k_event_wait(&dev_data->event_f,
				     OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST, false,
				     K_FOREVER);

		if (!(event & OSPI_EVENT_TRANSFER_COMPLETE)) {
			LOG_ERR("F-Erase: Incomplete Event [%d]", event);
			set_cs_pin(dev, SLAVE_DE_ACTIVATE);
			ret = -EIO;
			break;
		}

		ret = flash_ospi_wait_ready(dev, K_USEC(OSPI_ERASE_POLL_INTERVAL_US),
					    OSPI_ERASE_TIMEOUT_MS);

		if (ret != 0) {
			break;
		}
	}

	/* Timeout recovery already stopped the transfer. */
	if (ret != -ETIMEDOUT) {
		set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	}

	k_sem_give(&dev_data->sem);

	return ret;
}

static int flash_is25wx_ospi_init(const struct device *dev)
{
	int ret, dfs;

	struct alif_flash_ospi_config *dev_cfg = (struct alif_flash_ospi_config *)dev->config;
	struct alif_flash_ospi_dev_data *dev_data = (struct alif_flash_ospi_dev_data *)dev->data;

	struct ospi_init init_config;

	memset(&init_config, 0, sizeof(struct ospi_init));

	init_config.core_clk = DT_PROP(OSPI_CTRL_NODE, clock_frequency);
	init_config.bus_speed = DT_PROP(OSPI_CTRL_NODE, bus_speed);
	init_config.tx_fifo_threshold = DT_PROP(OSPI_CTRL_NODE, tx_fifo_threshold);
	init_config.rx_fifo_threshold = 0;
	init_config.rx_sample_delay = 0;
	init_config.ddr_drive_edge = DT_PROP(OSPI_CTRL_NODE, ddr_drive_edge);
	init_config.cs_pin = DT_PROP(OSPI_CTRL_NODE, cs_pin);
	init_config.rx_ds_delay = DT_PROP(OSPI_CTRL_NODE, rx_ds_delay);
	init_config.baud2_delay = DT_PROP(OSPI_CTRL_NODE, baud2_delay);
	init_config.base_regs = dev_cfg->regs;
	init_config.aes_regs = dev_cfg->aes_regs;
	init_config.event_cb = hal_event_update;
	init_config.user_data = dev_data;

	init_config.xip_incr_cmd = ISSI_XIP_INCR_CMD;
	init_config.xip_wrap_cmd = ISSI_XIP_WRAP_CMD;
	init_config.xip_rxds_vl_en = DT_PROP(OSPI_CTRL_NODE, xip_rxds_vl_en);
	init_config.xip_wait_cycles = DT_PROP(OSPI_CTRL_NODE, xip_wait_cycles);
	init_config.xip_inst_len = XIP_CTRL_INST_LEN_8_BIT;
	init_config.xip_inst_ddr_en = 0;

	memset(&dev_data->trans_conf, 0, sizeof(struct ospi_trans_config));

	dev_data->trans_conf.frame_size = OSPI_DFS_BITS_8;
	dev_data->trans_conf.frame_format = OSPI_FRF_STANDRAD;
	dev_data->trans_conf.addr_len = 0;
	dev_data->trans_conf.wait_cycles = 0;
	dev_data->trans_conf.ddr_enable = OSPI_DDR_DISABLE;
	dev_data->trans_conf.inst_len = OSPI_INST_LENGTH_8_BITS;
	dev_data->trans_conf.trans_type = 0;
	dev_data->trans_conf.rx_ds_enable = 0;

	/* initialize semaphore */
	k_sem_init(&dev_data->sem, 1, 1);
	k_event_init(&dev_data->event_f);

	pinctrl_apply_state(dev_cfg->pcfg, PINCTRL_STATE_DEFAULT);

	/* IRQ Init */
	dev_cfg->irq_config(dev);

	ret = alif_hal_ospi_initialize(&dev_data->ospi_handle, &init_config);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}
	/* Initialize Configuration */
	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_write_enable(dev, OSPI_DFS_BITS_8);
	if (ret != 0) {
		return ret;
	}

	/* Prepare command and address for setting flash in octal mode */
	if (IS_ENABLED(CONFIG_FLASH_ADDRESS_IN_SINGLE_FIFO_LOCATION)) {
		dev_data->cmd_buf[0] = CMD_WRITE_VOL_CONFIG;
		dev_data->cmd_buf[1] = (uint8_t)(IO_MODE_ADDRESS >> 0);
		dev_data->cmd_buf[2] = OCTAL_DDR;
	} else {
		dev_data->cmd_buf[0] = CMD_WRITE_VOL_CONFIG;
		dev_data->cmd_buf[1] = (uint8_t)(IO_MODE_ADDRESS >> 16);
		dev_data->cmd_buf[2] = (uint8_t)(IO_MODE_ADDRESS >> 8);
		dev_data->cmd_buf[3] = (uint8_t)(IO_MODE_ADDRESS >> 0);
		dev_data->cmd_buf[4] = OCTAL_DDR;
	}
	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_24_BITS;

	/* Select Chip */
	ret = set_cs_pin(dev, SLAVE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	k_event_clear(&dev_data->event_f, OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

	ret = alif_hal_ospi_send(dev_data->ospi_handle,
			dev_data->cmd_buf, CONFIG_FLASH_PREPARE_CMD_LEN);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = flash_ospi_wait_event(dev, sys_timepoint_calc(K_MSEC(OSPI_TRANSFER_TIMEOUT_MS)));
	if (ret != 0) {
		return ret;
	}

	/* De-Select slave */
	ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	/* Set Default Wait Cycle */
	dev_data->cmd_buf[0] = CMD_WRITE_VOL_CONFIG;
	dev_data->cmd_buf[1] = WAIT_CYCLE_ADDRESS;
	dev_data->cmd_buf[2] = DEFAULT_WAIT_CYCLES;
	dev_data->cmd_buf[3] = DEFAULT_WAIT_CYCLES;

	/** Update DFS */
	dfs = get_dfs(dev_cfg->flash_param.write_block_size);
	if (dfs == 0) {
		return -EINVAL;
	}

	/** R-W FrameSize */
	dev_cfg->rw_dfs = dfs;

	dev_data->trans_conf.frame_size = OSPI_DFS_BITS_16;
	dev_data->trans_conf.frame_format = OSPI_FRF_OCTAL;
	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_0_BITS;
	dev_data->trans_conf.wait_cycles = 0;
	dev_data->trans_conf.ddr_enable = OSPI_DDR_ENABLE;

	/* Update configuration */
	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = set_write_enable(dev, OSPI_DFS_BITS_16);
	if (ret != 0) {
		return ret;
	}

	/* Re-configure */
	dev_data->trans_conf.addr_len = OSPI_ADDR_LENGTH_32_BITS;
	dev_data->trans_conf.ddr_enable = OSPI_DDR_ENABLE;

	/* Update Interface configuration */
	ret = alif_hal_ospi_prepare_transfer(dev_data->ospi_handle, &dev_data->trans_conf);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	/* Select Chip */
	ret = set_cs_pin(dev, SLAVE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	k_event_clear(&dev_data->event_f, OSPI_EVENT_TRANSFER_COMPLETE | OSPI_EVENT_DATA_LOST);

	/* Send Command */
	ret = alif_hal_ospi_send(dev_data->ospi_handle, dev_data->cmd_buf, 4);
	if (ret != 0) {
		ret = err_map_alif_hal_to_zephyr(ret);
		return ret;
	}

	ret = flash_ospi_wait_event(dev, sys_timepoint_calc(K_MSEC(OSPI_TRANSFER_TIMEOUT_MS)));
	if (ret != 0) {
		return ret;
	}

	/* De-Select slave */
	ret = set_cs_pin(dev, SLAVE_DE_ACTIVATE);
	if (ret != 0) {
		return ret;
	}

	dev_data->ISSI_Flags |= FLASH_POWER;

#ifdef CONFIG_ALIF_OSPI_FLASH_XIP_FORCE_ON_INIT
	/*
	 * Enable XiP at startup for applications that read ML models directly from flash.
	 * Remove this workaround once these applications enable XiP via flash_ex_op().
	 */
	ret = flash_ospi_is25wx_xip_enable(dev);
	if (ret != 0) {
		dev_data->ISSI_Flags &= ~FLASH_POWER;
	}
#endif

	return ret;
}


#if defined CONFIG_PM_DEVICE
static int flash_is25wx_ospi_suspend(const struct device *dev)
{
	int ret;
	const struct alif_flash_ospi_config *dev_cfg = dev->config;
	struct alif_flash_ospi_dev_data *dev_data = dev->data;

	if (IS_ENABLED(CONFIG_ALIF_OSPI_FLASH_XIP)) {
		ret = alif_hal_ospi_xip_disable(dev_data->ospi_handle);
		if (ret != 0) {
			return err_map_alif_hal_to_zephyr(ret);
		}
	}

	ret = alif_hal_ospi_deinit(dev_data->ospi_handle);
	if (ret != 0) {
		return err_map_alif_hal_to_zephyr(ret);
	}

	if (dev_cfg->pcfg != NULL) {
		ret = pinctrl_apply_state(dev_cfg->pcfg, PINCTRL_STATE_SLEEP);
		if (ret < 0 && ret != -ENOENT) {
			return ret;
		}
	}

	dev_data->ISSI_Flags &= ~FLASH_POWER;

	return 0;
}

static int flash_is25wx_ospi_resume(const struct device *dev)
{
	int ret;
	const struct alif_flash_ospi_config *dev_cfg = dev->config;
	struct alif_flash_ospi_dev_data *dev_data = dev->data;

	if (dev_cfg->pcfg != NULL) {
		ret = pinctrl_apply_state(dev_cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0 && ret != -ENOENT) {
			return ret;
		}
	}

	/*
	 * On STOP/S2RAM exit this resume handler runs from the system PM
	 * path with interrupts locked, so the OSPI ISR cannot run. Drive
	 * the re-init transfers by polling instead of waiting on the ISR.
	 */
	dev_data->poll_mode = true;
	ret = flash_is25wx_ospi_init(dev);
	dev_data->poll_mode = false;

	return ret;
}

/**
 * @brief OSPI flash PM device action handler
 *
 * Handles power management state transitions for the OSPI flash device.
 * Coordinates with power domain via PM framework.
 *
 * @param dev OSPI flash device struct
 * @param action PM device action
 *
 * @return 0 if successful, negative errno otherwise
 */
static int flash_is25wx_ospi_pm_action(const struct device *dev,
				       enum pm_device_action action)
{
	int ret = 0;

	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		ret = flash_is25wx_ospi_resume(dev);
		break;

	case PM_DEVICE_ACTION_SUSPEND:
		ret = flash_is25wx_ospi_suspend(dev);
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

#ifdef CONFIG_FLASH_PAGE_LAYOUT
void flash_alif_ospi_page_layout(const struct device *dev,
				const struct flash_pages_layout **layout,
				size_t *layout_size)
{
	struct alif_flash_ospi_config *dev_cfg = (struct alif_flash_ospi_config *) dev->config;

	*layout = &(dev_cfg->flash_layout);
	*layout_size = 1;
}
#endif


/* PINCTRL Definition Macro for Node */
PINCTRL_DT_DEFINE(OSPI_CTRL_NODE);

static const struct flash_parameters *flash_is25wx_ospi_get_parameters(const struct device *dev)
{
	struct alif_flash_ospi_config *dev_cfg = (struct alif_flash_ospi_config *)dev->config;

	return &(dev_cfg->flash_param);
}

static const struct flash_driver_api flash_alif_ospi_driver_api = {
	.read = flash_is25wx_ospi_read,
	.write = flash_is25wx_ospi_write,
	.erase = flash_is25wx_ospi_erase,
	.get_parameters = flash_is25wx_ospi_get_parameters,
#ifdef CONFIG_FLASH_PAGE_LAYOUT
	.page_layout = flash_alif_ospi_page_layout,
#endif
#ifdef CONFIG_FLASH_EX_OP_ENABLED
	.ex_op = flash_is25wx_ex_op,
#endif
};

struct alif_flash_ospi_config alif_flash_ospi_config = {
	.pcfg = PINCTRL_DT_DEV_CONFIG_GET(OSPI_CTRL_NODE),

	.flash_param.write_block_size = DT_PROP(OSPI_FLASH_NODE, write_block_size),
	.flash_param.erase_value = DT_PROP(OSPI_FLASH_NODE, erase_value),
	.flash_param.num_of_sector = DT_PROP(OSPI_FLASH_NODE, num_of_sector),
	.flash_param.sector_size = DT_PROP(OSPI_FLASH_NODE, sector_size),
	.flash_param.page_size = DT_PROP(OSPI_FLASH_NODE, page_size),

#ifdef CONFIG_FLASH_PAGE_LAYOUT
	.flash_layout.pages_size = DT_PROP(OSPI_FLASH_NODE, page_size),
	.flash_layout.pages_count = DT_PROP(OSPI_FLASH_NODE, num_of_sector) *
		DT_PROP(OSPI_FLASH_NODE, sector_size) / DT_PROP(OSPI_FLASH_NODE, page_size),
#endif

	.regs = (uint32_t *)DT_REG_ADDR(OSPI_CTRL_NODE),
	.aes_regs = (uint32_t *)DT_PROP_BY_IDX(OSPI_CTRL_NODE, OSPI_AES_REG_NODE_NAME, 0),

	.irq_config = flash_alif_ospi_irq_config_func,
};

static struct alif_flash_ospi_dev_data flash_ospi_data = {
	.ISSI_Flags = 0,
};

static void flash_is25wx_ospi_isr(const struct device *dev)
{
	struct alif_flash_ospi_dev_data *dev_data = (struct alif_flash_ospi_dev_data *)dev->data;

	const struct alif_flash_ospi_config *cfg = dev->config;
	struct ospi_regs *regs = (struct ospi_regs *)cfg->regs;
	k_spinlock_key_t key = k_spin_lock(&dev_data->irq_lock);

	/* A pending IRQ may arrive after a timeout masked the peripheral. */
	if (regs->OSPI_ISR != 0U) {
		alif_hal_ospi_irq_handler(dev_data->ospi_handle);
	}
	k_spin_unlock(&dev_data->irq_lock, key);
}

PM_DEVICE_DT_DEFINE(OSPI_FLASH_NODE, flash_is25wx_ospi_pm_action);

DEVICE_DT_DEFINE(OSPI_FLASH_NODE, &flash_is25wx_ospi_init,
		 PM_DEVICE_DT_GET(OSPI_FLASH_NODE), &flash_ospi_data,
		 &alif_flash_ospi_config, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,
		 &flash_alif_ospi_driver_api);

static void flash_alif_ospi_irq_config_func(const struct device *dev)
{
	IRQ_CONNECT(DT_IRQN(OSPI_CTRL_NODE), DT_IRQ(OSPI_CTRL_NODE, priority),
			flash_is25wx_ospi_isr, DEVICE_DT_GET(OSPI_FLASH_NODE), 0);
	irq_enable(DT_IRQN(OSPI_CTRL_NODE));
}
