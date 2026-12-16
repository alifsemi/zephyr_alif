/* dw_i2c.h - header for Design Ware I2C operations */

/*
 * Copyright (c) 2015 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZEPHYR_DRIVERS_I2C_I2C_DW_H_
#define ZEPHYR_DRIVERS_I2C_I2C_DW_H_

#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <stdbool.h>


#define DT_DRV_COMPAT snps_designware_i2c

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(pcie)
BUILD_ASSERT(IS_ENABLED(CONFIG_PCIE), "DW I2C in DT needs CONFIG_PCIE");
#include <zephyr/drivers/pcie/pcie.h>
#endif

#if defined(CONFIG_RESET)
#include <zephyr/drivers/reset.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define I2C_DW_MAGIC_KEY 0x44570140

typedef void (*i2c_isr_cb_t)(const struct device *port);

#define IC_ACTIVITY   (1 << 0)
#define IC_ENABLE_BIT (1 << 0)

/* dev->state values from IC_DATA_CMD Data transfer mode settings (bit 8) */
#define I2C_DW_STATE_READY (0)
#define I2C_DW_CMD_SEND    (1 << 0)
#define I2C_DW_CMD_RECV    (1 << 1)
#define I2C_DW_CMD_ERROR   (1 << 2)
#define I2C_DW_BUSY        (1 << 3)

#define DW_ENABLE_TX_INT_I2C_MASTER                                                                \
	(DW_INTR_STAT_TX_OVER | DW_INTR_STAT_TX_EMPTY | DW_INTR_STAT_TX_ABRT |                     \
	 DW_INTR_STAT_STOP_DET)
#define DW_ENABLE_RX_INT_I2C_MASTER                                                                \
	(DW_INTR_STAT_RX_UNDER | DW_INTR_STAT_RX_OVER | DW_INTR_STAT_RX_FULL |                     \
	 DW_INTR_STAT_STOP_DET)

#define DW_ENABLE_TX_INT_I2C_SLAVE                                                                 \
	(DW_INTR_STAT_RD_REQ | DW_INTR_STAT_TX_ABRT | DW_INTR_STAT_STOP_DET)
#define DW_ENABLE_RX_INT_I2C_SLAVE (DW_INTR_STAT_RX_FULL | DW_INTR_STAT_STOP_DET)

#define DW_DISABLE_ALL_I2C_INT 0x00000000

/* IC_CON Low count and high count default values */
/* TODO verify values for high speed */
#define I2C_STD_HCNT(clk_freq) ((clk_freq) * 4)
#define I2C_STD_LCNT(clk_freq) ((clk_freq) * 5)
#define I2C_FS_HCNT(clk_freq)  (((clk_freq) * 6) / 8)
#define I2C_FS_LCNT(clk_freq)  (((clk_freq) * 7) / 8)
#define I2C_FSP_HCNT(clk_freq) (((clk_freq) * 2) / 8)
#define I2C_FSP_LCNT(clk_freq) (((clk_freq) * 2) / 8)
#define I2C_HS_HCNT(clk_freq)  (((clk_freq) * 6) / 8)
#define I2C_HS_LCNT(clk_freq)  (((clk_freq) * 7) / 8)

#ifdef CONFIG_I2C_DW_IC_CLK_FREQ_OPTIMIZATION

/* Refer section 2.14.2 of DW spec on page 59
 * for SCL High and Low Count register
 * requirement when optimization is on
 */

#define I2C_MIN_SCL_LCNT         6
#define I2C_MIN_SCL_HCNT         5
#define I2C_SCL_HCNT_OFFSET      3

/* Min SCL High Time is 5 cycles. High Time = HCNT + spike_len + 3 */
#define I2C_ENSURE_MIN_SCL_HCNT(x, spk_len)    \
	((((x) + (spk_len) + I2C_SCL_HCNT_OFFSET) < I2C_MIN_SCL_HCNT) ? \
	(I2C_MIN_SCL_HCNT - ((spk_len) + I2C_SCL_HCNT_OFFSET)) : (x))

/* Min SCL Low Time is 6 cycles */
#define I2C_ENSURE_MIN_SCL_LCNT(x) (((x) < I2C_MIN_SCL_LCNT) ? I2C_MIN_SCL_LCNT : (x))

#else

/* Refer section 2.14.1 of DW spec on page 58
 * for SCL High and Low Count register
 * requirement when optimization is off
 */

#define I2C_MIN_SCL_LCNT(spk)	((spk) + 8)
#define I2C_MIN_SCL_HCNT(spk)	((spk) + 6)

/* Min SCL High Time is spike_len + 6 cycles */
#define I2C_ENSURE_MIN_SCL_HCNT(x, spk_len)	\
	(((x) < I2C_MIN_SCL_HCNT(spk_len)) ?    \
	I2C_MIN_SCL_HCNT(spk_len) : (x))

/* Min SCL Low Time is spike_len + 8 cycles */
#define I2C_ENSURE_MIN_SCL_LCNT(x, spk_len)	\
	(((x) < I2C_MIN_SCL_LCNT(spk_len)) ?    \
	I2C_MIN_SCL_LCNT(spk_len) : (x))

#endif

/*
 * DesignWare speed values don't directly translate from the Zephyr speed
 * selections in include/i2c.h so here we do a little translation
 */
#define I2C_DW_SPEED_STANDARD  0x1
#define I2C_DW_SPEED_FAST      0x2
#define I2C_DW_SPEED_FAST_PLUS 0x2
#define I2C_DW_SPEED_HIGH      0x3

/*
 * These values have been randomly selected.  It would be good to test different
 * watermark levels for performance capabilities
 */
#define I2C_DW_TX_WATERMARK 2
#define I2C_DW_RX_WATERMARK 7

struct i2c_dw_rom_config {
	DEVICE_MMIO_ROM;
	i2c_isr_cb_t config_func;
	uint32_t bitrate;
#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(clocks)
	/* clock controller dev instance */
	const struct device *clk_dev;
	/* Clock ID for I2C */
	clock_control_subsys_t clk_id;
#endif
	int16_t lcnt_offset;
	int16_t hcnt_offset;
	uint8_t fs_spk_len;
	uint8_t hs_spk_len;

	uint8_t	tx_tl;
	uint8_t	rx_tl;

	/* Set from the "bus-clear-support" DT property: whether this instance's
	 * controller was synthesized with the DW bus-clear/stuck-at-low
	 * recovery feature. Not all DesignWare I2C instances implement it.
	 */
	bool bus_clear_support;

#if defined(CONFIG_PINCTRL)
	const struct pinctrl_dev_config *pcfg;
	struct gpio_dt_spec scl_gpio;
	struct gpio_dt_spec sda_gpio;
#endif
#if defined(CONFIG_RESET)
	const struct reset_dt_spec reset;
#endif

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(pcie)
	struct pcie_dev *pcie;
#endif /* I2C_DW_PCIE_ENABLED */

#ifdef CONFIG_I2C_DW_LPSS_DMA
	const struct device *dma_dev;
#endif
};

#if defined(CONFIG_PM_DEVICE)
struct i2c_dw_pm_ctx {
	uint32_t con;
	uint32_t tar;
	uint32_t sar;
	uint32_t ss_scl_hcnt;
	uint32_t ss_scl_lcnt;
	uint32_t fs_scl_hcnt;
	uint32_t fs_scl_lcnt;
	uint32_t hs_scl_hcnt;
	uint32_t hs_scl_lcnt;
	uint32_t intr_mask;
	uint32_t fs_spklen;
	uint32_t hs_spklen;
};
#endif

struct i2c_dw_dev_config {
	DEVICE_MMIO_RAM;
	struct k_sem device_sync_sem;
	struct k_mutex bus_mutex;
	uint32_t app_config;

	uint8_t *xfr_buf;
	uint32_t xfr_len;
	uint32_t rx_pending;

	uint16_t hcnt;
	uint16_t lcnt;

	volatile uint8_t state; /* last direction of transfer */
	uint32_t request_bytes;
	uint8_t xfr_flags;
	bool support_hs_mode;
	bool read_in_progress;
	/* TX_ABRT_SOURCE captured at completion, before the controller's
	 * interrupt-clear registers reset it, so recover_bus() can still
	 * see the abort cause of the transfer that triggered recovery.
	 */
	uint32_t tx_abrt_source;
#ifdef CONFIG_I2C_DW_LPSS_DMA
	uintptr_t phy_addr;
	uintptr_t base_addr;
	/* For dma transfer */
	bool xfr_status;
#endif

#ifdef CONFIG_I2C_TARGET_BUFFER_MODE
	uint8_t    rx_buf[CONFIG_I2C_TAR_DATA_BUF_MAX_LEN];
	uint8_t    *tx_buf;
	uint32_t   tx_len;
	uint32_t   tx_pos;
	uint32_t   rx_pos;
#endif

	struct i2c_target_config *slave_cfg;

#if defined(CONFIG_PM_DEVICE)
	struct i2c_dw_pm_ctx pm_ctx;
#endif
};

#define Z_REG_READ(__sz)  sys_read##__sz
#define Z_REG_WRITE(__sz) sys_write##__sz
#define Z_REG_SET_BIT     sys_set_bit
#define Z_REG_CLEAR_BIT   sys_clear_bit
#define Z_REG_TEST_BIT    sys_test_bit

#define DEFINE_MM_REG_READ(__reg, __off, __sz)                                                     \
	static inline uint32_t read_##__reg(uint32_t addr)                                         \
	{                                                                                          \
		return Z_REG_READ(__sz)(addr + __off);                                             \
	}
#define DEFINE_MM_REG_WRITE(__reg, __off, __sz)                                                    \
	static inline void write_##__reg(uint32_t data, uint32_t addr)                             \
	{                                                                                          \
		Z_REG_WRITE(__sz)(data, addr + __off);                                             \
	}

#define DEFINE_SET_BIT_OP(__reg_bit, __reg_off, __bit)                                             \
	static inline void set_bit_##__reg_bit(uint32_t addr)                                      \
	{                                                                                          \
		Z_REG_SET_BIT(addr + __reg_off, __bit);                                            \
	}

#define DEFINE_CLEAR_BIT_OP(__reg_bit, __reg_off, __bit)                                           \
	static inline void clear_bit_##__reg_bit(uint32_t addr)                                    \
	{                                                                                          \
		Z_REG_CLEAR_BIT(addr + __reg_off, __bit);                                          \
	}

#define DEFINE_TEST_BIT_OP(__reg_bit, __reg_off, __bit)                                            \
	static inline int test_bit_##__reg_bit(uint32_t addr)                                      \
	{                                                                                          \
		return Z_REG_TEST_BIT(addr + __reg_off, __bit);                                    \
	}

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_I2C_I2C_DW_H_ */
