/*
 * SPDX-FileCopyrightText: Copyright Alif Semiconductor
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ovti_ov5675

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/video.h>
#include <zephyr/drivers/video-controls.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/pm/device.h>

#define LOG_LEVEL CONFIG_LOG_DEFAULT_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ov5675);

#define OV5675_CHIP_ID_VAL       0x5675

#define OV5675_REG_CHIPID_H      0x300b
#define OV5675_REG_CHIPID_L      0x300c

#define OV5675_REG_MODE_SELECT   0x0100
#define OV5675_MODE_STANDBY      0x00
#define OV5675_MODE_STREAMING    0x01

#define OV5675_REG_EXPO_H        0x3500
#define OV5675_REG_EXPO_M        0x3501
#define OV5675_REG_EXPO_L        0x3502

#define OV5675_REG_AEC_MANUAL    0x3503
#define OV5675_REG_GAIN_H        0x3508
#define OV5675_REG_GAIN_L        0x3509

#define OV5675_EXPO_MIN          0x20U
#define OV5675_EXPO_MAX          0x7FFFFU

#define OV5675_GAIN_MIN          0x80U
#define OV5675_GAIN_MAX          0x1FFFU

struct ov5675_config {
	const struct gpio_dt_spec reset_gpio;
	const struct gpio_dt_spec power_gpio;
	struct i2c_dt_spec i2c;
#ifdef CONFIG_PINCTRL
	const struct pinctrl_dev_config *pcfg;
#endif
};

struct ov5675_data {
	struct video_format fmt;
	bool is_streaming;
#ifdef CONFIG_PM_DEVICE
	bool needs_reinit;
#endif
};

struct ov5675_reg {
	uint16_t addr;
	uint8_t value;
};

/*
 * Registers that are identical across all four supported modes.
 * Written first; the per-mode array is written afterwards to
 * override only the registers that differ between resolutions.
 */
static const struct ov5675_reg ov5675_common_regs[] = {
	/* Software reset, standby */
	{0x0103, 0x01}, {0x0100, 0x00},
	/* PLL / clock */
	{0x0300, 0x04}, {0x0302, 0x8d}, {0x0303, 0x00}, {0x030d, 0x26},
	/* Analog control */
	{0x3002, 0x21}, {0x3107, 0x23},
	{0x3501, 0x20}, {0x3503, 0x0c}, {0x3508, 0x03}, {0x3509, 0x00},
	{0x3600, 0x66}, {0x3602, 0x30}, {0x3610, 0xa5}, {0x3612, 0x93},
	{0x3620, 0x80}, {0x3642, 0x0e}, {0x3661, 0x00},
	/* 0x3662 (binning) is mode-specific */
	{0x3664, 0xf3}, {0x3665, 0x9e}, {0x3667, 0xa5},
	{0x366e, 0x55}, {0x366f, 0x55},
	{0x3670, 0x11}, {0x3671, 0x11}, {0x3672, 0x11}, {0x3673, 0x11},
	/* Sensor timing (mode-specific: 0x3714, 0x37c2, 0x37d9) */
	{0x371a, 0x3e}, {0x3733, 0x10}, {0x3734, 0x00}, {0x373d, 0x24},
	{0x3764, 0x20}, {0x3765, 0x20}, {0x3766, 0x12},
	{0x37a1, 0x14}, {0x37a8, 0x1c}, {0x37ab, 0x0f},
	{0x37cb, 0x00}, {0x37cc, 0x00}, {0x37cd, 0x00}, {0x37ce, 0x00},
	{0x37d8, 0x02}, {0x37dc, 0x04},
	/* Crop/window: H_CROP_START, H_CROP_END, V_CROP_END common part */
	{0x3800, 0x00}, {0x3801, 0x00}, {0x3802, 0x00},
	{0x3804, 0x0a}, {0x3805, 0x3f}, {0x3806, 0x07},
	/* HTS=750 (common); VTS is mode-specific and set per-mode table */
	{0x380c, 0x02}, {0x380d, 0xee},
	/* Increment regs common to 2x-binned modes; overridden for 1080p/1x */
	{0x3815, 0x01}, {0x3817, 0x01}, {0x381e, 0x02},
	{0x3821, 0x01},
	{0x3832, 0x04},
	/* Strobe / FREX initial */
	{0x3c80, 0x01}, {0x3c82, 0x00}, {0x3c83, 0xc8},
	{0x3c8c, 0x0f}, {0x3c8d, 0xa0}, {0x3c90, 0x07},
	{0x3c91, 0x00}, {0x3c92, 0x00}, {0x3c93, 0x00},
	{0x3c94, 0xd0}, {0x3c95, 0x50}, {0x3c96, 0x35}, {0x3c97, 0x00},
	/* BLC common */
	{0x4001, 0xe0}, {0x4040, 0x00},
	{0x400f, 0x80}, {0x4013, 0x02}, {0x404c, 0x50}, {0x404e, 0x20},
	/* VFIFO */
	{0x4500, 0x06}, {0x4503, 0x00}, {0x450a, 0x04},
	/* MIPI */
	{0x4809, 0x04}, {0x480c, 0x12}, {0x4819, 0x70},
	{0x4825, 0x32}, {0x4826, 0x32}, {0x482a, 0x06},
	{0x4833, 0x08}, {0x4837, 0x0d},
	/* ISP */
	{0x5000, 0x77},
	/* LSC */
	{0x5b00, 0x01}, {0x5b01, 0x10}, {0x5b02, 0x01}, {0x5b03, 0xdb},
	{0x5b05, 0x6c}, {0x5e10, 0xfc},
	/* AEC/AGC fine-tuning (common values) */
	{0x3500, 0x00}, {0x3503, 0x08}, {0x3508, 0x04}, {0x3509, 0x00},
	{0x3832, 0x48},
	/* DPC */
	{0x5780, 0x3e}, {0x5781, 0x0f}, {0x5782, 0x44},
	{0x5783, 0x02}, {0x5784, 0x01}, {0x5785, 0x01}, {0x5786, 0x00},
	{0x5787, 0x04}, {0x5788, 0x02}, {0x5789, 0x0f}, {0x578a, 0xfd},
	{0x578b, 0xf5}, {0x578c, 0xf5}, {0x578d, 0x03}, {0x578e, 0x08},
	{0x578f, 0x0c}, {0x5790, 0x08}, {0x5791, 0x06}, {0x5792, 0x00},
	{0x5793, 0x52}, {0x5794, 0xa3},
	/* BLC redo, MIPI clock select final */
	{0x4003, 0x40}, {0x3107, 0x01},
	/* Strobe / FREX final */
	{0x3c80, 0x08}, {0x3c83, 0xb1}, {0x3c8c, 0x10}, {0x3c8d, 0x00},
	{0x3c90, 0x00}, {0x3c94, 0x00}, {0x3c95, 0x00}, {0x3c96, 0x00},
	/* Sensor timing final */
	{0x37cb, 0x09}, {0x37cc, 0x15}, {0x37cd, 0x1f}, {0x37ce, 0x1f},
};

/*
 * Mode-specific registers: only the values that differ from the common table.
 * These are written after ov5675_common_regs to override the relevant fields.
 */

/* 1296x972 — 2x2 binned, full FOV */
static const struct ov5675_reg ov5675_1296x972_mode_regs[] = {
	{0x3662, 0x08},         /* analog binning: 2x2 */
	{0x3714, 0x28},         /* sensor ctrl */
	{0x37c2, 0x14},         /* PCLK period, 2x2 */
	{0x37d9, 0x04},
	/* V_CROP_START */
	{0x3803, 0x00},
	/* V_CROP_END */
	{0x3807, 0xb7},
	/* Output size: 1296x972 */
	{0x3808, 0x05}, {0x3809, 0x10},
	{0x380a, 0x03}, {0x380b, 0xcc},
	/* VTS=2000 */
	{0x380e, 0x07}, {0x380f, 0xd0},
	/* Window offsets */
	{0x3811, 0x08}, {0x3813, 0x0d},
	/* H/V increment: 2x binning */
	{0x3814, 0x03}, {0x3815, 0x01},
	{0x3816, 0x03}, {0x3817, 0x01},
	/* TIMING_FORMAT1: binning on */
	{0x3820, 0x8b},
	/* BLC lines */
	{0x4008, 0x00}, {0x4009, 0x07}, {0x4041, 0x03},
	/* Exposure */
	{0x3501, 0x1f}, {0x3502, 0x20},
};

/* 1920x1080 — cropped, no binning */
static const struct ov5675_reg ov5675_1920x1080_mode_regs[] = {
	{0x3662, 0x10},         /* analog binning: none */
	{0x3714, 0x24},         /* sensor ctrl full-res */
	{0x37c2, 0x04},         /* PCLK period, no binning */
	{0x37d9, 0x08},
	/* V_CROP_START */
	{0x3803, 0x04},
	/* V_CROP_END */
	{0x3807, 0xb3},
	/* Output size: 1920x1080 */
	{0x3808, 0x07}, {0x3809, 0x80},
	{0x380a, 0x04}, {0x380b, 0x38},
	/* VTS=2020 */
	{0x380e, 0x07}, {0x380f, 0xe4},
	/* Window offsets */
	{0x3811, 0x10}, {0x3813, 0x0d},
	/* H/V increment: no binning */
	{0x3814, 0x01}, {0x3815, 0x01},
	{0x3816, 0x01}, {0x3817, 0x01},
	/* TIMING_FORMAT1: no binning */
	{0x3820, 0x88},
	/* BLC lines */
	{0x4008, 0x02}, {0x4009, 0x0d}, {0x4041, 0x07},
	/* Exposure */
	{0x3501, 0x3e}, {0x3502, 0x60},
};

/* 1280x720 — 2x2 binned, 16:9 crop */
static const struct ov5675_reg ov5675_1280x720_mode_regs[] = {
	{0x3662, 0x08},         /* analog binning: 2x2 */
	{0x3714, 0x28},         /* sensor ctrl: 2x2 binning */
	{0x37c2, 0x14},         /* PCLK period, 2x2 */
	{0x37d9, 0x04},
	/* V_CROP_START */
	{0x3803, 0x00},
	/* V_CROP_END */
	{0x3807, 0xb7},
	/* Output size: 1280x720 */
	{0x3808, 0x05}, {0x3809, 0x00},
	{0x380a, 0x02}, {0x380b, 0xd0},
	/* VTS=2000 */
	{0x380e, 0x07}, {0x380f, 0xd0},
	/* Window offsets */
	{0x3811, 0x08}, {0x3813, 0x0d},
	/* H/V increment: 2x binning */
	{0x3814, 0x03}, {0x3815, 0x01},
	{0x3816, 0x03}, {0x3817, 0x01},
	/* TIMING_FORMAT1: binning on */
	{0x3820, 0x8b},
	/* BLC lines */
	{0x4008, 0x00}, {0x4009, 0x07}, {0x4041, 0x03},
	/* Exposure */
	{0x3501, 0x2c}, {0x3502, 0x00},
};

/* 640x480 — 2x2 binned, centered crop, VGA */
static const struct ov5675_reg ov5675_640x480_mode_regs[] = {
	{0x3662, 0x08},         /* analog binning: 2x2 */
	{0x3714, 0x28},
	{0x37c2, 0x14},         /* PCLK period, 2x2 */
	{0x37d9, 0x04},
	/* H/V_CROP_START (656, 492) */
	{0x3800, 0x02}, {0x3801, 0x90},
	{0x3802, 0x01}, {0x3803, 0xec},
	/* H/V_CROP_END (1967, 1483) */
	{0x3804, 0x07}, {0x3805, 0xaf},
	{0x3806, 0x05}, {0x3807, 0xcb},
	/* Output size: 640x480 */
	{0x3808, 0x02}, {0x3809, 0x80},
	{0x380a, 0x01}, {0x380b, 0xe0},
	/* VTS=2000 */
	{0x380e, 0x07}, {0x380f, 0xd0},
	/* Window offsets */
	{0x3811, 0x08}, {0x3813, 0x0d},
	/* H/V increment: 2x binning */
	{0x3814, 0x03}, {0x3815, 0x01},
	{0x3816, 0x03}, {0x3817, 0x01},
	/* TIMING_FORMAT1: binning on (2x2) */
	{0x3820, 0x8b},
	/* BLC lines */
	{0x4008, 0x00}, {0x4009, 0x07}, {0x4041, 0x03},
	/* Exposure */
	{0x3501, 0x3e}, {0x3502, 0x60},
};

struct ov5675_mode {
	uint16_t width;
	uint16_t height;
	const struct ov5675_reg *mode_regs;
	size_t mode_regs_len;
};

static const struct ov5675_mode ov5675_modes[] = {
	{
		.width        = 1296,
		.height       = 972,
		.mode_regs     = ov5675_1296x972_mode_regs,
		.mode_regs_len = ARRAY_SIZE(ov5675_1296x972_mode_regs),
	},
	{
		.width        = 1920,
		.height       = 1080,
		.mode_regs     = ov5675_1920x1080_mode_regs,
		.mode_regs_len = ARRAY_SIZE(ov5675_1920x1080_mode_regs),
	},
	{
		.width        = 1280,
		.height       = 720,
		.mode_regs     = ov5675_1280x720_mode_regs,
		.mode_regs_len = ARRAY_SIZE(ov5675_1280x720_mode_regs),
	},
	{
		.width        = 640,
		.height       = 480,
		.mode_regs     = ov5675_640x480_mode_regs,
		.mode_regs_len = ARRAY_SIZE(ov5675_640x480_mode_regs),
	},
};

static int ov5675_write_reg(const struct i2c_dt_spec *spec, uint16_t addr, uint8_t value)
{
	int ret;
	struct i2c_msg msg;
	uint8_t buf[3];

	buf[0] = (addr >> 8) & 0xFF;
	buf[1] = addr & 0xFF;
	buf[2] = value;

	msg.len = 3U;
	msg.buf = buf;
	msg.flags = I2C_MSG_WRITE | I2C_MSG_STOP;
	ret = i2c_transfer_dt(spec, &msg, 1);

	return ret;
}

static int ov5675_read_reg(const struct device *dev, uint16_t addr, uint8_t *value)
{
	const struct ov5675_config *cfg = dev->config;
	uint8_t addr_buf[2];

	addr_buf[0] = addr >> 8;
	addr_buf[1] = addr & 0xFF;

	return i2c_write_read_dt(&cfg->i2c, addr_buf, sizeof(addr_buf), value, 1);
}

static int ov5675_write_all(const struct device *dev, const struct ov5675_reg *regs, size_t num)
{
	const struct ov5675_config *cfg = dev->config;

	for (size_t i = 0; i < num; i++) {
		int err = ov5675_write_reg(&cfg->i2c, regs[i].addr, regs[i].value);

		if (err) {
			LOG_ERR("Failed to write reg 0x%04x: %d", regs[i].addr, err);
			return err;
		}
	}

	return 0;
}

static int ov5675_hard_reset(const struct device *dev)
{
	const struct ov5675_config *cfg = dev->config;
	int ret;

	if (cfg->reset_gpio.port) {
		ret = gpio_pin_configure_dt(&cfg->reset_gpio, GPIO_OUTPUT_ACTIVE);
		if (ret < 0) {
			LOG_ERR("Could not configure reset GPIO: %d", ret);
			return ret;
		}
		gpio_pin_set_dt(&cfg->reset_gpio, 0);
		k_msleep(2);
	}

	if (cfg->power_gpio.port) {
		ret = gpio_pin_configure_dt(&cfg->power_gpio, GPIO_OUTPUT_ACTIVE);
		if (ret < 0) {
			LOG_ERR("Could not configure power GPIO: %d", ret);
			return ret;
		}
		gpio_pin_set_dt(&cfg->power_gpio, 1);
		k_msleep(1);
	}

	if (cfg->reset_gpio.port) {
		gpio_pin_set_dt(&cfg->reset_gpio, 1);
	}

	k_msleep(20);

	return 0;
}

static const struct ov5675_mode *ov5675_find_mode(const struct video_format *fmt)
{
	for (size_t i = 0; i < ARRAY_SIZE(ov5675_modes); i++) {
		if (ov5675_modes[i].width == fmt->width &&
		    ov5675_modes[i].height == fmt->height) {
			return &ov5675_modes[i];
		}
	}

	return NULL;
}

static int ov5675_program_fmt(const struct device *dev, const struct video_format *fmt)
{
	const struct ov5675_mode *mode = ov5675_find_mode(fmt);
	int ret;

	if (!mode) {
		LOG_ERR("Unsupported resolution %ux%u", fmt->width, fmt->height);
		return -ENOTSUP;
	}

	ret = ov5675_write_all(dev, ov5675_common_regs, ARRAY_SIZE(ov5675_common_regs));
	if (ret) {
		LOG_ERR("Failed to write common config: %d", ret);
		return ret;
	}

	ret = ov5675_write_all(dev, mode->mode_regs, mode->mode_regs_len);
	if (ret) {
		LOG_ERR("Failed to write mode config: %d", ret);
		return ret;
	}

	return 0;
}

#ifdef CONFIG_PM_DEVICE
static int ov5675_reinit_after_pm(const struct device *dev);
#endif

static int ov5675_init(const struct device *dev)
{
	const struct ov5675_config *cfg = dev->config;
	struct ov5675_data *data = dev->data;
	uint8_t val_h, val_l;
	uint16_t chip_id;
	int ret;

#ifdef CONFIG_PINCTRL
	if (cfg->pcfg) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0 && ret != -ENOENT) {
			LOG_ERR("Failed to apply default pinctrl state: %d", ret);
			return ret;
		}
	}
#endif

	if (!device_is_ready(cfg->i2c.bus)) {
		LOG_ERR("I2C bus not ready");
		return -ENODEV;
	}

	ret = ov5675_hard_reset(dev);
	if (ret) {
		LOG_ERR("Failed to hard-reset sensor: %d", ret);
		return ret;
	}

	ret = ov5675_read_reg(dev, OV5675_REG_CHIPID_H, &val_h);
	if (ret) {
		LOG_ERR("Failed to read chip ID high byte: %d", ret);
		return -ENODEV;
	}

	ret = ov5675_read_reg(dev, OV5675_REG_CHIPID_L, &val_l);
	if (ret) {
		LOG_ERR("Failed to read chip ID low byte: %d", ret);
		return -ENODEV;
	}

	chip_id = ((uint16_t)val_h << 8) | val_l;
	if (chip_id != OV5675_CHIP_ID_VAL) {
		LOG_ERR("Wrong chip ID: 0x%04x (expected 0x%04x)", chip_id, OV5675_CHIP_ID_VAL);
		return -ENODEV;
	}

	ret = ov5675_write_reg(&cfg->i2c, OV5675_REG_MODE_SELECT, OV5675_MODE_STANDBY);
	if (ret) {
		LOG_ERR("Failed to set standby mode: %d", ret);
		return ret;
	}

	data->is_streaming = false;

	return 0;
}

static int ov5675_set_fmt(const struct device *dev, enum video_endpoint_id ep,
			  struct video_format *fmt)
{
	ARG_UNUSED(ep);

	struct ov5675_data *data = dev->data;
	int ret;

#ifdef CONFIG_PM_DEVICE
	ret = ov5675_reinit_after_pm(dev);
	if (ret) {
		return ret;
	}
#endif

	if (fmt->pixelformat != VIDEO_PIX_FMT_Y10P) {
		LOG_ERR("Unsupported pixel format");
		return -ENOTSUP;
	}

	if (!memcmp(&data->fmt, fmt, sizeof(data->fmt))) {
		return 0;
	}

	ret = ov5675_program_fmt(dev, fmt);
	if (ret) {
		return ret;
	}

	data->fmt = *fmt;
	data->is_streaming = false;

	return 0;
}

static int ov5675_get_fmt(const struct device *dev, enum video_endpoint_id ep,
			  struct video_format *fmt)
{
	ARG_UNUSED(ep);

	struct ov5675_data *data = dev->data;

	*fmt = data->fmt;

	return 0;
}

static const struct video_format_cap ov5675_fmts[] = {
	{
		.pixelformat = VIDEO_PIX_FMT_Y10P,
		.width_min = 1296, .width_max = 1296,
		.height_min = 972, .height_max = 972,
		.width_step = 0,   .height_step = 0,
	},
	{
		.pixelformat = VIDEO_PIX_FMT_Y10P,
		.width_min = 1920, .width_max = 1920,
		.height_min = 1080, .height_max = 1080,
		.width_step = 0,   .height_step = 0,
	},
	{
		.pixelformat = VIDEO_PIX_FMT_Y10P,
		.width_min = 1280, .width_max = 1280,
		.height_min = 720, .height_max = 720,
		.width_step = 0,   .height_step = 0,
	},
	{
		.pixelformat = VIDEO_PIX_FMT_Y10P,
		.width_min = 640, .width_max = 640,
		.height_min = 480, .height_max = 480,
		.width_step = 0,   .height_step = 0,
	},
	{0},
};

static int ov5675_get_caps(const struct device *dev, enum video_endpoint_id ep,
			   struct video_caps *caps)
{
	caps->format_caps = ov5675_fmts;
	return 0;
}

static int ov5675_set_stream(const struct device *dev, bool enable)
{
	struct ov5675_data *data = dev->data;
	const struct ov5675_config *cfg = dev->config;

	uint8_t val;
	int ret;

#ifdef CONFIG_PM_DEVICE
	if (enable) {
		ret = ov5675_reinit_after_pm(dev);
		if (ret) {
			return ret;
		}
	}
#endif

	if (enable && data->is_streaming) {
		return 0;
	}

	if (!enable && !data->is_streaming) {
		return 0;
	}

	val = enable ? OV5675_MODE_STREAMING : OV5675_MODE_STANDBY;

	ret = ov5675_write_reg(&cfg->i2c, OV5675_REG_MODE_SELECT, val);
	if (ret) {
		LOG_ERR("Failed to %s streaming: %d", enable ? "start" : "stop", ret);
		return ret;
	}

	data->is_streaming = enable;

	return 0;
}

static int ov5675_set_exposure(const struct device *dev, uint32_t val)
{
	/* Exposure register stores value in 1/16 row units. expo = val << 4*/
	uint64_t expo64 = (uint64_t)val << 4;
	uint32_t expo = (uint32_t)CLAMP(expo64, (uint64_t)OV5675_EXPO_MIN,
			(uint64_t)OV5675_EXPO_MAX);
	const struct ov5675_config *cfg = dev->config;
	int ret;

	ret = ov5675_write_reg(&cfg->i2c, OV5675_REG_EXPO_H, (expo >> 16) & 0x07);
	if (ret) {
		return ret;
	}

	ret = ov5675_write_reg(&cfg->i2c, OV5675_REG_EXPO_M, (expo >> 8) & 0xFF);
	if (ret) {
		return ret;
	}

	return ov5675_write_reg(&cfg->i2c, OV5675_REG_EXPO_L, expo & 0xFF);
}

static int ov5675_set_gain(const struct device *dev, uint32_t val)
{
	/* val is in Q22.10 format (unity = 1024, from ISP wrapper).
	 * OV5675 gain register uses 7 fractional bits (unity = 128).
	 * Scale: reg_gain = val / 8  (1024 / 128 = 8)
	 */
	uint32_t g = CLAMP(val / 8U, OV5675_GAIN_MIN, OV5675_GAIN_MAX);
	const struct ov5675_config *cfg = dev->config;
	int ret;

	ret = ov5675_write_reg(&cfg->i2c, OV5675_REG_GAIN_H, (g >> 8) & 0x1F);
	if (ret) {
		return ret;
	}

	return ov5675_write_reg(&cfg->i2c, OV5675_REG_GAIN_L, g & 0xFF);
}

static int ov5675_set_ctrl(const struct device *dev, unsigned int cid, void *value)
{
	uint32_t val;
#ifdef CONFIG_PM_DEVICE
	int ret;

	ret = ov5675_reinit_after_pm(dev);
	if (ret) {
		return ret;
	}
#endif

	val = (uint32_t)POINTER_TO_UINT(value);

	switch (cid) {
	case VIDEO_CID_EXPOSURE:
		return ov5675_set_exposure(dev, val);
	case VIDEO_CID_GAIN:
		return ov5675_set_gain(dev, val);
	default:
		return -ENOTSUP;
	}
}

static DEVICE_API(video, ov5675_driver_api) = {
	.set_format = ov5675_set_fmt,
	.get_format = ov5675_get_fmt,
	.get_caps   = ov5675_get_caps,
	.set_stream = ov5675_set_stream,
	.set_ctrl   = ov5675_set_ctrl,
};

#if defined(CONFIG_PM_DEVICE)

/** OV5675 Camera: Suspend */
static int ov5675_suspend(const struct device *dev)
{
	const struct ov5675_config *cfg = dev->config;
	struct ov5675_data *data = dev->data;
	int ret;

	/* Stop streaming if active */
	if (data->is_streaming) {
		ret = ov5675_set_stream(dev, false);
		if (ret) {
			LOG_ERR("Failed to stop stream during suspend: %d", ret);
			return ret;
		}
	}

	/* Put camera in low power mode via reset GPIO */
	if (cfg->reset_gpio.port) {
		gpio_pin_set_dt(&cfg->reset_gpio, 0);
	}

	/* Power down camera if power GPIO available */
	if (cfg->power_gpio.port) {
		gpio_pin_set_dt(&cfg->power_gpio, 0);
	}

#ifdef CONFIG_PINCTRL
	/* Apply sleep pin configuration if available */
	if (cfg->pcfg) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_SLEEP);
		if (ret < 0 && ret != -ENOENT) {
			LOG_ERR("Failed to apply sleep pinctrl state: %d", ret);
			return ret;
		}
	}
#endif

	LOG_DBG("PM: Suspended %s", dev->name);

	return 0;
}

/*
 * Sleep-free resume: restore pinmux only and mark the sensor for
 * re-init. Reset, I2C and stabilization delays run later on an
 * application thread via set_stream/set_fmt/set_ctrl.
 */
static int ov5675_resume(const struct device *dev)
{
	struct ov5675_data *data = dev->data;
#ifdef CONFIG_PINCTRL
	const struct ov5675_config *cfg = dev->config;
	int ret;

	if (cfg->pcfg) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0 && ret != -ENOENT) {
			LOG_ERR("Failed to apply default pinctrl state: %d", ret);
			return ret;
		}
	}
#endif

	data->is_streaming = false;
	data->needs_reinit = true;

	LOG_DBG("PM: Resumed %s", dev->name);

	return 0;
}

static int ov5675_reinit_after_pm(const struct device *dev)
{
	const struct ov5675_config *cfg = dev->config;
	struct ov5675_data *data = dev->data;
	int ret;

	if (!data->needs_reinit) {
		return 0;
	}

	ret = ov5675_hard_reset(dev);
	if (ret) {
		LOG_ERR("Failed to hard-reset sensor on resume: %d", ret);
		return ret;
	}

	ret = ov5675_write_reg(&cfg->i2c, OV5675_REG_MODE_SELECT, OV5675_MODE_STANDBY);
	if (ret) {
		LOG_ERR("Failed to set standby mode on resume: %d", ret);
		return ret;
	}

	if (data->fmt.pixelformat != 0) {
		ret = ov5675_program_fmt(dev, &data->fmt);
		if (ret) {
			return ret;
		}
	}

	data->is_streaming = false;
	data->needs_reinit = false;

	return 0;
}

static int ov5675_pm_action(const struct device *dev, enum pm_device_action action)
{
	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		return ov5675_resume(dev);

	case PM_DEVICE_ACTION_SUSPEND:
		return ov5675_suspend(dev);

	case PM_DEVICE_ACTION_TURN_OFF:
	case PM_DEVICE_ACTION_TURN_ON:
		return 0;

	default:
		return -ENOTSUP;
	}
}
#endif /* CONFIG_PM_DEVICE */

#define OV5675_PINCTRL_DEFINE(i) \
	IF_ENABLED(CONFIG_PINCTRL, \
		(COND_CODE_1(DT_INST_PINCTRL_HAS_IDX(i, 0), \
			     (PINCTRL_DT_INST_DEFINE(i);), ())))

#define OV5675_PINCTRL_CONFIG(i) \
	IF_ENABLED(CONFIG_PINCTRL, \
		(COND_CODE_1(DT_INST_PINCTRL_HAS_IDX(i, 0), \
			     (.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(i),), ())))

#define OV5675_DEVICE_DEFINE(i)                                                    \
	OV5675_PINCTRL_DEFINE(i)                                                   \
	static const struct ov5675_config ov5675_cfg_##i = {                       \
		.i2c        = I2C_DT_SPEC_INST_GET(i),                            \
		.reset_gpio = GPIO_DT_SPEC_INST_GET_OR(i, reset_gpios, {}),       \
		.power_gpio = GPIO_DT_SPEC_INST_GET_OR(i, power_gpios, {}),       \
		OV5675_PINCTRL_CONFIG(i)					  \
	};                                                                         \
                                                                                   \
	static struct ov5675_data ov5675_data_##i;                                 \
                                                                                   \
	PM_DEVICE_DT_INST_DEFINE(i, ov5675_pm_action);				   \
                                                                                   \
	DEVICE_DT_INST_DEFINE(i, &ov5675_init, PM_DEVICE_DT_INST_GET(i),	   \
			&ov5675_data_##i, &ov5675_cfg_##i, POST_KERNEL,		   \
			CONFIG_VIDEO_INIT_PRIORITY, &ov5675_driver_api);

DT_INST_FOREACH_STATUS_OKAY(OV5675_DEVICE_DEFINE)
