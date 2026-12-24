// SPDX-License-Identifier: GPL-2.0-only
/*
 * SK Hynix Hi1336 13 MP image sensor driver
 *
 * Structure from the s5kjn1 driver (Copyright (c) 2025 Linaro Ltd) by way of
 * royka1/diting-ubuntu's s5k4h7. Control registers as in Aaron Bockelie's
 * Hi1337 driver (aaronsb/sm-x800-linux) and Motorola's GPL MediaTek drivers.
 * Register tables: hi1336_tables.h, from Motorola's GPL kernel sources.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

struct hi1336_reg {
	u16 addr;
	u16 val;
};

#include "hi1336_tables.h"

#define HI1336_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define HI1336_DATA_LANES		4
#define HI1336_NATIVE_WIDTH		4208
#define HI1336_NATIVE_HEIGHT		3120

#define HI1336_REG_CHIP_ID		CCI_REG16(0x0716)
#define HI1336_CHIP_ID			0x1336

#define HI1336_REG_MODE_SELECT		CCI_REG16(0x0b00)
#define HI1336_MODE_STANDBY		0x0000
#define HI1336_MODE_STREAMING		0x0100

#define HI1336_REG_ORIENTATION		CCI_REG16(0x0202)
#define HI1336_HFLIP			BIT(0)	/* 0x0100 in the register */
#define HI1336_VFLIP			BIT(1)	/* 0x0200 in the register */
/* Every table was tuned with the mirror bit set; report that as "not flipped" */
#define HI1336_ORIENTATION_DEFAULT	HI1336_HFLIP

#define HI1336_REG_VTS			CCI_REG16(0x020e)
#define HI1336_VTS_MAX			0x7fff

#define HI1336_REG_EXPOSURE		CCI_REG16(0x020a)
#define HI1336_EXPOSURE_MIN		7
#define HI1336_EXPOSURE_MARGIN		7

/* Analogue gain = 1 + code / 16, 1x to 16x */
#define HI1336_REG_AGAIN		CCI_REG8(0x0213)
#define HI1336_AGAIN_MAX		240
#define HI1336_AGAIN_DEFAULT		16

#define HI1336_REG_ISP_EN		CCI_REG16(0x0b04)
#define HI1336_ISP_EN_TEST_PATTERN	0x0141
#define HI1336_REG_TEST_PATTERN		CCI_REG16(0x0c0a)
#define HI1336_TEST_PATTERN_BARS	0x0200

#define to_hi1336(_sd)			container_of(_sd, struct hi1336, sd)

/*
 * Bring-up aid: added to the index of the reported Bayer order, in case the
 * order on this module differs (bit 0 swaps columns, bit 1 swaps rows).
 */
static unsigned int cfa_phase;
module_param(cfa_phase, uint, 0444);
MODULE_PARM_DESC(cfa_phase, "Bayer order correction: bit 0 columns, bit 1 rows (default 0)");

enum {
	HI1336_LINK_357MHZ,
	HI1336_LINK_714MHZ,
};

static const s64 hi1336_link_freq_menu[] = {
	[HI1336_LINK_357MHZ] = 357000000,
	[HI1336_LINK_714MHZ] = 714000000,
};

/* Indexed by the orientation bits in the register: vflip << 1 | hflip */
static const u32 hi1336_mbus_formats[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10,	/* none: GBRG with the columns swapped */
	MEDIA_BUS_FMT_SGBRG10_1X10,	/* mirror, as every table is tuned */
	MEDIA_BUS_FMT_SGRBG10_1X10,	/* flip */
	MEDIA_BUS_FMT_SRGGB10_1X10,	/* mirror and flip */
};

struct hi1336_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;		/* On the native pixel array */
	/*
	 * The line time is 10.007 us in every mode (6004 cycles of the 600 MHz
	 * array clock). hts expresses it in pixels of this mode's link rate, so
	 * that pixel rate, hblank and vblank give the true frame time.
	 */
	u32 hts;
	u32 vts_def;			/* 30 fps */
	u32 vts_min;
	unsigned int link;
	const struct hi1336_reg *regs;
	unsigned int num_regs;
};

static const struct hi1336_mode hi1336_modes[] = {
	{
		.width = 2104,
		.height = 1560,
		.crop = { 0, 0, 4208, 3120 },
		.hts = 2858,
		.vts_def = 3330,
		.vts_min = 3330,
		.link = HI1336_LINK_357MHZ,
		.regs = hi1336_2104x1560_regs,
		.num_regs = ARRAY_SIZE(hi1336_2104x1560_regs),
	}, {
		.width = 1920,
		.height = 1080,
		.crop = { 184, 480, 3840, 2160 },
		.hts = 2858,
		.vts_def = 3330,	/* 30 fps; the table alone runs at 60 */
		.vts_min = 1665,
		.link = HI1336_LINK_357MHZ,
		.regs = hi1336_1920x1080_regs,
		.num_regs = ARRAY_SIZE(hi1336_1920x1080_regs),
	}, {
		.width = 4208,
		.height = 3120,
		.crop = { 0, 0, 4208, 3120 },
		.hts = 5716,
		.vts_def = 3330,
		.vts_min = 3330,
		.link = HI1336_LINK_714MHZ,
		.regs = hi1336_4208x3120_regs,
		.num_regs = ARRAY_SIZE(hi1336_4208x3120_regs),
	},
};

static const char * const hi1336_test_pattern_menu[] = {
	"Disabled",
	"Colour bars",
};

/* Stock order: I/O, analogue, core */
static const char * const hi1336_supply_names[] = { "vddio", "vdda", "vddd" };

struct hi1336 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(hi1336_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	const struct hi1336_mode *mode;
};

static u64 hi1336_pixel_rate(const struct hi1336_mode *mode)
{
	/* Two bits per cycle and lane, ten bits per pixel */
	return div_u64(hi1336_link_freq_menu[mode->link] * 2 * HI1336_DATA_LANES, 10);
}

static unsigned int hi1336_orientation(struct hi1336 *hi1336)
{
	return HI1336_ORIENTATION_DEFAULT ^
	       ((hi1336->vflip->val ? HI1336_VFLIP : 0) |
		(hi1336->hflip->val ? HI1336_HFLIP : 0));
}

static u32 hi1336_format_code(struct hi1336 *hi1336)
{
	return hi1336_mbus_formats[(hi1336_orientation(hi1336) ^ cfa_phase) & 3];
}

static int hi1336_write_regs(struct hi1336 *hi1336,
			     const struct hi1336_reg *regs, unsigned int num)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < num && !ret; i++)
		cci_write(hi1336->regmap, CCI_REG16(regs[i].addr), regs[i].val, &ret);

	return ret;
}

static int hi1336_set_test_pattern(struct hi1336 *hi1336, s32 pattern)
{
	u16 isp_en = HI1336_ISP_EN_TEST_PATTERN;
	unsigned int i;
	int ret = 0;

	/* Without a pattern restore what the mode table programs */
	for (i = 0; !pattern && i < hi1336->mode->num_regs; i++)
		if (CCI_REG16(hi1336->mode->regs[i].addr) == HI1336_REG_ISP_EN)
			isp_en = hi1336->mode->regs[i].val;

	cci_write(hi1336->regmap, HI1336_REG_ISP_EN, isp_en, &ret);
	cci_write(hi1336->regmap, HI1336_REG_TEST_PATTERN,
		  pattern ? HI1336_TEST_PATTERN_BARS : 0, &ret);

	return ret;
}

static int hi1336_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hi1336 *hi1336 = container_of(ctrl->handler, struct hi1336,
					     ctrl_handler);
	const struct hi1336_mode *mode = hi1336->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - HI1336_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(hi1336->exposure,
					 hi1336->exposure->minimum, exposure_max,
					 hi1336->exposure->step,
					 min_t(s64, hi1336->exposure->default_value,
					       exposure_max));
	}

	/* Controls are applied when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(hi1336->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(hi1336->regmap, HI1336_REG_AGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(hi1336->regmap, HI1336_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(hi1336->regmap, HI1336_REG_VTS,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_VFLIP:
	case V4L2_CID_HFLIP:
		ret = cci_write(hi1336->regmap, HI1336_REG_ORIENTATION,
				hi1336_orientation(hi1336) << 8, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = hi1336_set_test_pattern(hi1336, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(hi1336->dev);

	return ret;
}

static const struct v4l2_ctrl_ops hi1336_ctrl_ops = {
	.s_ctrl = hi1336_set_ctrl,
};

static int hi1336_init_controls(struct hi1336 *hi1336)
{
	struct v4l2_ctrl_handler *hdl = &hi1336->ctrl_handler;
	const struct hi1336_mode *mode = hi1336->mode;
	struct v4l2_fwnode_device_properties props;
	s64 vblank = mode->vts_def - mode->height;
	s64 hblank = mode->hts - mode->width;
	s64 exposure_max = mode->vts_def - HI1336_EXPOSURE_MARGIN;
	int ret;

	v4l2_ctrl_handler_init(hdl, 11);

	hi1336->link_freq = v4l2_ctrl_new_int_menu(hdl, &hi1336_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(hi1336_link_freq_menu) - 1,
						   mode->link, hi1336_link_freq_menu);
	if (hi1336->link_freq)
		hi1336->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi1336->pixel_rate = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, 1,
					       hi1336_pixel_rate(&hi1336_modes[2]), 1,
					       hi1336_pixel_rate(mode));

	hi1336->hblank = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (hi1336->hblank)
		hi1336->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi1336->vblank = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   HI1336_VTS_MAX - mode->height, 1, vblank);

	v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  0, HI1336_AGAIN_MAX, 1, HI1336_AGAIN_DEFAULT);

	hi1336->exposure = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_EXPOSURE,
					     HI1336_EXPOSURE_MIN, exposure_max, 1,
					     exposure_max / 2);

	v4l2_ctrl_new_std_menu_items(hdl, &hi1336_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(hi1336_test_pattern_menu) - 1,
				     0, 0, hi1336_test_pattern_menu);

	hi1336->hflip = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (hi1336->hflip)
		hi1336->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	hi1336->vflip = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (hi1336->vflip)
		hi1336->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(hi1336->dev, &props);
	if (!ret)
		ret = v4l2_ctrl_new_fwnode_properties(hdl, &hi1336_ctrl_ops, &props);
	if (!ret)
		ret = hdl->error;
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	hi1336->sd.ctrl_handler = hdl;

	return 0;
}

static int hi1336_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct hi1336 *hi1336 = to_hi1336(sd);
	int ret;

	ret = pm_runtime_resume_and_get(hi1336->dev);
	if (ret)
		return ret;

	ret = cci_write(hi1336->regmap, HI1336_REG_MODE_SELECT, HI1336_MODE_STANDBY, NULL);
	if (!ret)
		ret = hi1336_write_regs(hi1336, hi1336_init_regs,
					ARRAY_SIZE(hi1336_init_regs));
	if (!ret)
		ret = hi1336_write_regs(hi1336, hi1336->mode->regs,
					hi1336->mode->num_regs);
	if (!ret)
		ret = hi1336_write_regs(hi1336, hi1336_link_regs,
					ARRAY_SIZE(hi1336_link_regs));
	/* Also writes orientation, frame length, exposure and gain */
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(hi1336->sd.ctrl_handler);

	cci_write(hi1336->regmap, HI1336_REG_MODE_SELECT, HI1336_MODE_STREAMING, &ret);
	if (ret) {
		dev_err(hi1336->dev, "failed to start streaming: %d\n", ret);
		pm_runtime_put_sync(hi1336->dev);
	}

	return ret;
}

static int hi1336_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct hi1336 *hi1336 = to_hi1336(sd);
	int ret;

	ret = cci_write(hi1336->regmap, HI1336_REG_MODE_SELECT, HI1336_MODE_STANDBY, NULL);
	if (ret)
		dev_err(hi1336->dev, "failed to stop streaming: %d\n", ret);
	/* As the vendor drivers do after changing the stream state */
	fsleep(10 * USEC_PER_MSEC);

	/*
	 * Off at once: a start without a power cycle in between often gives no
	 * frames, and then every further start fails until the sensor was off.
	 */
	pm_runtime_put_sync(hi1336->dev);

	return ret;
}

static void hi1336_update_pad_format(struct hi1336 *hi1336,
				     const struct hi1336_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = hi1336_format_code(hi1336);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int hi1336_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct hi1336 *hi1336 = to_hi1336(sd);
	const struct hi1336_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	mode = v4l2_find_nearest_size(hi1336_modes, ARRAY_SIZE(hi1336_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	hi1336_update_pad_format(hi1336, mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && hi1336->mode != mode) {
		if (v4l2_subdev_is_streaming(sd))
			return -EBUSY;

		/* Set first: the vblank handler uses the new frame height */
		hi1336->mode = mode;

		ret = __v4l2_ctrl_s_ctrl(hi1336->link_freq, mode->link);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl_int64(hi1336->pixel_rate,
					       hi1336_pixel_rate(mode));
		if (ret)
			return ret;

		hblank = mode->hts - mode->width;
		ret = __v4l2_ctrl_modify_range(hi1336->hblank, hblank, hblank, 1, hblank);
		if (ret)
			return ret;

		vblank = mode->vts_def - mode->height;
		ret = __v4l2_ctrl_modify_range(hi1336->vblank,
					       mode->vts_min - mode->height,
					       HI1336_VTS_MAX - mode->height, 1, vblank);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(hi1336->vblank, vblank);
		if (ret)
			return ret;

		exposure_max = mode->vts_def - HI1336_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(hi1336->exposure, HI1336_EXPOSURE_MIN,
					       exposure_max, 1, exposure_max / 2);
		if (ret)
			return ret;
	}

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int hi1336_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = hi1336_format_code(to_hi1336(sd));

	return 0;
}

static int hi1336_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(hi1336_modes) ||
	    fse->code != hi1336_format_code(to_hi1336(sd)))
		return -EINVAL;

	fse->min_width = hi1336_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = hi1336_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int hi1336_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *fmt;
	const struct hi1336_mode *mode;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		fmt = v4l2_subdev_state_get_format(state, 0);
		mode = v4l2_find_nearest_size(hi1336_modes, ARRAY_SIZE(hi1336_modes),
					      width, height, fmt->width, fmt->height);
		sel->r = mode->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect){ 0, 0, HI1336_NATIVE_WIDTH, HI1336_NATIVE_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static int hi1336_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct hi1336 *hi1336 = to_hi1336(sd);

	hi1336_update_pad_format(hi1336, &hi1336_modes[0],
				 v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops hi1336_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops hi1336_pad_ops = {
	.set_fmt = hi1336_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = hi1336_get_selection,
	.enum_mbus_code = hi1336_enum_mbus_code,
	.enum_frame_size = hi1336_enum_frame_size,
	.enable_streams = hi1336_enable_streams,
	.disable_streams = hi1336_disable_streams,
};

static const struct v4l2_subdev_ops hi1336_subdev_ops = {
	.video = &hi1336_video_ops,
	.pad = &hi1336_pad_ops,
};

static const struct v4l2_subdev_internal_ops hi1336_internal_ops = {
	.init_state = hi1336_init_state,
};

static const struct media_entity_operations hi1336_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int hi1336_check_hwcfg(struct hi1336 *hi1336)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	unsigned long freqs;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(hi1336->dev), NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != HI1336_DATA_LANES) {
		dev_err(hi1336->dev, "%u data lanes are not supported\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
	} else {
		ret = v4l2_link_freq_to_bitmap(hi1336->dev, bus_cfg.link_frequencies,
					       bus_cfg.nr_of_link_frequencies,
					       hi1336_link_freq_menu,
					       ARRAY_SIZE(hi1336_link_freq_menu), &freqs);
		if (!ret && freqs != GENMASK(ARRAY_SIZE(hi1336_link_freq_menu) - 1, 0)) {
			dev_err(hi1336->dev, "both link frequencies are required\n");
			ret = -EINVAL;
		}
	}

	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/*
 * Stock power-up of the Q-Tech module: reset low, I/O, analogue and core
 * supply, 1 ms, MCLK, 1 ms, reset high, 4 ms. Supplies are switched one by
 * one because regulator_bulk_enable() does not keep an order.
 */
static int hi1336_power_on(struct device *dev)
{
	struct hi1336 *hi1336 = to_hi1336(dev_get_drvdata(dev));
	int i, ret;

	gpiod_set_value_cansleep(hi1336->reset_gpio, 1);

	for (i = 0; i < ARRAY_SIZE(hi1336->supplies); i++) {
		ret = regulator_enable(hi1336->supplies[i].consumer);
		if (ret)
			goto err_supplies;
	}
	fsleep(2 * USEC_PER_MSEC);

	ret = clk_prepare_enable(hi1336->mclk);
	if (ret)
		goto err_supplies;
	fsleep(2 * USEC_PER_MSEC);

	gpiod_set_value_cansleep(hi1336->reset_gpio, 0);
	fsleep(10 * USEC_PER_MSEC);

	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(hi1336->supplies[i].consumer);

	return ret;
}

static int hi1336_power_off(struct device *dev)
{
	struct hi1336 *hi1336 = to_hi1336(dev_get_drvdata(dev));
	int i;

	gpiod_set_value_cansleep(hi1336->reset_gpio, 1);
	fsleep(USEC_PER_MSEC);
	clk_disable_unprepare(hi1336->mclk);
	fsleep(USEC_PER_MSEC);
	for (i = ARRAY_SIZE(hi1336->supplies) - 1; i >= 0; i--)
		regulator_disable(hi1336->supplies[i].consumer);

	return 0;
}

static int hi1336_identify(struct hi1336 *hi1336)
{
	u64 id;
	int ret;

	ret = cci_read(hi1336->regmap, HI1336_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(hi1336->dev, ret, "failed to read the chip id\n");
	if (id != HI1336_CHIP_ID)
		return dev_err_probe(hi1336->dev, -ENODEV, "unexpected chip id 0x%04llx\n", id);

	dev_info(hi1336->dev, "Hi1336 found\n");

	return 0;
}

static int hi1336_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct hi1336 *hi1336;
	unsigned long freq;
	unsigned int i;
	int ret;

	hi1336 = devm_kzalloc(dev, sizeof(*hi1336), GFP_KERNEL);
	if (!hi1336)
		return -ENOMEM;

	hi1336->dev = dev;
	v4l2_i2c_subdev_init(&hi1336->sd, client, &hi1336_subdev_ops);

	hi1336->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(hi1336->regmap))
		return dev_err_probe(dev, PTR_ERR(hi1336->regmap), "failed to init CCI\n");

	hi1336->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(hi1336->mclk))
		return dev_err_probe(dev, PTR_ERR(hi1336->mclk), "failed to get MCLK\n");

	freq = clk_get_rate(hi1336->mclk);
	if (freq != HI1336_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "MCLK of %lu Hz is not supported\n", freq);

	ret = hi1336_check_hwcfg(hi1336);
	if (ret)
		return dev_err_probe(dev, ret, "invalid endpoint\n");

	hi1336->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(hi1336->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(hi1336->reset_gpio), "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(hi1336->supplies); i++)
		hi1336->supplies[i].supply = hi1336_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(hi1336->supplies), hi1336->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = hi1336_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = hi1336_identify(hi1336);
	if (ret)
		goto err_power;

	hi1336->mode = &hi1336_modes[0];
	ret = hi1336_init_controls(hi1336);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto err_power;
	}

	hi1336->sd.state_lock = hi1336->ctrl_handler.lock;
	hi1336->sd.internal_ops = &hi1336_internal_ops;
	hi1336->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	hi1336->sd.entity.ops = &hi1336_entity_ops;
	hi1336->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	hi1336->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&hi1336->sd.entity, 1, &hi1336->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&hi1336->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&hi1336->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_pm;
	}

	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&hi1336->sd);
err_entity:
	media_entity_cleanup(&hi1336->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&hi1336->ctrl_handler);
err_power:
	hi1336_power_off(dev);

	return ret;
}

static void hi1336_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi1336 *hi1336 = to_hi1336(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(hi1336->dev);
	if (!pm_runtime_status_suspended(hi1336->dev)) {
		hi1336_power_off(hi1336->dev);
		pm_runtime_set_suspended(hi1336->dev);
	}
}

static const struct dev_pm_ops hi1336_pm_ops = {
	SET_RUNTIME_PM_OPS(hi1336_power_off, hi1336_power_on, NULL)
};

static const struct of_device_id hi1336_of_match[] = {
	{ .compatible = "hynix,hi1336" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi1336_of_match);

static struct i2c_driver hi1336_i2c_driver = {
	.driver = {
		.name = "hi1336",
		.pm = &hi1336_pm_ops,
		.of_match_table = hi1336_of_match,
	},
	.probe = hi1336_probe,
	.remove = hi1336_remove,
};
module_i2c_driver(hi1336_i2c_driver);

MODULE_DESCRIPTION("SK Hynix Hi1336 image sensor driver");
MODULE_LICENSE("GPL");
