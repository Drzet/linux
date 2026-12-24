// SPDX-License-Identifier: GPL-2.0-only
/*
 * OmniVision OV50A 50 MP (4-cell) image sensor driver, binned outputs
 *
 * Same structure as ov32c4c.c. Register use and tables (ov50a_tables.h) from
 * Motorola's GPL MediaTek driver for the same sensor (mot_aion_ov50a). Three
 * trio C-PHY.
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

struct ov50a_reg {
	u16 addr;
	u16 val;
};

#include "ov50a_tables.h"

#define OV50A_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define OV50A_TRIOS			3
#define OV50A_NATIVE_WIDTH		8192
#define OV50A_NATIVE_HEIGHT		6144

#define OV50A_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV50A_CHIP_ID			0x5041

#define OV50A_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV50A_MODE_STANDBY		0x00
#define OV50A_MODE_STREAMING		0x01
#define OV50A_REG_SOFT_RESET		CCI_REG8(0x0103)

/* Frame length and exposure have to be even */
#define OV50A_REG_VTS_HIGH		CCI_REG8(0x3840)
#define OV50A_REG_VTS			CCI_REG16(0x380e)
#define OV50A_VTS_MAX			0xfffe

#define OV50A_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV50A_EXPOSURE_MIN		8
#define OV50A_EXPOSURE_MARGIN		32

/* Analogue gain in units of 1/256, 1x to 64x (the sensor goes to 208x) */
#define OV50A_REG_AGAIN		CCI_REG16(0x3508)
#define OV50A_AGAIN_MIN		256
#define OV50A_AGAIN_MAX		16384
#define OV50A_AGAIN_DEFAULT		512

#define OV50A_REG_TEST_PATTERN1	CCI_REG16(0x50c1)
#define OV50A_REG_TEST_PATTERN2	CCI_REG16(0x53c1)
#define OV50A_TEST_PATTERN_ON		0x01ff

#define to_ov50a(_sd)			container_of(_sd, struct ov50a, sd)

/* Half the symbol rate of 1.92 Gsym/s per trio */
static const s64 ov50a_link_freq_menu[] = {
	959595000,
};

static const char * const ov50a_test_pattern_menu[] = {
	"Disabled",
	"Test Pattern",
};

#define OV50A_MBUS_FMT		MEDIA_BUS_FMT_SBGGR10_1X10

struct ov50a_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;		/* On the native pixel array */
	/* 8 us line time, in pixels of the link rate */
	u32 hts;
	u32 vts_def;			/* 30 fps */
	u32 vts_min;
	unsigned int link;
	const struct ov50a_reg *regs;
	unsigned int num_regs;
};

static const struct ov50a_mode ov50a_modes[] = {
	{
		.width = 2048,
		.height = 1152,
		.crop = { 0, 768, 8192, 4608 },
		.hts = 10528,
		.vts_def = 4166,
		.vts_min = 2080,	/* 60 fps */
		.link = 0,
		.regs = ov50a_2048x1152_regs,
		.num_regs = ARRAY_SIZE(ov50a_2048x1152_regs),
	},
	{
		.width = 4096,
		.height = 3072,
		.crop = { 0, 0, 8192, 6144 },
		.hts = 10528,
		.vts_def = 4164,
		.vts_min = 4164,
		.link = 0,
		.regs = ov50a_4096x3072_regs,
		.num_regs = ARRAY_SIZE(ov50a_4096x3072_regs),
	},
};

/* Stock order: analogue, core, I/O */
static const char * const ov50a_supply_names[] = { "vdda", "vddd", "vddio" };

struct ov50a {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov50a_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct ov50a_mode *mode;
};

static u64 ov50a_pixel_rate(const struct ov50a_mode *mode)
{
	/* Two symbols per cycle, 16 bits in 7 symbols, ten bits per pixel */
	return div_u64(ov50a_link_freq_menu[mode->link] * 2 * OV50A_TRIOS * 16, 7 * 10);
}

static int ov50a_write_regs(struct ov50a *ov50a,
			     const struct ov50a_reg *regs, unsigned int num)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < num && !ret; i++)
		cci_write(ov50a->regmap, CCI_REG8(regs[i].addr), regs[i].val, &ret);

	return ret;
}

static int ov50a_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov50a *ov50a = container_of(ctrl->handler, struct ov50a,
					     ctrl_handler);
	const struct ov50a_mode *mode = ov50a->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - OV50A_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov50a->exposure,
					 ov50a->exposure->minimum, exposure_max,
					 ov50a->exposure->step,
					 min_t(s64, ov50a->exposure->default_value,
					       exposure_max));
	}

	/* Controls are applied when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(ov50a->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov50a->regmap, OV50A_REG_AGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov50a->regmap, OV50A_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov50a->regmap, OV50A_REG_VTS_HIGH, 0, NULL);
		cci_write(ov50a->regmap, OV50A_REG_VTS, mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(ov50a->regmap, OV50A_REG_TEST_PATTERN1,
				ctrl->val ? OV50A_TEST_PATTERN_ON : 0, NULL);
		cci_write(ov50a->regmap, OV50A_REG_TEST_PATTERN2,
			  ctrl->val ? OV50A_TEST_PATTERN_ON : 0, &ret);
		break;
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_PIXEL_RATE:
	case V4L2_CID_HBLANK:
		/* Read only, they follow the mode. Nothing to write */
		ret = 0;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov50a->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov50a_ctrl_ops = {
	.s_ctrl = ov50a_set_ctrl,
};

static int ov50a_init_controls(struct ov50a *ov50a)
{
	struct v4l2_ctrl_handler *hdl = &ov50a->ctrl_handler;
	const struct ov50a_mode *mode = ov50a->mode;
	struct v4l2_fwnode_device_properties props;
	s64 vblank = mode->vts_def - mode->height;
	s64 hblank = mode->hts - mode->width;
	s64 exposure_max = mode->vts_def - OV50A_EXPOSURE_MARGIN;
	int ret;

	v4l2_ctrl_handler_init(hdl, 9);

	ov50a->link_freq = v4l2_ctrl_new_int_menu(hdl, &ov50a_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(ov50a_link_freq_menu) - 1,
						   mode->link, ov50a_link_freq_menu);
	if (ov50a->link_freq)
		ov50a->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov50a->pixel_rate = v4l2_ctrl_new_std(hdl, &ov50a_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, 1,
					       ov50a_pixel_rate(&ov50a_modes[0]), 1,
					       ov50a_pixel_rate(mode));

	ov50a->hblank = v4l2_ctrl_new_std(hdl, &ov50a_ctrl_ops, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (ov50a->hblank)
		ov50a->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov50a->vblank = v4l2_ctrl_new_std(hdl, &ov50a_ctrl_ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   OV50A_VTS_MAX - mode->height, 2, vblank);

	v4l2_ctrl_new_std(hdl, &ov50a_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV50A_AGAIN_MIN, OV50A_AGAIN_MAX, 1, OV50A_AGAIN_DEFAULT);

	ov50a->exposure = v4l2_ctrl_new_std(hdl, &ov50a_ctrl_ops, V4L2_CID_EXPOSURE,
					     OV50A_EXPOSURE_MIN, exposure_max, 2,
					     exposure_max / 2 & ~1);

	v4l2_ctrl_new_std_menu_items(hdl, &ov50a_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov50a_test_pattern_menu) - 1, 0, 0,
				     ov50a_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(ov50a->dev, &props);
	if (!ret)
		ret = v4l2_ctrl_new_fwnode_properties(hdl, &ov50a_ctrl_ops, &props);
	if (!ret)
		ret = hdl->error;
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ov50a->sd.ctrl_handler = hdl;

	return 0;
}

static int ov50a_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ov50a *ov50a = to_ov50a(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ov50a->dev);
	if (ret)
		return ret;

	ret = cci_write(ov50a->regmap, OV50A_REG_SOFT_RESET, 0x01, NULL);
	fsleep(5 * USEC_PER_MSEC);
	if (!ret)
		ret = ov50a_write_regs(ov50a, ov50a_init_regs,
					ARRAY_SIZE(ov50a_init_regs));
	if (!ret)
		ret = ov50a_write_regs(ov50a, ov50a->mode->regs,
					ov50a->mode->num_regs);
	/* Also writes frame length, exposure and gain */
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(ov50a->sd.ctrl_handler);

	cci_write(ov50a->regmap, OV50A_REG_MODE_SELECT, OV50A_MODE_STREAMING, &ret);
	if (ret) {
		dev_err(ov50a->dev, "failed to start streaming: %d\n", ret);
		pm_runtime_put_autosuspend(ov50a->dev);
	}

	return ret;
}

static int ov50a_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov50a *ov50a = to_ov50a(sd);
	int ret;

	ret = cci_write(ov50a->regmap, OV50A_REG_MODE_SELECT, OV50A_MODE_STANDBY, NULL);
	if (ret)
		dev_err(ov50a->dev, "failed to stop streaming: %d\n", ret);
	/* As the vendor drivers do after changing the stream state */
	fsleep(10 * USEC_PER_MSEC);

	pm_runtime_put_autosuspend(ov50a->dev);

	return ret;
}

static void ov50a_update_pad_format(const struct ov50a_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = OV50A_MBUS_FMT;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov50a_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct ov50a *ov50a = to_ov50a(sd);
	const struct ov50a_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	mode = v4l2_find_nearest_size(ov50a_modes, ARRAY_SIZE(ov50a_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	ov50a_update_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && ov50a->mode != mode) {
		if (v4l2_subdev_is_streaming(sd))
			return -EBUSY;

		/* Set first: the vblank handler uses the new frame height */
		ov50a->mode = mode;

		ret = __v4l2_ctrl_s_ctrl(ov50a->link_freq, mode->link);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl_int64(ov50a->pixel_rate,
					       ov50a_pixel_rate(mode));
		if (ret)
			return ret;

		hblank = mode->hts - mode->width;
		ret = __v4l2_ctrl_modify_range(ov50a->hblank, hblank, hblank, 1, hblank);
		if (ret)
			return ret;

		vblank = mode->vts_def - mode->height;
		ret = __v4l2_ctrl_modify_range(ov50a->vblank,
					       mode->vts_min - mode->height,
					       OV50A_VTS_MAX - mode->height, 2, vblank);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(ov50a->vblank, vblank);
		if (ret)
			return ret;

		exposure_max = mode->vts_def - OV50A_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(ov50a->exposure, OV50A_EXPOSURE_MIN,
					       exposure_max, 2, exposure_max / 2 & ~1);
		if (ret)
			return ret;
	}

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ov50a_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = OV50A_MBUS_FMT;

	return 0;
}

static int ov50a_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov50a_modes) ||
	    fse->code != OV50A_MBUS_FMT)
		return -EINVAL;

	fse->min_width = ov50a_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov50a_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov50a_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *fmt;
	const struct ov50a_mode *mode;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		fmt = v4l2_subdev_state_get_format(state, 0);
		mode = v4l2_find_nearest_size(ov50a_modes, ARRAY_SIZE(ov50a_modes),
					      width, height, fmt->width, fmt->height);
		sel->r = mode->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect){ 0, 0, OV50A_NATIVE_WIDTH, OV50A_NATIVE_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov50a_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	ov50a_update_pad_format(&ov50a_modes[0],
				 v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops ov50a_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov50a_pad_ops = {
	.set_fmt = ov50a_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov50a_get_selection,
	.enum_mbus_code = ov50a_enum_mbus_code,
	.enum_frame_size = ov50a_enum_frame_size,
	.enable_streams = ov50a_enable_streams,
	.disable_streams = ov50a_disable_streams,
};

static const struct v4l2_subdev_ops ov50a_subdev_ops = {
	.video = &ov50a_video_ops,
	.pad = &ov50a_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov50a_internal_ops = {
	.init_state = ov50a_init_state,
};

static const struct media_entity_operations ov50a_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov50a_check_hwcfg(struct ov50a *ov50a)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_CPHY };
	struct fwnode_handle *ep;
	unsigned long freqs;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(ov50a->dev), NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV50A_TRIOS) {
		dev_err(ov50a->dev, "%u trios are not supported\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
	} else {
		ret = v4l2_link_freq_to_bitmap(ov50a->dev, bus_cfg.link_frequencies,
					       bus_cfg.nr_of_link_frequencies,
					       ov50a_link_freq_menu,
					       ARRAY_SIZE(ov50a_link_freq_menu), &freqs);
	}

	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/* MCLK, rails, reset release and settle times as in the stock sequence */
static int ov50a_power_on(struct device *dev)
{
	struct ov50a *ov50a = to_ov50a(dev_get_drvdata(dev));
	int i, ret;

	ret = clk_prepare_enable(ov50a->mclk);
	if (ret)
		return ret;
	fsleep(USEC_PER_MSEC);

	gpiod_set_value_cansleep(ov50a->reset_gpio, 1);
	fsleep(USEC_PER_MSEC);

	for (i = 0; i < ARRAY_SIZE(ov50a->supplies); i++) {
		ret = regulator_enable(ov50a->supplies[i].consumer);
		if (ret)
			goto err_supplies;
	}
	fsleep(USEC_PER_MSEC);

	gpiod_set_value_cansleep(ov50a->reset_gpio, 0);
	fsleep(10 * USEC_PER_MSEC);

	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(ov50a->supplies[i].consumer);
	clk_disable_unprepare(ov50a->mclk);

	return ret;
}

static int ov50a_power_off(struct device *dev)
{
	struct ov50a *ov50a = to_ov50a(dev_get_drvdata(dev));
	int i;

	clk_disable_unprepare(ov50a->mclk);
	gpiod_set_value_cansleep(ov50a->reset_gpio, 1);
	fsleep(USEC_PER_MSEC);
	for (i = ARRAY_SIZE(ov50a->supplies) - 1; i >= 0; i--)
		regulator_disable(ov50a->supplies[i].consumer);

	return 0;
}

static int ov50a_identify(struct ov50a *ov50a)
{
	u64 id;
	int ret;

	ret = cci_read(ov50a->regmap, OV50A_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(ov50a->dev, ret, "failed to read the chip id\n");
	if (id != OV50A_CHIP_ID)
		return dev_err_probe(ov50a->dev, -ENODEV, "unexpected chip id 0x%04llx\n", id);

	dev_info(ov50a->dev, "OV50A found\n");

	return 0;
}

static int ov50a_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov50a *ov50a;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov50a = devm_kzalloc(dev, sizeof(*ov50a), GFP_KERNEL);
	if (!ov50a)
		return -ENOMEM;

	ov50a->dev = dev;
	v4l2_i2c_subdev_init(&ov50a->sd, client, &ov50a_subdev_ops);

	ov50a->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov50a->regmap))
		return dev_err_probe(dev, PTR_ERR(ov50a->regmap), "failed to init CCI\n");

	ov50a->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov50a->mclk))
		return dev_err_probe(dev, PTR_ERR(ov50a->mclk), "failed to get MCLK\n");

	freq = clk_get_rate(ov50a->mclk);
	if (freq != OV50A_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "MCLK of %lu Hz is not supported\n", freq);

	ret = ov50a_check_hwcfg(ov50a);
	if (ret)
		return dev_err_probe(dev, ret, "invalid endpoint\n");

	ov50a->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov50a->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov50a->reset_gpio), "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(ov50a->supplies); i++)
		ov50a->supplies[i].supply = ov50a_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov50a->supplies), ov50a->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = ov50a_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = ov50a_identify(ov50a);
	if (ret)
		goto err_power;

	ov50a->mode = &ov50a_modes[0];
	ret = ov50a_init_controls(ov50a);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto err_power;
	}

	ov50a->sd.state_lock = ov50a->ctrl_handler.lock;
	ov50a->sd.internal_ops = &ov50a_internal_ops;
	ov50a->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov50a->sd.entity.ops = &ov50a_entity_ops;
	ov50a->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov50a->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov50a->sd.entity, 1, &ov50a->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&ov50a->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ov50a->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_pm;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&ov50a->sd);
err_entity:
	media_entity_cleanup(&ov50a->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ov50a->ctrl_handler);
err_power:
	ov50a_power_off(dev);

	return ret;
}

static void ov50a_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov50a *ov50a = to_ov50a(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_dont_use_autosuspend(ov50a->dev);
	pm_runtime_disable(ov50a->dev);
	if (!pm_runtime_status_suspended(ov50a->dev)) {
		ov50a_power_off(ov50a->dev);
		pm_runtime_set_suspended(ov50a->dev);
	}
}

static const struct dev_pm_ops ov50a_pm_ops = {
	SET_RUNTIME_PM_OPS(ov50a_power_off, ov50a_power_on, NULL)
};

static const struct of_device_id ov50a_of_match[] = {
	{ .compatible = "ovti,ov50a" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov50a_of_match);

static struct i2c_driver ov50a_i2c_driver = {
	.driver = {
		.name = "ov50a",
		.pm = &ov50a_pm_ops,
		.of_match_table = ov50a_of_match,
	},
	.probe = ov50a_probe,
	.remove = ov50a_remove,
};
module_i2c_driver(ov50a_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV50A image sensor driver");
MODULE_LICENSE("GPL");
