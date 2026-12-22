// SPDX-License-Identifier: GPL-2.0-only
/*
 * OmniVision OV32C4C 32 MP (4-cell) image sensor driver, 8 MP binned output
 *
 * Same structure as hi1336.c. Register use and tables (ov32c4c_tables.h) from
 * Motorola's GPL MediaTek driver for the same sensor (mot_dubai_ov32c).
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

struct ov32c4c_reg {
	u16 addr;
	u16 val;
};

#include "ov32c4c_tables.h"

#define OV32C4C_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define OV32C4C_DATA_LANES		4
#define OV32C4C_NATIVE_WIDTH		6528
#define OV32C4C_NATIVE_HEIGHT		4896

#define OV32C4C_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV32C4C_CHIP_ID			0x3243

#define OV32C4C_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV32C4C_MODE_STANDBY		0x00
#define OV32C4C_MODE_STREAMING		0x01
#define OV32C4C_REG_SOFT_RESET		CCI_REG8(0x0103)

/* The sensor answers at a second address with its system control registers */
#define OV32C4C_SYS_ADDR_OFFSET		8
#define OV32C4C_REG_SYS_MODE		0x1000

#define OV32C4C_REG_VTS			CCI_REG16(0x380e)
#define OV32C4C_VTS_MAX			0xffff

#define OV32C4C_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV32C4C_REG_EXPOSURE_SHORT	CCI_REG24(0x3540)
#define OV32C4C_EXPOSURE_MIN		2
#define OV32C4C_EXPOSURE_MARGIN		22

/* Analogue gain in units of 1/256, 1x to 15.9375x */
#define OV32C4C_REG_AGAIN		CCI_REG16(0x3508)
#define OV32C4C_REG_AGAIN_SHORT		CCI_REG16(0x3548)
#define OV32C4C_AGAIN_MIN		256
#define OV32C4C_AGAIN_MAX		4080
#define OV32C4C_AGAIN_DEFAULT		512

#define to_ov32c4c(_sd)			container_of(_sd, struct ov32c4c, sd)

static const s64 ov32c4c_link_freq_menu[] = {
	400000000,
};

#define OV32C4C_MBUS_FMT		MEDIA_BUS_FMT_SBGGR10_1X10

struct ov32c4c_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;		/* On the native pixel array */
	/* 12.75 us line time, in pixels of the link rate */
	u32 hts;
	u32 vts_def;			/* 30 fps */
	u32 vts_min;
	unsigned int link;
	const struct ov32c4c_reg *regs;
	unsigned int num_regs;
};

static const struct ov32c4c_mode ov32c4c_modes[] = {
	{
		.width = 3264,
		.height = 2448,
		.crop = { 0, 0, 6528, 4896 },
		.hts = 4080,
		.vts_def = 2614,
		.vts_min = 2614,
		.link = 0,
		.regs = ov32c4c_3264x2448_regs,
		.num_regs = ARRAY_SIZE(ov32c4c_3264x2448_regs),
	},
};

/* Order of the sibling OV32B40 modules: analogue, I/O, core */
static const char * const ov32c4c_supply_names[] = { "vdda", "vddio", "vddd" };

struct ov32c4c {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov32c4c_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct ov32c4c_mode *mode;
};

static u64 ov32c4c_pixel_rate(const struct ov32c4c_mode *mode)
{
	/* Two bits per cycle and lane, ten bits per pixel */
	return div_u64(ov32c4c_link_freq_menu[mode->link] * 2 * OV32C4C_DATA_LANES, 10);
}

static int ov32c4c_write_regs(struct ov32c4c *ov32c4c,
			     const struct ov32c4c_reg *regs, unsigned int num)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < num && !ret; i++)
		cci_write(ov32c4c->regmap, CCI_REG8(regs[i].addr), regs[i].val, &ret);

	return ret;
}

static int ov32c4c_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov32c4c *ov32c4c = container_of(ctrl->handler, struct ov32c4c,
					     ctrl_handler);
	const struct ov32c4c_mode *mode = ov32c4c->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - OV32C4C_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov32c4c->exposure,
					 ov32c4c->exposure->minimum, exposure_max,
					 ov32c4c->exposure->step,
					 min_t(s64, ov32c4c->exposure->default_value,
					       exposure_max));
	}

	/* Controls are applied when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(ov32c4c->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov32c4c->regmap, OV32C4C_REG_AGAIN, ctrl->val, NULL);
		cci_write(ov32c4c->regmap, OV32C4C_REG_AGAIN_SHORT, ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov32c4c->regmap, OV32C4C_REG_EXPOSURE, ctrl->val, NULL);
		cci_write(ov32c4c->regmap, OV32C4C_REG_EXPOSURE_SHORT, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov32c4c->regmap, OV32C4C_REG_VTS,
				mode->height + ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov32c4c->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov32c4c_ctrl_ops = {
	.s_ctrl = ov32c4c_set_ctrl,
};

static int ov32c4c_init_controls(struct ov32c4c *ov32c4c)
{
	struct v4l2_ctrl_handler *hdl = &ov32c4c->ctrl_handler;
	const struct ov32c4c_mode *mode = ov32c4c->mode;
	struct v4l2_fwnode_device_properties props;
	s64 vblank = mode->vts_def - mode->height;
	s64 hblank = mode->hts - mode->width;
	s64 exposure_max = mode->vts_def - OV32C4C_EXPOSURE_MARGIN;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	ov32c4c->link_freq = v4l2_ctrl_new_int_menu(hdl, &ov32c4c_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(ov32c4c_link_freq_menu) - 1,
						   mode->link, ov32c4c_link_freq_menu);
	if (ov32c4c->link_freq)
		ov32c4c->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov32c4c->pixel_rate = v4l2_ctrl_new_std(hdl, &ov32c4c_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, 1,
					       ov32c4c_pixel_rate(&ov32c4c_modes[0]), 1,
					       ov32c4c_pixel_rate(mode));

	ov32c4c->hblank = v4l2_ctrl_new_std(hdl, &ov32c4c_ctrl_ops, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (ov32c4c->hblank)
		ov32c4c->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov32c4c->vblank = v4l2_ctrl_new_std(hdl, &ov32c4c_ctrl_ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   OV32C4C_VTS_MAX - mode->height, 1, vblank);

	v4l2_ctrl_new_std(hdl, &ov32c4c_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV32C4C_AGAIN_MIN, OV32C4C_AGAIN_MAX, 1, OV32C4C_AGAIN_DEFAULT);

	ov32c4c->exposure = v4l2_ctrl_new_std(hdl, &ov32c4c_ctrl_ops, V4L2_CID_EXPOSURE,
					     OV32C4C_EXPOSURE_MIN, exposure_max, 1,
					     exposure_max / 2);

	ret = v4l2_fwnode_device_parse(ov32c4c->dev, &props);
	if (!ret)
		ret = v4l2_ctrl_new_fwnode_properties(hdl, &ov32c4c_ctrl_ops, &props);
	if (!ret)
		ret = hdl->error;
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ov32c4c->sd.ctrl_handler = hdl;

	return 0;
}

/* "Normal mode" through the system address, then a soft reset, as the vendor driver */
static int ov32c4c_soft_reset(struct ov32c4c *ov32c4c)
{
	struct i2c_client *client = v4l2_get_subdevdata(&ov32c4c->sd);
	u8 buf[4] = { OV32C4C_REG_SYS_MODE >> 8, OV32C4C_REG_SYS_MODE & 0xff, 0x00 };
	struct i2c_msg msg = {
		.addr = client->addr + OV32C4C_SYS_ADDR_OFFSET,
		.len = 3,
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret == 1) {
		buf[1]++;
		buf[2] = 0x04;
		ret = i2c_transfer(client->adapter, &msg, 1);
	}
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	fsleep(USEC_PER_MSEC);

	ret = cci_write(ov32c4c->regmap, OV32C4C_REG_SOFT_RESET, 0x01, NULL);
	fsleep(5 * USEC_PER_MSEC);

	return ret;
}

static int ov32c4c_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ov32c4c *ov32c4c = to_ov32c4c(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ov32c4c->dev);
	if (ret)
		return ret;

	ret = ov32c4c_soft_reset(ov32c4c);
	if (!ret)
		ret = ov32c4c_write_regs(ov32c4c, ov32c4c_init_regs,
					ARRAY_SIZE(ov32c4c_init_regs));
	if (!ret)
		ret = ov32c4c_write_regs(ov32c4c, ov32c4c->mode->regs,
					ov32c4c->mode->num_regs);
	/* Also writes frame length, exposure and gain */
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(ov32c4c->sd.ctrl_handler);

	cci_write(ov32c4c->regmap, OV32C4C_REG_MODE_SELECT, OV32C4C_MODE_STREAMING, &ret);
	if (ret) {
		dev_err(ov32c4c->dev, "failed to start streaming: %d\n", ret);
		pm_runtime_put_autosuspend(ov32c4c->dev);
	}

	return ret;
}

static int ov32c4c_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov32c4c *ov32c4c = to_ov32c4c(sd);
	int ret;

	ret = cci_write(ov32c4c->regmap, OV32C4C_REG_MODE_SELECT, OV32C4C_MODE_STANDBY, NULL);
	if (ret)
		dev_err(ov32c4c->dev, "failed to stop streaming: %d\n", ret);
	/* As the vendor drivers do after changing the stream state */
	fsleep(10 * USEC_PER_MSEC);

	pm_runtime_put_autosuspend(ov32c4c->dev);

	return ret;
}

static void ov32c4c_update_pad_format(const struct ov32c4c_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = OV32C4C_MBUS_FMT;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov32c4c_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct ov32c4c *ov32c4c = to_ov32c4c(sd);
	const struct ov32c4c_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	mode = v4l2_find_nearest_size(ov32c4c_modes, ARRAY_SIZE(ov32c4c_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	ov32c4c_update_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && ov32c4c->mode != mode) {
		if (v4l2_subdev_is_streaming(sd))
			return -EBUSY;

		/* Set first: the vblank handler uses the new frame height */
		ov32c4c->mode = mode;

		ret = __v4l2_ctrl_s_ctrl(ov32c4c->link_freq, mode->link);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl_int64(ov32c4c->pixel_rate,
					       ov32c4c_pixel_rate(mode));
		if (ret)
			return ret;

		hblank = mode->hts - mode->width;
		ret = __v4l2_ctrl_modify_range(ov32c4c->hblank, hblank, hblank, 1, hblank);
		if (ret)
			return ret;

		vblank = mode->vts_def - mode->height;
		ret = __v4l2_ctrl_modify_range(ov32c4c->vblank,
					       mode->vts_min - mode->height,
					       OV32C4C_VTS_MAX - mode->height, 1, vblank);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(ov32c4c->vblank, vblank);
		if (ret)
			return ret;

		exposure_max = mode->vts_def - OV32C4C_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(ov32c4c->exposure, OV32C4C_EXPOSURE_MIN,
					       exposure_max, 1, exposure_max / 2);
		if (ret)
			return ret;
	}

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ov32c4c_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = OV32C4C_MBUS_FMT;

	return 0;
}

static int ov32c4c_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov32c4c_modes) ||
	    fse->code != OV32C4C_MBUS_FMT)
		return -EINVAL;

	fse->min_width = ov32c4c_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov32c4c_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov32c4c_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *fmt;
	const struct ov32c4c_mode *mode;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		fmt = v4l2_subdev_state_get_format(state, 0);
		mode = v4l2_find_nearest_size(ov32c4c_modes, ARRAY_SIZE(ov32c4c_modes),
					      width, height, fmt->width, fmt->height);
		sel->r = mode->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect){ 0, 0, OV32C4C_NATIVE_WIDTH, OV32C4C_NATIVE_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov32c4c_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	ov32c4c_update_pad_format(&ov32c4c_modes[0],
				 v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops ov32c4c_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov32c4c_pad_ops = {
	.set_fmt = ov32c4c_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov32c4c_get_selection,
	.enum_mbus_code = ov32c4c_enum_mbus_code,
	.enum_frame_size = ov32c4c_enum_frame_size,
	.enable_streams = ov32c4c_enable_streams,
	.disable_streams = ov32c4c_disable_streams,
};

static const struct v4l2_subdev_ops ov32c4c_subdev_ops = {
	.video = &ov32c4c_video_ops,
	.pad = &ov32c4c_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov32c4c_internal_ops = {
	.init_state = ov32c4c_init_state,
};

static const struct media_entity_operations ov32c4c_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov32c4c_check_hwcfg(struct ov32c4c *ov32c4c)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	unsigned long freqs;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(ov32c4c->dev), NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV32C4C_DATA_LANES) {
		dev_err(ov32c4c->dev, "%u data lanes are not supported\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
	} else {
		ret = v4l2_link_freq_to_bitmap(ov32c4c->dev, bus_cfg.link_frequencies,
					       bus_cfg.nr_of_link_frequencies,
					       ov32c4c_link_freq_menu,
					       ARRAY_SIZE(ov32c4c_link_freq_menu), &freqs);
	}

	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/*
 * Rails, MCLK, reset release. The settle times cover the stock sequence of
 * the OV32B40 modules on the sibling SM8475 phones.
 */
static int ov32c4c_power_on(struct device *dev)
{
	struct ov32c4c *ov32c4c = to_ov32c4c(dev_get_drvdata(dev));
	int i, ret;

	gpiod_set_value_cansleep(ov32c4c->reset_gpio, 1);

	for (i = 0; i < ARRAY_SIZE(ov32c4c->supplies); i++) {
		ret = regulator_enable(ov32c4c->supplies[i].consumer);
		if (ret)
			goto err_supplies;
	}
	fsleep(2 * USEC_PER_MSEC);

	ret = clk_prepare_enable(ov32c4c->mclk);
	if (ret)
		goto err_supplies;
	fsleep(2 * USEC_PER_MSEC);

	gpiod_set_value_cansleep(ov32c4c->reset_gpio, 0);
	fsleep(10 * USEC_PER_MSEC);

	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(ov32c4c->supplies[i].consumer);

	return ret;
}

static int ov32c4c_power_off(struct device *dev)
{
	struct ov32c4c *ov32c4c = to_ov32c4c(dev_get_drvdata(dev));
	int i;

	gpiod_set_value_cansleep(ov32c4c->reset_gpio, 1);
	fsleep(USEC_PER_MSEC);
	clk_disable_unprepare(ov32c4c->mclk);
	fsleep(USEC_PER_MSEC);
	for (i = ARRAY_SIZE(ov32c4c->supplies) - 1; i >= 0; i--)
		regulator_disable(ov32c4c->supplies[i].consumer);

	return 0;
}

static int ov32c4c_identify(struct ov32c4c *ov32c4c)
{
	u64 id;
	int ret;

	ret = cci_read(ov32c4c->regmap, OV32C4C_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(ov32c4c->dev, ret, "failed to read the chip id\n");
	if (id != OV32C4C_CHIP_ID)
		return dev_err_probe(ov32c4c->dev, -ENODEV, "unexpected chip id 0x%04llx\n", id);

	dev_info(ov32c4c->dev, "OV32C4C found\n");

	return 0;
}

static int ov32c4c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov32c4c *ov32c4c;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov32c4c = devm_kzalloc(dev, sizeof(*ov32c4c), GFP_KERNEL);
	if (!ov32c4c)
		return -ENOMEM;

	ov32c4c->dev = dev;
	v4l2_i2c_subdev_init(&ov32c4c->sd, client, &ov32c4c_subdev_ops);

	ov32c4c->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov32c4c->regmap))
		return dev_err_probe(dev, PTR_ERR(ov32c4c->regmap), "failed to init CCI\n");

	ov32c4c->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov32c4c->mclk))
		return dev_err_probe(dev, PTR_ERR(ov32c4c->mclk), "failed to get MCLK\n");

	freq = clk_get_rate(ov32c4c->mclk);
	if (freq != OV32C4C_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "MCLK of %lu Hz is not supported\n", freq);

	ret = ov32c4c_check_hwcfg(ov32c4c);
	if (ret)
		return dev_err_probe(dev, ret, "invalid endpoint\n");

	ov32c4c->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov32c4c->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov32c4c->reset_gpio), "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(ov32c4c->supplies); i++)
		ov32c4c->supplies[i].supply = ov32c4c_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov32c4c->supplies), ov32c4c->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = ov32c4c_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = ov32c4c_identify(ov32c4c);
	if (ret)
		goto err_power;

	ov32c4c->mode = &ov32c4c_modes[0];
	ret = ov32c4c_init_controls(ov32c4c);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto err_power;
	}

	ov32c4c->sd.state_lock = ov32c4c->ctrl_handler.lock;
	ov32c4c->sd.internal_ops = &ov32c4c_internal_ops;
	ov32c4c->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov32c4c->sd.entity.ops = &ov32c4c_entity_ops;
	ov32c4c->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov32c4c->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov32c4c->sd.entity, 1, &ov32c4c->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&ov32c4c->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ov32c4c->sd);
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
	v4l2_subdev_cleanup(&ov32c4c->sd);
err_entity:
	media_entity_cleanup(&ov32c4c->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ov32c4c->ctrl_handler);
err_power:
	ov32c4c_power_off(dev);

	return ret;
}

static void ov32c4c_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov32c4c *ov32c4c = to_ov32c4c(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_dont_use_autosuspend(ov32c4c->dev);
	pm_runtime_disable(ov32c4c->dev);
	if (!pm_runtime_status_suspended(ov32c4c->dev)) {
		ov32c4c_power_off(ov32c4c->dev);
		pm_runtime_set_suspended(ov32c4c->dev);
	}
}

static const struct dev_pm_ops ov32c4c_pm_ops = {
	SET_RUNTIME_PM_OPS(ov32c4c_power_off, ov32c4c_power_on, NULL)
};

static const struct of_device_id ov32c4c_of_match[] = {
	{ .compatible = "ovti,ov32c4c" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov32c4c_of_match);

static struct i2c_driver ov32c4c_i2c_driver = {
	.driver = {
		.name = "ov32c4c",
		.pm = &ov32c4c_pm_ops,
		.of_match_table = ov32c4c_of_match,
	},
	.probe = ov32c4c_probe,
	.remove = ov32c4c_remove,
};
module_i2c_driver(ov32c4c_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV32C4C image sensor driver");
MODULE_LICENSE("GPL");
