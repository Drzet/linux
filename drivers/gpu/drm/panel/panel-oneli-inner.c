// SPDX-License-Identifier: GPL-2.0-only
/*
 * CSOT 6.67" 1080x2400 OLED with Novatek NT37701A, DSI command mode, four
 * lanes, DSC. Inner display of the Motorola Razr 2022 (oneli). Sequences and
 * timings from MotorolaMobilityLLC/kernel-display-devicetree 80b207bf,
 * dsi-panel-mot-csot-nt37701A-667-1080x2400-dsc-cmd-common_v2.dtsi and
 * cape-sde-display-oneli-common.dtsi (GPL-2.0).
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <video/mipi_display.h>
#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

static bool test;
module_param(test, bool, 0444);
MODULE_PARM_DESC(test, "Test images only: log the panel status");
static bool answers;
module_param(answers, bool, 0444);
MODULE_PARM_DESC(answers, "Read-only: the panel answered at its last start");
/*
 * Sets of compression parameters. Seen on the phone, 24 December 2026: 0 garbles
 * everything but plain areas although the PPS says the same, 1 and 2 are clean.
 * So the panel keeps Motorola's QP ranges whatever the PPS says. 1 also agrees
 * with everything that the start sequence writes to register 0x91.
 */
static uint dsc_table = 3;
module_param(dsc_table, uint, 0644);
MODULE_PARM_DESC(dsc_table, "0 = VESA, garbled, 1 = Motorola's ranges for NT37703 and later, lines through text, 2 = 1 and first line offset, 3 = Motorola's ranges for NT37701A (default). Used from the next start of the panel");

struct nt37701a {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *vio_en, *vci_en, *reset;
	unsigned int starts;
	bool left_on;	/* lit and powered by the bootloader, not yet switched off */
	struct mutex lock;	/* brightness against start and stop */
	bool started;	/* takes brightness commands */
	bool bl_failed;
	bool bl_first;	/* first start: no brightness above 0 so far */
};

static const struct regulator_bulk_data nt37701a_supplies[] = {
	{ .supply = "vddio", .init_load_uA = 300000 },
	{ .supply = "ddic", .init_load_uA = 300000 },
	{ .supply = "vci", .init_load_uA = 300000 },
};

#define to_nt37701a(p) container_of(p, struct nt37701a, panel)

/* Motorola's sde_dsc_helper.c, DSC 1.1, 10 bit at 8 bits per pixel. */
static int nt37701a_motorola_dsc(struct drm_dsc_config *dsc)
{
	/* min, max, offset. The panel decodes with ranges of its own and never reads ours, they must be the same */
	static const s8 nt37703[DSC_NUM_BUF_RANGES][3] = {
		{ 0, 8, 2 }, { 4, 8, 0 }, { 5, 9, 0 }, { 5, 10, -2 }, { 7, 11, -4 },
		{ 7, 11, -6 }, { 7, 11, -8 }, { 7, 12, -8 }, { 7, 13, -8 }, { 8, 14, -10 },
		{ 9, 14, -10 }, { 9, 15, -10 }, { 9, 15, -12 }, { 12, 16, -12 }, { 16, 17, -12 },
	};
	/* VESA's before SCR 1, but 8 in place of 4 as the first maximum */
	static const s8 nt37701a[DSC_NUM_BUF_RANGES][3] = {
		{ 0, 8, 2 }, { 4, 8, 0 }, { 5, 9, 0 }, { 5, 10, -2 }, { 7, 11, -4 },
		{ 7, 11, -6 }, { 7, 11, -8 }, { 7, 12, -8 }, { 7, 13, -8 }, { 7, 14, -10 },
		{ 9, 15, -10 }, { 9, 16, -12 }, { 9, 17, -12 }, { 11, 17, -12 }, { 17, 19, -12 },
	};
	const s8 (*rc)[3] = dsc_table == 3 ? nt37701a : nt37703;

	for (int i = 0; i < DSC_NUM_BUF_RANGES; i++) {
		dsc->rc_range_params[i].range_min_qp = rc[i][0];
		dsc->rc_range_params[i].range_max_qp = rc[i][1];
		dsc->rc_range_params[i].range_bpg_offset = rc[i][2] & DSC_RANGE_BPG_OFFSET_MASK;
	}
	if (dsc_table == 2)
		dsc->first_line_bpg_offset = 13;
	return drm_dsc_compute_rc_parameters(dsc);
}

static void nt37701a_power_off(struct nt37701a *c)
{
	gpiod_set_value_cansleep(c->reset, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(c->vci_en, 0);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(c->vio_en, 0);
	regulator_bulk_disable(ARRAY_SIZE(nt37701a_supplies), c->supplies);
}

static int nt37701a_start(struct nt37701a *c)
{
	struct mipi_dsi_multi_context dctx = { .dsi = c->dsi };
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	/*
	 * The DSI host has just filled in the VESA table. The display
	 * controller reads the parameters later, before the first picture.
	 */
	if (dsc_table) {
		ret = nt37701a_motorola_dsc(&c->dsc);
		if (ret)
			return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(nt37701a_supplies), c->supplies);
	if (ret)
		return ret;
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(c->vio_en, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(c->vci_en, 1);
	usleep_range(4000, 5000);
	gpiod_set_value_cansleep(c->reset, 1);
	usleep_range(11000, 12000);
	gpiod_set_value_cansleep(c->reset, 0);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(c->reset, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(c->reset, 0);
	usleep_range(11000, 12000);

	c->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x5f, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x6f, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xc0, 0x03, 0x14, 0x25, 0xa9, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x6f, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xf2, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x3b, 0x00, 0x10, 0x00, 0x20);
	/* Compression on, then its first parameters as the panel wants them */
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x90, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x91, 0xab, 0x28, 0x00, 0x0c, 0xc2, 0x00, 0x03, 0x1c,
				     0x01, 0x7e, 0x00, 0x0f, 0x08, 0xbb, 0x04, 0x3d, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x51, 0x0d, 0xbb, 0x0f, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x35);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);
	/* 60 Hz. 0x07 = 90, 0x02 = 120, 0x04 = 144, 0x08 = 48 */
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x2f, 0x03);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dctx);
	mipi_dsi_msleep(&dctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dctx);
	/* Motorola sends the PPS last, too */
	drm_dsc_pps_payload_pack(&pps, &c->dsc);
	mipi_dsi_picture_parameter_set_multi(&dctx, &pps);
	if (dctx.accum_err)
		nt37701a_power_off(c);
	return dctx.accum_err;
}

/* Motorola's health check: 0x9c = on, awake, normal mode. */
static bool nt37701a_answers(struct nt37701a *c)
{
	struct device *dev = &c->dsi->dev;
	u8 mode = 0;
	int ret = 0;

	for (int i = 0; i < 3; i++) {
		msleep(20);
		ret = mipi_dsi_dcs_get_power_mode(c->dsi, &mode);
		if (!ret && mode == 0x9c) {
			if (test)
				dev_info(dev, "inner panel status 0x%02x, try %d, table %u\n", mode, i + 1, dsc_table);
			return true;
		}
	}
	dev_warn(dev, "inner panel does not answer: %d, status 0x%02x\n", ret, mode);
	return false;
}

static int nt37701a_unprepare(struct drm_panel *panel)
{
	struct nt37701a *c = to_nt37701a(panel);
	struct mipi_dsi_multi_context dctx = { .dsi = c->dsi };

	/* Waits for a brightness command on its way and lets no further one through */
	mutex_lock(&c->lock);
	c->started = false;
	mutex_unlock(&c->lock);
	c->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_off_multi(&dctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dctx);
	/* Also after an error: the panel needs the time before power goes */
	msleep(120);
	nt37701a_power_off(c);
	return 0;
}

/*
 * The bootloader leaves the panel lit. A reset alone does not bring it back to
 * the state after power-on: its first start then either ignored "exit sleep"
 * (status 0x0c), or answered 0x9c and stayed dark. After a full power-off it
 * always came up. So the first start begins with one, as every later start does.
 */
static int nt37701a_first_off(struct nt37701a *c)
{
	/* Takes over what the bootloader switched on, so that it can go off */
	int ret = regulator_bulk_enable(ARRAY_SIZE(nt37701a_supplies), c->supplies);

	if (ret)
		return ret;
	nt37701a_unprepare(&c->panel);
	/* Nothing is known about the charge that is left, and this happens once */
	msleep(50);
	c->left_on = false;
	dev_info(&c->dsi->dev, "inner panel was on from the bootloader, switched off once\n");
	return 0;
}

/*
 * One more try with the power off in between, then the answer is only reported:
 * failing here would not help the other screens.
 */
static int nt37701a_prepare(struct drm_panel *panel)
{
	struct nt37701a *c = to_nt37701a(panel);
	int ret, try;

	if (c->left_on) {
		ret = nt37701a_first_off(c);
		if (ret)
			return ret;
	}

	for (try = 1; ; try++) {
		ret = nt37701a_start(c);
		answers = !ret && nt37701a_answers(c);
		if (ret || answers || try == 2)
			break;
		nt37701a_unprepare(panel);
	}
	mutex_lock(&c->lock);
	c->started = !ret;
	if (!c->starts)
		c->bl_first = true;
	mutex_unlock(&c->lock);
	/* The first start is the difficult one, and a failure must not go unseen */
	if (!c->starts++ || try > 1 || !answers)
		dev_info(&c->dsi->dev, "inner panel start %u: %s at attempt %d\n", c->starts,
			 answers ? "status 0x9c" : "NO ANSWER", try);
	return ret;
}

/*
 * In command mode the porches are not sent, they only set the link speed.
 * Motorola's 80 would give 320 Mbit/s per lane here: 16.3 ms of the 16.7 ms
 * between two pictures. 630 gives 800 Mbit/s, which is what Motorola runs at
 * 120 Hz, and 6.6 ms.
 */
static const struct drm_display_mode nt37701a_mode = {
	.clock = (1080 + 582 + 16 + 32) * (2400 + 12 + 4 + 4) * 60 / 1000,
	.hdisplay = 1080, .hsync_start = 1662, .hsync_end = 1678, .htotal = 1710,
	.vdisplay = 2400, .vsync_start = 2412, .vsync_end = 2416, .vtotal = 2420,
	.width_mm = 69, .height_mm = 154, .type = DRM_MODE_TYPE_DRIVER,
};

static int nt37701a_get_modes(struct drm_panel *p, struct drm_connector *conn)
{
	return drm_connector_helper_get_modes_fixed(conn, &nt37701a_mode);
}

static const struct drm_panel_funcs nt37701a_funcs = {
	.prepare = nt37701a_prepare,
	.unprepare = nt37701a_unprepare,
	.get_modes = nt37701a_get_modes,
};

static int nt37701a_bl(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct nt37701a *c = mipi_dsi_get_drvdata(dsi);
	u16 level = backlight_get_brightness(bl);
	int ret;

	/*
	 * Nothing is sent while the panel is off or being started or stopped. A
	 * command at that moment keeps the clocks of the link in use, and the next
	 * start can fail (seen on diting). When the panel is on, the DRM core sends
	 * the brightness that is set by then.
	 */
	guard(mutex)(&c->lock);
	if (!c->started)
		return 0;

	/* Motorola's lowest level is 9. 0 stays 0 = black. */
	if (level)
		level = max_t(u16, level, 9);
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, level);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/*
	 * The panel starts with brightness 0. If this command is lost, it is
	 * black and still answers "on". Only errors that the DSI host sees are
	 * known here, the panel does not confirm the command.
	 */
	if (ret < 0)
		dev_err_ratelimited(&dsi->dev, "inner panel brightness %u NOT sent: %d\n", level, ret);
	else if (c->bl_failed || c->bl_first)
		dev_info(&dsi->dev, "inner panel brightness %u sent\n", level);
	c->bl_failed = ret < 0;
	if (!ret && level)
		c->bl_first = false;
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops nt37701a_bl_ops = { .update_status = nt37701a_bl };

static int nt37701a_probe(struct mipi_dsi_device *dsi)
{
	/* 3515 is Motorola's limit for normal use, above it is outdoor mode. */
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW, .scale = BACKLIGHT_SCALE_NON_LINEAR,
		.brightness = 800, .max_brightness = 3515 };
	struct device *dev = &dsi->dev;
	struct nt37701a *c;
	int ret;

	c = devm_drm_panel_alloc(dev, struct nt37701a, panel, &nt37701a_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(c))
		return PTR_ERR(c);
	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(nt37701a_supplies), nt37701a_supplies, &c->supplies);
	if (ret)
		return ret;
	/* The bootloader leaves the panel on: keep it so until the first prepare. */
	c->vio_en = devm_gpiod_get(dev, "vio-enable", GPIOD_OUT_HIGH);
	if (IS_ERR(c->vio_en))
		return dev_err_probe(dev, PTR_ERR(c->vio_en), "vio-enable\n");
	c->vci_en = devm_gpiod_get(dev, "vci-enable", GPIOD_OUT_HIGH);
	if (IS_ERR(c->vci_en))
		return dev_err_probe(dev, PTR_ERR(c->vci_en), "vci-enable\n");
	c->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(c->reset))
		return dev_err_probe(dev, PTR_ERR(c->reset), "reset\n");
	c->left_on = true;
	mutex_init(&c->lock);
	c->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, c);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* With EOT packets and a clock lane that may idle, as in Motorola's data. */
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
	dsi->dsc = &c->dsc;
	c->dsc.dsc_version_major = 1;
	c->dsc.dsc_version_minor = 1;
	c->dsc.slice_height = 12;
	c->dsc.slice_width = 1080;
	c->dsc.slice_count = 1;
	c->dsc.bits_per_component = 10;
	c->dsc.bits_per_pixel = 8 << 4;
	c->dsc.block_pred_enable = true;

	c->panel.prepare_prev_first = true;
	c->panel.backlight = devm_backlight_device_register(dev, "oneli-inner", dev, dsi, &nt37701a_bl_ops, &props);
	if (IS_ERR(c->panel.backlight))
		return PTR_ERR(c->panel.backlight);
	drm_panel_add(&c->panel);
	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		drm_panel_remove(&c->panel);
	return ret;
}

static void nt37701a_remove(struct mipi_dsi_device *dsi)
{
	drm_panel_remove(&((struct nt37701a *)mipi_dsi_get_drvdata(dsi))->panel);
}

static const struct of_device_id nt37701a_of[] = { { .compatible = "motorola,oneli-csot-nt37701a" }, { } };
MODULE_DEVICE_TABLE(of, nt37701a_of);
static struct mipi_dsi_driver nt37701a_driver = {
	.probe = nt37701a_probe, .remove = nt37701a_remove,
	.driver = { .name = "panel-oneli-inner", .of_match_table = nt37701a_of },
};
module_mipi_dsi_driver(nt37701a_driver);
MODULE_DESCRIPTION("Motorola oneli CSOT NT37701A inner display");
MODULE_LICENSE("GPL");
