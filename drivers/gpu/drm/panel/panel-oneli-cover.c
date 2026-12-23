// SPDX-License-Identifier: GPL-2.0-only
/*
 * BOE 2.69" 800x600 OLED (800x573 visible), DSI command mode, two lanes, no DSC.
 * Cover display of the Motorola Razr 2022 (oneli). Sequences and timings from
 * MotorolaMobilityLLC/kernel-display-devicetree 80b207bf,
 * dsi-panel-mot-boe-269-800x600-cmd-common.dtsi (GPL-2.0).
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <video/mipi_display.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

static bool test;
module_param(test, bool, 0444);
MODULE_PARM_DESC(test, "Test images only: log the panel status");
static bool answers;
module_param(answers, bool, 0444);
MODULE_PARM_DESC(answers, "Read-only: the panel answered at its last start");

struct boe269 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *vio_en, *vci_en, *reset;
	enum drm_panel_orientation orientation;
	struct mutex lock;	/* brightness against start and stop */
	bool started;	/* takes brightness commands */
};

static const struct regulator_bulk_data boe269_supplies[] = {
	{ .supply = "vddio", .init_load_uA = 300000 },
	{ .supply = "vci", .init_load_uA = 300000 },
};

#define to_boe269(p) container_of(p, struct boe269, panel)

static void boe269_power_off(struct boe269 *c)
{
	gpiod_set_value_cansleep(c->reset, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(c->vci_en, 0);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(c->vio_en, 0);
	regulator_bulk_disable(ARRAY_SIZE(boe269_supplies), c->supplies);
}

static int boe269_start(struct boe269 *c)
{
	struct mipi_dsi_multi_context dctx = { .dsi = c->dsi };
	int ret = regulator_bulk_enable(ARRAY_SIZE(boe269_supplies), c->supplies);

	if (ret)
		return ret;
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(c->vio_en, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(c->vci_en, 1);
	usleep_range(4000, 5000);
	gpiod_set_value_cansleep(c->reset, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(c->reset, 0);
	msleep(35);

	mipi_dsi_dcs_write_seq_multi(&dctx, 0xfe, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xa6, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xa3, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xa4, 0x2e);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xfe, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xfa, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0xc2, 0x08);
	mipi_dsi_dcs_set_tear_on_multi(&dctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dctx, 0x51, 0x00);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dctx);
	mipi_dsi_msleep(&dctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dctx);
	if (dctx.accum_err)
		boe269_power_off(c);
	return dctx.accum_err;
}

/* Motorola's health check: 0x9c = on, awake, normal mode. */
static bool boe269_answers(struct boe269 *c)
{
	struct device *dev = &c->dsi->dev;
	u8 mode = 0;
	int ret = 0;

	for (int i = 0; i < 3; i++) {
		msleep(20);
		ret = mipi_dsi_dcs_get_power_mode(c->dsi, &mode);
		if (!ret && mode == 0x9c) {
			if (test)
				dev_info(dev, "panel status 0x%02x, try %d\n", mode, i + 1);
			return true;
		}
	}
	dev_warn(dev, "panel does not answer: %d, status 0x%02x\n", ret, mode);
	return false;
}

/*
 * A panel that ignores its start commands stays black without any error, so
 * ask it. The answer is only reported: failing here would take the external
 * monitor down as well.
 */
static int boe269_prepare(struct drm_panel *panel)
{
	struct boe269 *c = to_boe269(panel);
	int ret = boe269_start(c);

	answers = !ret && boe269_answers(c);
	mutex_lock(&c->lock);
	c->started = !ret;
	mutex_unlock(&c->lock);
	return ret;
}

static int boe269_unprepare(struct drm_panel *panel)
{
	struct boe269 *c = to_boe269(panel);
	struct mipi_dsi_multi_context dctx = { .dsi = c->dsi };

	/* Waits for a brightness command on its way and lets no further one through */
	mutex_lock(&c->lock);
	c->started = false;
	mutex_unlock(&c->lock);
	mipi_dsi_dcs_set_display_off_multi(&dctx);
	mipi_dsi_msleep(&dctx, 35);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dctx);
	mipi_dsi_msleep(&dctx, 120);
	boe269_power_off(c);
	return 0;
}

/*
 * The panel takes 600 lines, 573 of them are visible (Motorola's specification
 * and a ruler picture: lines 16 to 588). It ignores a smaller window and leaves
 * a strip unwritten if it gets fewer lines. So this is the visible mode, and the
 * DSI host adds the hidden lines: "motorola,panel-lines" in the device tree.
 *
 * In command mode the porches are not sent, they only set the link speed.
 * Motorola's horizontal front porch of 44 gives 394 Mbit/s per lane and 14.6 ms
 * per picture, which leaves little time in 16.7 ms (44 per second measured).
 * 238 gives 480 Mbit/s, 12.0 ms for all 600 lines and 60 per second.
 *
 * The panel is 55 x 39 mm. The touch controller reports whole points per mm, 14
 * is the nearest and makes it 57 x 41. KWin pairs a touchscreen with the screen
 * of the same size, so both say 57 x 41.
 */
static const struct drm_display_mode boe269_mode = {
	.clock = (800 + 238 + 12 + 32) * (600 + 8 + 4 + 4) * 60 / 1000,
	.hdisplay = 800, .hsync_start = 1038, .hsync_end = 1050, .htotal = 1082,
	.vdisplay = 573, .vsync_start = 608, .vsync_end = 612, .vtotal = 616,
	.width_mm = 57, .height_mm = 41, .type = DRM_MODE_TYPE_DRIVER,
};

static int boe269_get_modes(struct drm_panel *p, struct drm_connector *conn)
{
	return drm_connector_helper_get_modes_fixed(conn, &boe269_mode);
}

static enum drm_panel_orientation boe269_orientation(struct drm_panel *p)
{
	return to_boe269(p)->orientation;
}

static const struct drm_panel_funcs boe269_funcs = {
	.prepare = boe269_prepare,
	.unprepare = boe269_unprepare,
	.get_modes = boe269_get_modes,
	.get_orientation = boe269_orientation,
};

static int boe269_bl(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct boe269 *c = mipi_dsi_get_drvdata(dsi);
	const u8 level = backlight_get_brightness(bl);
	const u8 cmd[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level };	/* 8 bit on this panel */
	ssize_t ret;

	/* As in the inner panel's driver: nothing is sent while the panel is off */
	guard(mutex)(&c->lock);
	if (!c->started)
		return 0;
	ret = mipi_dsi_dcs_write_buffer(dsi, cmd, sizeof(cmd));
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops boe269_bl_ops = { .update_status = boe269_bl };

static int boe269_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW, .brightness = 100, .max_brightness = 255 };
	struct device *dev = &dsi->dev;
	struct boe269 *c;
	int ret;

	c = devm_drm_panel_alloc(dev, struct boe269, panel, &boe269_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(c))
		return PTR_ERR(c);
	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(boe269_supplies), boe269_supplies, &c->supplies);
	if (ret)
		return ret;
	/* The bootloader leaves the panel on: keep it so until the first prepare. */
	c->vio_en = devm_gpiod_get(dev, "vio-enable", GPIOD_OUT_HIGH);
	c->vci_en = devm_gpiod_get(dev, "vci-enable", GPIOD_OUT_HIGH);
	c->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(c->vio_en) || IS_ERR(c->vci_en) || IS_ERR(c->reset))
		return dev_err_probe(dev, -EPROBE_DEFER, "gpios\n");
	ret = drm_of_get_panel_orientation(dev->of_node, &c->orientation);
	if (ret)
		return ret;
	mutex_init(&c->lock);
	c->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, c);
	dsi->lanes = 2;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* No EOT packets and a clock lane that may idle, as in Motorola's data. */
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_NO_EOT_PACKET;
	c->panel.prepare_prev_first = true;
	c->panel.backlight = devm_backlight_device_register(dev, "oneli-cover", dev, dsi, &boe269_bl_ops, &props);
	if (IS_ERR(c->panel.backlight))
		return PTR_ERR(c->panel.backlight);
	drm_panel_add(&c->panel);
	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		drm_panel_remove(&c->panel);
	return ret;
}

static void boe269_remove(struct mipi_dsi_device *dsi)
{
	drm_panel_remove(&((struct boe269 *)mipi_dsi_get_drvdata(dsi))->panel);
}

static const struct of_device_id boe269_of[] = { { .compatible = "motorola,oneli-boe-269" }, { } };
MODULE_DEVICE_TABLE(of, boe269_of);
static struct mipi_dsi_driver boe269_driver = {
	.probe = boe269_probe, .remove = boe269_remove,
	.driver = { .name = "panel-oneli-cover", .of_match_table = boe269_of },
};
module_mipi_dsi_driver(boe269_driver);
MODULE_DESCRIPTION("Motorola oneli BOE 800x600 cover display");
MODULE_LICENSE("GPL");
