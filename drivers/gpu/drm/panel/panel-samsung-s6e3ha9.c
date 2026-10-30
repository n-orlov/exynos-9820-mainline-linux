// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S6E3HA9 DDIC, 1440x3040 AMOLED (Galaxy S10, beyond1lte).
 * DSI command mode with TE, DSC 1.1 (two 720x40 slices).
 *
 * Command sequences from the vendor "common panel" driver
 * (panel/s6e3ha9/s6e3ha9_beyond1_a3_s0_panel.h), see s10/hdmi-notes/dsim-panel.md.
 * Modelled on panel-samsung-s6e3ha8.c (Galaxy S9).
 *
 * The bootloader initialises this panel and leaves it on: with takeover (the
 * default) the driver assumes an initialised, lit panel at probe and does not
 * touch the reset line or the supplies until it is asked to power the panel
 * down (full_off). Brightness: the vendor writes gamma/AOR/ELVSS tables; the
 * standard DCS WRDISBV (0x51) is tried here and is unverified on this DDIC.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <video/mipi_display.h>

static bool takeover = true;
module_param(takeover, bool, 0444);
MODULE_PARM_DESC(takeover, "the bootloader left the panel initialised and on (default 1)");

static bool full_off;
module_param(full_off, bool, 0444);
MODULE_PARM_DESC(full_off, "reset and unpower the panel on unprepare (default 0: sleep only)");

static unsigned int bl_bits = 8;
module_param(bl_bits, uint, 0444);
MODULE_PARM_DESC(bl_bits, "WRDISBV width: 8 (one byte) or 10/16 (two bytes), default 8");

static bool bl_readback = true;
module_param(bl_readback, bool, 0644);
MODULE_PARM_DESC(bl_readback, "read RDDISBV/RDDPM back after every brightness write and log them (default on)");

struct s6e3ha9 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	struct backlight_device *bl;
	bool powered;		/* supplies on, reset released */
	bool initialised;	/* init sequence done since the last power-up (or by the bootloader) */
	bool enabled;		/* display on */
};

static const struct regulator_bulk_data s6e3ha9_supplies[] = {
	{ .supply = "vdd3" },	/* 1.8 V logic (vendor ddi-1p8) */
	{ .supply = "vci" },	/* 3.0 V analogue (vendor ddi-3p0) */
	{ .supply = "vddr" },	/* 1.6 V DDR (vendor ddr-1p6) */
};

static inline struct s6e3ha9 *to_s6e3ha9(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3ha9, panel);
}

/* vendor PPS for 1440x3040, two 720x40 slices, 8 bpc, 8 bpp (pps_table[1][0]) */
static const u8 s6e3ha9_pps_wqhd[128] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x0b, 0xe0, 0x05, 0xa0, 0x00, 0x28, 0x02, 0xd0, 0x02, 0xd0,
	0x02, 0x00, 0x02, 0x68, 0x00, 0x20, 0x04, 0x6c, 0x00, 0x0a, 0x00, 0x0c, 0x02, 0x77, 0x01, 0xe9,
	0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00, 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b, 0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
	0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
};

#define key1_on(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0x9f, 0xa5, 0xa5)
#define key1_off(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0x9f, 0x5a, 0x5a)
#define key2_on(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define key2_off(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)
#define key3_on(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0x5a, 0x5a)
#define key3_off(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0xa5, 0xa5)

/* vendor init-seq, without the brightness tables at its end */
static int s6e3ha9_init(struct s6e3ha9 *priv)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };
	struct drm_dsc_picture_parameter_set pps;

	BUILD_BUG_ON(sizeof(pps) != sizeof(s6e3ha9_pps_wqhd));
	memcpy(&pps, s6e3ha9_pps_wqhd, sizeof(pps));

	mipi_dsi_msleep(&ctx, 5);
	key1_on(&ctx);
	mipi_dsi_compression_mode_ext_multi(&ctx, true, MIPI_DSI_COMPRESSION_DSC, 0);
	mipi_dsi_picture_parameter_set_multi(&ctx, &pps);
	key1_off(&ctx);
	mipi_dsi_dcs_exit_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 10);
	key2_on(&ctx);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xba, 0x01, 0x26, 0x08, 0x08, 0xf3);	/* DDI scaler off: WQHD+ */
	key2_off(&ctx);
	mipi_dsi_dcs_write_seq_multi(&ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x00, 0x00, 0x05, 0x9f);
	mipi_dsi_dcs_write_seq_multi(&ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x00, 0x00, 0x0b, 0xdf);
	key1_on(&ctx);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0x1a, 0x1f, 0x00, 0x00, 0x00, 0x00);	/* set area */
	mipi_dsi_dcs_set_tear_on_multi(&ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	key1_off(&ctx);
	key2_on(&ctx);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xed, 0x04, 0x4c);			/* ERR_FG */
	key3_on(&ctx);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xc5, 0x0d, 0x10, 0xb4, 0x3e, 0x01);	/* FFC */
	key3_off(&ctx);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xb9, 0x01, 0xb0, 0xe1, 0x09, 0x00, 0x00, 0x00, 0x11, 0x03); /* TSP HSYNC */
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xf6, 0x43);				/* ISC */
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xb1, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00);	/* gamma mode 1 */
	key2_off(&ctx);

	return ctx.accum_err;
}

static int s6e3ha9_set_brightness(struct s6e3ha9 *priv, unsigned int level)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	if (bl_bits > 8) {	/* two-byte WRDISBV, big-endian as the DCS spec has it */
		u8 buf[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, (level >> 8) & 0xff, level & 0xff };

		mipi_dsi_dcs_write_buffer_multi(&ctx, buf, sizeof(buf));
	} else
		mipi_dsi_dcs_set_display_brightness_multi(&ctx, level);
	if (ctx.accum_err)
		return ctx.accum_err;

	/*
	 * The vendor never uses WRDISBV on this DDIC (it writes gamma/AOR/ELVSS
	 * tables), so read the value back (RDDISBV) and the power mode: the
	 * only evidence short of a human looking at the panel.
	 */
	if (bl_readback) {
		u8 rd[2] = {}, pm = 0;
		int n, m;

		n = mipi_dsi_dcs_read(priv->dsi, MIPI_DCS_GET_DISPLAY_BRIGHTNESS, rd,
				      bl_bits > 8 ? 2 : 1);
		m = mipi_dsi_dcs_get_power_mode(priv->dsi, &pm);
		dev_info(&priv->dsi->dev, "WRDISBV %u: RDDISBV %s%u (%d byte(s)), RDDPM %s0x%02x\n",
			 level, n < 0 ? "error " : "",
			 n < 0 ? -n : (bl_bits > 8 ? (rd[0] << 8 | rd[1]) : rd[0]), n,
			 m < 0 ? "error " : "", m < 0 ? -m : pm);
	}
	return 0;
}

static int s6e3ha9_bl_update_status(struct backlight_device *bl)
{
	struct s6e3ha9 *priv = bl_get_data(bl);
	unsigned int level = backlight_get_brightness(bl);

	if (!priv->enabled)
		return 0;
	return s6e3ha9_set_brightness(priv, level);
}

static const struct backlight_ops s6e3ha9_bl_ops = {
	.update_status = s6e3ha9_bl_update_status,
};

static int s6e3ha9_power_on(struct s6e3ha9 *priv)
{
	int ret;

	if (priv->powered)
		return 0;
	ret = regulator_bulk_enable(ARRAY_SIZE(s6e3ha9_supplies), priv->supplies);
	if (ret)
		return ret;
	msleep(10);
	gpiod_set_value_cansleep(priv->reset_gpio, 0);	/* release reset (active low) */
	usleep_range(5000, 6000);
	priv->powered = true;
	return 0;
}

static void s6e3ha9_power_off(struct s6e3ha9 *priv)
{
	if (!priv->powered)
		return;
	gpiod_set_value_cansleep(priv->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(s6e3ha9_supplies), priv->supplies);
	priv->powered = false;
	priv->initialised = false;
}

static int s6e3ha9_prepare(struct drm_panel *panel)
{
	struct s6e3ha9 *priv = to_s6e3ha9(panel);
	int ret;

	ret = s6e3ha9_power_on(priv);
	if (ret)
		return dev_err_probe(panel->dev, ret, "powering the panel\n");
	if (priv->initialised) {
		/* taken over from the bootloader: already initialised and awake */
		dev_info(panel->dev, "panel already initialised, taking it over\n");
		return 0;
	}
	ret = s6e3ha9_init(priv);
	if (ret) {
		dev_err(panel->dev, "init sequence failed: %d\n", ret);
		return ret;
	}
	priv->initialised = true;
	return 0;
}

static int s6e3ha9_enable(struct drm_panel *panel)
{
	struct s6e3ha9 *priv = to_s6e3ha9(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	key1_on(&ctx);
	mipi_dsi_dcs_set_display_on_multi(&ctx);
	key1_off(&ctx);
	if (ctx.accum_err)
		return ctx.accum_err;
	priv->enabled = true;
	/* leave the bootloader's brightness alone until userspace sets one */
	if (priv->bl && !takeover)
		backlight_update_status(priv->bl);
	return 0;
}

static int s6e3ha9_disable(struct drm_panel *panel)
{
	struct s6e3ha9 *priv = to_s6e3ha9(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	priv->enabled = false;
	key1_on(&ctx);
	mipi_dsi_dcs_set_display_off_multi(&ctx);
	key1_off(&ctx);
	mipi_dsi_msleep(&ctx, 20);
	return ctx.accum_err;
}

static int s6e3ha9_unprepare(struct drm_panel *panel)
{
	struct s6e3ha9 *priv = to_s6e3ha9(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	/* vendor exit-seq: sleep in, 120 ms */
	key1_on(&ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
	key1_off(&ctx);
	mipi_dsi_msleep(&ctx, 120);
	/* registers survive sleep, but the vendor re-runs init after sleep out */
	priv->initialised = false;
	if (full_off)
		s6e3ha9_power_off(priv);
	return ctx.accum_err;
}

static const struct drm_display_mode s6e3ha9_mode = {
	/* vendor lcd_info: porches hbp/hfp/hsa 2/2/2, vbp/vfp/vsa 15/3/1 (unused in command mode) */
	.clock = (1440 + 2 + 2 + 2) * (3040 + 3 + 1 + 15) * 60 / 1000,
	.hdisplay = 1440,
	.hsync_start = 1440 + 2,
	.hsync_end = 1440 + 2 + 2,
	.htotal = 1440 + 2 + 2 + 2,
	.vdisplay = 3040,
	.vsync_start = 3040 + 3,
	.vsync_end = 3040 + 3 + 1,
	.vtotal = 3040 + 3 + 1 + 15,
	.width_mm = 66,
	.height_mm = 140,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int s6e3ha9_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &s6e3ha9_mode);
}

static const struct drm_panel_funcs s6e3ha9_panel_funcs = {
	.prepare = s6e3ha9_prepare,
	.unprepare = s6e3ha9_unprepare,
	.enable = s6e3ha9_enable,
	.disable = s6e3ha9_disable,
	.get_modes = s6e3ha9_get_modes,
};

static int s6e3ha9_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties bl_props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = bl_bits > 8 ? (1 << min(bl_bits, 16u)) - 1 : 255,
	};
	struct s6e3ha9 *priv;
	int ret;

	priv = devm_drm_panel_alloc(dev, struct s6e3ha9, panel, &s6e3ha9_panel_funcs,
				    DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(priv))
		return PTR_ERR(priv);
	priv->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, priv);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(s6e3ha9_supplies), s6e3ha9_supplies,
					    &priv->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "regulators\n");

	/*
	 * Never pulse the reset at probe: with the bootloader's panel running
	 * that would blank it. Read the line as it is; GPIOD_OUT_* would drive it.
	 */
	priv->reset_gpio = devm_gpiod_get(dev, "reset", takeover ? GPIOD_ASIS : GPIOD_OUT_HIGH);
	if (IS_ERR(priv->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->reset_gpio), "reset gpio\n");

	if (takeover) {
		/* balance the later disable; the supplies are on (dummies if not described) */
		ret = regulator_bulk_enable(ARRAY_SIZE(s6e3ha9_supplies), priv->supplies);
		if (ret)
			return dev_err_probe(dev, ret, "enabling the supplies\n");
		priv->powered = true;
		priv->initialised = true;
		priv->enabled = true;
		dev_info(dev, "takeover: assuming the bootloader's panel is on (reset line %d)\n",
			 gpiod_get_value_cansleep(priv->reset_gpio));
	}

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* command mode, EoT packets on (vendor EOTP_EN), non-continuous clock lane */
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the DSC configuration behind the PPS above, for the DSI host */
	priv->dsc.dsc_version_major = 1;
	priv->dsc.dsc_version_minor = 1;
	priv->dsc.slice_height = 40;
	priv->dsc.slice_width = 720;
	priv->dsc.slice_count = 2;
	priv->dsc.bits_per_component = 8;
	priv->dsc.bits_per_pixel = 8 << 4;
	priv->dsc.block_pred_enable = true;
	dsi->dsc = &priv->dsc;

	bl_props.brightness = bl_props.max_brightness / 2;
	priv->bl = devm_backlight_device_register(dev, "panel0-backlight", dev, priv, &s6e3ha9_bl_ops,
						  &bl_props);
	if (IS_ERR(priv->bl))
		return dev_err_probe(dev, PTR_ERR(priv->bl), "backlight\n");
	priv->panel.backlight = priv->bl;

	/* the DSI host must bring the link up before our prepare sends commands */
	priv->panel.prepare_prev_first = true;
	drm_panel_add(&priv->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&priv->panel);
		return dev_err_probe(dev, ret, "attaching to the DSI host\n");
	}
	return 0;
}

static void s6e3ha9_remove(struct mipi_dsi_device *dsi)
{
	struct s6e3ha9 *priv = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&priv->panel);
}

static const struct of_device_id s6e3ha9_of_match[] = {
	{ .compatible = "samsung,s6e3ha9" },
	{ }
};
MODULE_DEVICE_TABLE(of, s6e3ha9_of_match);

static struct mipi_dsi_driver s6e3ha9_driver = {
	.probe = s6e3ha9_probe,
	.remove = s6e3ha9_remove,
	.driver = {
		.name = "panel-samsung-s6e3ha9",
		.of_match_table = s6e3ha9_of_match,
	},
};
module_mipi_dsi_driver(s6e3ha9_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung S6E3HA9 panel");
MODULE_LICENSE("GPL");
