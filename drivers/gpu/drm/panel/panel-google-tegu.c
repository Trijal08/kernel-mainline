// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Pixel 9a (tegu) TG4C MIPI-DSI panel
 *
 * Copyright (c) 2024 Google LLC
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The command sequences and display parameters are those of Google's
 * panel-gs-tg4c driver, for panels from the PVT stage on, which is what
 * production phones have.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * The panel scans at 60 or 120 Hz and has nothing in between, so a variable
 * rate only lets a frame start at any of the 120 Hz ticks.
 */
static bool tegu_vrr = true;
module_param_named(vrr, tegu_vrr, bool, 0444);
MODULE_PARM_DESC(vrr, "advertise a variable refresh rate (steps of 1/120 s)");

struct tegu_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	/* guards what follows, and sequences of more than one command */
	struct mutex lock;
	bool enabled;
	unsigned int hz;
};

/* For the host to find by our node, and change the refresh rate through. */
struct tegu_refresh {
	struct drm_bridge bridge;
	struct tegu_panel *ctx;
};

enum tegu_supply {
	TEGU_VDDI,
	TEGU_VCI,
	TEGU_VDDD,
};

static const struct regulator_bulk_data tegu_supplies[] = {
	[TEGU_VDDI] = { .supply = "vddi" },
	[TEGU_VCI] = { .supply = "vci" },
	[TEGU_VDDD] = { .supply = "vddd" },
};

/* The same as what the init sequence programs with commands 0x90 and 0x91. */
static const struct drm_dsc_config tegu_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 540,
	.slice_height = 24,
	.slice_count = 2,
	.simple_422 = false,
	.pic_width = 1080,
	.pic_height = 2424,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 526,
	.block_pred_enable = true,
	.first_line_bpg_offset = 12,
	.initial_offset = 6144,
	.rc_buf_thresh = {
		14, 28, 42, 56, 70, 84, 98, 105,
		112, 119, 121, 123, 125, 126
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 10, 54 }, { 5, 11, 52 },
		{ 5, 11, 52 }, { 9, 12, 52 }, { 12, 13, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 588,
	.nfl_bpg_offset = 1069,
	.slice_bpg_offset = 1085,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 540,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

/*
 * A DSI panel has no EDID, and the display core looks there for what a display
 * can do. This one describes the panel: its native mode, primaries that are
 * wider than P3, 1800 nits at most and 1000 over the whole screen, and rates
 * from 60 to 120 Hz. The primaries are those of the factory calibration for
 * this type of panel. It claims PQ and BT.2020, which are the display
 * controller's to convert.
 */
static const u8 tegu_edid[] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x1c, 0xec, 0x47, 0x54, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x24, 0x01, 0x04, 0xa0, 0x06, 0x0e, 0x78,
	0x03, 0x68, 0x81, 0xb0, 0x4f, 0x3f, 0xb7, 0x23,
	0x0c, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x98, 0x41,
	0x38, 0x3c, 0x40, 0x78, 0x1f, 0x90, 0x20, 0x0c,
	0xc4, 0x00, 0x40, 0x91, 0x00, 0x00, 0x00, 0x1e,
	0x00, 0x00, 0x00, 0xfc, 0x00, 0x50, 0x69, 0x78,
	0x65, 0x6c, 0x20, 0x39, 0x61, 0x0a, 0x20, 0x20,
	0x20, 0x20, 0x00, 0x00, 0x00, 0xfd, 0x08, 0x3c,
	0x78, 0x93, 0x28, 0x22, 0x01, 0x0a, 0x20, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02,
	0x02, 0x03, 0x0f, 0x00, 0xe3, 0x05, 0x80, 0x00,
	0xe6, 0x06, 0x05, 0x01, 0xa5, 0x8a, 0x01, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x62,
};

static inline struct tegu_panel *to_tegu_panel(struct drm_panel *panel)
{
	return container_of(panel, struct tegu_panel, panel);
}

#define TEGU_MODE(hz, flags)						\
	{								\
		.clock = (1080 + 32 + 12 + 16) *			\
			 (2424 + 12 + 4 + 15) * (hz) / 1000,		\
		.hdisplay = 1080,					\
		.hsync_start = 1080 + 32,				\
		.hsync_end = 1080 + 32 + 12,				\
		.htotal = 1080 + 32 + 12 + 16,				\
		.vdisplay = 2424,					\
		.vsync_start = 2424 + 12,				\
		.vsync_end = 2424 + 12 + 4,				\
		.vtotal = 2424 + 12 + 4 + 15,				\
		.width_mm = 64,						\
		.height_mm = 145,					\
		.type = DRM_MODE_TYPE_DRIVER | (flags),			\
	}

static const struct drm_display_mode tegu_modes[] = {
	TEGU_MODE(60, DRM_MODE_TYPE_PREFERRED),
	TEGU_MODE(120, 0),
};

static int tegu_power_on(struct tegu_panel *ctx)
{
	int ret;

	/* the order matters, so no regulator_bulk_enable() */
	ret = regulator_enable(ctx->supplies[TEGU_VDDI].consumer);
	if (ret)
		return ret;

	ret = regulator_enable(ctx->supplies[TEGU_VCI].consumer);
	if (ret)
		goto err_vddi;

	ret = regulator_enable(ctx->supplies[TEGU_VDDD].consumer);
	if (ret)
		goto err_vci;

	usleep_range(11000, 12000);

	return 0;

err_vci:
	regulator_disable(ctx->supplies[TEGU_VCI].consumer);
err_vddi:
	regulator_disable(ctx->supplies[TEGU_VDDI].consumer);

	return ret;
}

static int tegu_panel_prepare(struct drm_panel *panel)
{
	struct tegu_panel *ctx = to_tegu_panel(panel);
	int ret;

	ret = tegu_power_on(ctx);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);

	return 0;
}

static int tegu_panel_unprepare(struct drm_panel *panel)
{
	struct tegu_panel *ctx = to_tegu_panel(panel);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	regulator_disable(ctx->supplies[TEGU_VDDD].consumer);
	regulator_disable(ctx->supplies[TEGU_VCI].consumer);
	regulator_disable(ctx->supplies[TEGU_VDDI].consumer);
	usleep_range(1000, 2000);

	return 0;
}

#define tegu_dcs(ctx, seq...)	mipi_dsi_dcs_write_seq_multi(ctx, seq)

static void tegu_send_refresh(struct mipi_dsi_multi_context *dsi_ctx,
			      unsigned int hz)
{
	if (hz == 120)
		tegu_dcs(dsi_ctx, 0x2f, 0x00);
	else
		tegu_dcs(dsi_ctx, 0x2f, 0x02);
}

static void tegu_init(struct mipi_dsi_multi_context *dsi_ctx)
{
	tegu_dcs(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x0a);
	tegu_dcs(dsi_ctx, 0xc6, 0x00, 0x03);
	tegu_dcs(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x00, 0x00);

	tegu_dcs(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	tegu_dcs(dsi_ctx, 0x6f, 0x16);
	tegu_dcs(dsi_ctx, 0xf4, 0x02, 0x74);
	tegu_dcs(dsi_ctx, 0x6f, 0x31);
	tegu_dcs(dsi_ctx, 0xf8, 0x01, 0x74);
	tegu_dcs(dsi_ctx, 0x6f, 0x15);
	tegu_dcs(dsi_ctx, 0xf8, 0x01, 0x8d);

	/* clocks in idle */
	tegu_dcs(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	tegu_dcs(dsi_ctx, 0x6f, 0x0e);
	tegu_dcs(dsi_ctx, 0xf5, 0x2a);
	tegu_dcs(dsi_ctx, 0x6f, 0x0f);
	tegu_dcs(dsi_ctx, 0xf5, 0x22);
	tegu_dcs(dsi_ctx, 0x5f, 0x00, 0x00);

	/* link timing */
	tegu_dcs(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x82);
	tegu_dcs(dsi_ctx, 0x6f, 0x09);
	tegu_dcs(dsi_ctx, 0xf2, 0x55);
	tegu_dcs(dsi_ctx, 0xf8, 0x0f);
	tegu_dcs(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x00);

	tegu_dcs(dsi_ctx, MIPI_DCS_SET_TEAR_ON);
	tegu_dcs(dsi_ctx, 0x6f, 0x01);
	tegu_dcs(dsi_ctx, MIPI_DCS_SET_TEAR_ON, 0x2d);
	tegu_dcs(dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	tegu_dcs(dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	tegu_dcs(dsi_ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x00, 0x00, 0x04, 0x37);
	tegu_dcs(dsi_ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x00, 0x00, 0x09, 0x77);
	tegu_dcs(dsi_ctx, MIPI_DCS_SET_GAMMA_CURVE, 0x00);
	tegu_dcs(dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x0e, 0x2c);
	tegu_dcs(dsi_ctx, 0x6f, 0x04);
	tegu_dcs(dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x0f, 0xfe);
	tegu_dcs(dsi_ctx, 0x81, 0x01, 0x19);
	tegu_dcs(dsi_ctx, 0x88, 0x01, 0x02, 0x1c, 0x06, 0xdd, 0x00, 0x00, 0x00,
		 0x00);

	/* DSC */
	tegu_dcs(dsi_ctx, 0x90, 0x03, 0x43);
	tegu_dcs(dsi_ctx, 0x91, 0x89, 0xa8, 0x00, 0x18, 0xc2, 0x00, 0x02, 0x0e,
		 0x02, 0x4c, 0x00, 0x07, 0x04, 0x2d, 0x04, 0x3d, 0x10, 0xf0);
	tegu_send_refresh(dsi_ctx, 60);

	/* frequency compensation for a link of 1102 Mbps, and off */
	tegu_dcs(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	tegu_dcs(dsi_ctx, 0xc3, 0x00);
	tegu_dcs(dsi_ctx, 0xc3, 0x00, 0x06, 0x20, 0x11, 0xff, 0x00, 0x06, 0x20,
		 0x11, 0xff, 0x00, 0x05, 0xbd, 0x1f, 0x06, 0x4f, 0x19, 0x05,
		 0xbd, 0x1f, 0x06, 0x4f, 0x19, 0x05, 0xbd, 0x1f, 0x06, 0x4f,
		 0x19, 0x05, 0xbd, 0x1f, 0x06, 0x4f, 0x19, 0x05, 0xbd, 0x1f,
		 0x06, 0x4f, 0x19);

	mipi_dsi_dcs_exit_sleep_mode_multi(dsi_ctx);
	mipi_dsi_msleep(dsi_ctx, 120);
}

#define TEGU_POWER_MODE_DISPLAY_ON	BIT(2)

static int tegu_panel_enable(struct drm_panel *panel)
{
	struct tegu_panel *ctx = to_tegu_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 mode = 0;

	guard(mutex)(&ctx->lock);

	/* the sequence is only known to work at low power */
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	tegu_init(&dsi_ctx);
	tegu_send_refresh(&dsi_ctx, ctx->hz);

	/* fades take a single frame */
	tegu_dcs(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	tegu_dcs(&dsi_ctx, 0xb2, 0x19);
	tegu_dcs(&dsi_ctx, 0x6f, 0x05);
	tegu_dcs(&dsi_ctx, 0xb2, 0x01, 0x01);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	/* TE does not always start with what was set before the sleep-out */
	tegu_dcs(&dsi_ctx, MIPI_DCS_SET_TEAR_SCANLINE, 0x00, 0x00);
	tegu_dcs(&dsi_ctx, MIPI_DCS_SET_TEAR_ON, 0x00, 0x2d);

	if (!dsi_ctx.accum_err &&
	    (mipi_dsi_dcs_get_power_mode(dsi, &mode) < 0 ||
	     !(mode & TEGU_POWER_MODE_DISPLAY_ON)))
		dev_warn(&dsi->dev, "did not turn on (power mode %#x)\n", mode);

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ctx->enabled = !dsi_ctx.accum_err;

	return dsi_ctx.accum_err;
}

static int tegu_panel_disable(struct drm_panel *panel)
{
	struct tegu_panel *ctx = to_tegu_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);

	ctx->enabled = false;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return 0;
}

static int tegu_panel_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	const struct drm_edid *drm_edid;
	unsigned int i;

	drm_edid = drm_edid_alloc(tegu_edid, sizeof(tegu_edid));
	drm_edid_connector_update(connector, drm_edid);
	drm_edid_free(drm_edid);
	drm_connector_set_vrr_capable_property(connector, tegu_vrr);

	for (i = 0; i < ARRAY_SIZE(tegu_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &tegu_modes[i]);
		if (!mode)
			return i ? i : -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = tegu_modes[0].width_mm;
	connector->display_info.height_mm = tegu_modes[0].height_mm;
	connector->display_info.bpc = 8;

	return ARRAY_SIZE(tegu_modes);
}

static const struct drm_panel_funcs tegu_panel_funcs = {
	.prepare = tegu_panel_prepare,
	.unprepare = tegu_panel_unprepare,
	.enable = tegu_panel_enable,
	.disable = tegu_panel_disable,
	.get_modes = tegu_panel_get_modes,
};

/*
 * With the panel on, only the refresh rate is new. If not, enabling it will do
 * the rest.
 */
static void tegu_refresh_mode_set(struct drm_bridge *bridge,
				  const struct drm_display_mode *mode,
				  const struct drm_display_mode *adjusted)
{
	struct tegu_refresh *refresh =
		container_of(bridge, struct tegu_refresh, bridge);
	struct tegu_panel *ctx = refresh->ctx;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);

	ctx->hz = drm_mode_vrefresh(adjusted);
	if (ctx->enabled)
		tegu_send_refresh(&dsi_ctx, ctx->hz);
}

static const struct drm_bridge_funcs tegu_refresh_funcs = {
	.mode_set = tegu_refresh_mode_set,
};

/*
 * Up to a level of 3628 the panel gives 1200 nits. The levels above are its
 * high brightness range, up to 1800 nits, and need nothing but the level.
 * Compositors use it to make room for the highlights of HDR content.
 */
#define TEGU_BRIGHTNESS_MAX		3939
#define TEGU_BRIGHTNESS_DEFAULT		1829

static int tegu_bl_update_status(struct backlight_device *bl)
{
	struct tegu_panel *ctx = bl_get_data(bl);

	guard(mutex)(&ctx->lock);

	if (!ctx->enabled)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi,
							 backlight_get_brightness(bl));
}

static const struct backlight_ops tegu_bl_ops = {
	.update_status = tegu_bl_update_status,
};

static int tegu_panel_backlight_init(struct tegu_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = TEGU_BRIGHTNESS_DEFAULT,
		.max_brightness = TEGU_BRIGHTNESS_MAX,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &tegu_bl_ops, &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);

	ctx->panel.backlight = bl;

	return 0;
}

static int tegu_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct tegu_refresh *refresh;
	struct gpio_desc *vddd_gpio;
	struct tegu_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct tegu_panel, panel,
				   &tegu_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	ctx->hz = 60;
	mipi_dsi_set_drvdata(dsi, ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(tegu_supplies),
					    tegu_supplies, &ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	/* high for the normal VDDD voltage, low for the one of low-power mode */
	vddd_gpio = devm_gpiod_get_optional(dev, "vddd", GPIOD_OUT_HIGH);
	if (IS_ERR(vddd_gpio))
		return dev_err_probe(dev, PTR_ERR(vddd_gpio),
				     "failed to get vddd gpio\n");

	/* out of reset, as the bootloader leaves the panel on */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->hs_rate = 1102000000;
	dsi->dsc = (struct drm_dsc_config *)&tegu_dsc;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	/* before drm_panel_add(), which puts a bridge under the same node */
	refresh = devm_drm_bridge_alloc(dev, struct tegu_refresh, bridge,
					&tegu_refresh_funcs);
	if (IS_ERR(refresh))
		return PTR_ERR(refresh);

	refresh->ctx = ctx;
	refresh->bridge.of_node = dev->of_node;
	ret = devm_drm_bridge_add(dev, &refresh->bridge);
	if (ret)
		return ret;

	ret = tegu_panel_backlight_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void tegu_panel_remove(struct mipi_dsi_device *dsi)
{
	struct tegu_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id tegu_panel_of_match[] = {
	{ .compatible = "google,gs-tg4c" },
	{ }
};
MODULE_DEVICE_TABLE(of, tegu_panel_of_match);

static struct mipi_dsi_driver tegu_panel_driver = {
	.probe = tegu_panel_probe,
	.remove = tegu_panel_remove,
	.driver = {
		.name = "panel-google-tegu",
		.of_match_table = tegu_panel_of_match,
	},
};
module_mipi_dsi_driver(tegu_panel_driver);

MODULE_DESCRIPTION("Google tegu (Pixel 9a) TG4C MIPI-DSI panel driver");
MODULE_LICENSE("GPL");
