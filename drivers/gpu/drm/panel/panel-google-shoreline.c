// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Shoreline MIPI-DSI panel of the Pixel 8 (shiba)
 *
 * The command sequences are from Google's panel-google-shoreline driver,
 * Copyright (c) 2022 Google LLC
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * From 2 to 1000 nits. Below nothing can be read, and the levels above are the
 * high brightness mode, which is not supported yet.
 */
#define SHORELINE_LEVEL_MIN		209
#define SHORELINE_LEVEL_MAX		3514
#define SHORELINE_LEVEL_DEFAULT		1431

/* The bright spot (local high brightness mode) for the fingerprint sensor */
#define SHORELINE_SPOT_MAX_MS		3000
#define SHORELINE_SPOT_RETRY_MS		100
#define SHORELINE_SPOT_GIVE_UP_MS	500	/* since the first failed off */
/* Dark after each light: twice as long as it was lit, but at least this */
#define SHORELINE_SPOT_PAUSE_MS		250
#define SHORELINE_SPOT_RISE_US		32000	/* about 4 frames at 120 Hz */
#define SHORELINE_SPOT_GAMMA_LEN	5

struct shoreline_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	/* Protects what follows, and keeps the command sequences apart */
	struct mutex lock;
	bool enabled;
	int hz;			/* of the mode */
	int panel_hz;		/* what the panel runs at, 0 after an error */
	bool spot;		/* may be lit */
	bool spot_ok;		/* is lit, and is not to go off yet */
	bool spot_ready;	/* has its colour since the last reset */
	bool spot_gamma_tried;
	bool spot_gamma_valid;
	u8 spot_gamma[SHORELINE_SPOT_GAMMA_LEN];
	ktime_t spot_start;
	ktime_t spot_give_up;	/* 0 if no off has failed */
	ktime_t spot_pause_end;
	struct delayed_work spot_off;
};

/* For the host to find by our node, and change the refresh rate through */
struct shoreline_refresh {
	struct drm_bridge bridge;
	struct shoreline_panel *priv;
};

static const struct regulator_bulk_data shoreline_supplies[] = {
	{ .supply = "vddi" },
	{ .supply = "vci" },
	{ .supply = "vddd" },
};

static const struct drm_dsc_config shoreline_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_count = 2,
	.slice_width = 540,
	.slice_height = 48,
	.pic_width = 1080,
	.pic_height = 2400,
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
		14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 1190,
	.nfl_bpg_offset = 523,
	.slice_bpg_offset = 543,
	.final_offset = 4336,
	.slice_chunk_size = 540,
	.dsc_version_minor = 1,
	.dsc_version_major = 1,
};

#define SHORELINE_MODE(_hz) {						\
	.clock = (1080 + 32 + 12 + 26) * (2400 + 12 + 4 + 26) *		\
		 (_hz) / 1000,						\
	.hdisplay = 1080,						\
	.hsync_start = 1080 + 32,					\
	.hsync_end = 1080 + 32 + 12,					\
	.htotal = 1080 + 32 + 12 + 26,					\
	.vdisplay = 2400,						\
	.vsync_start = 2400 + 12,					\
	.vsync_end = 2400 + 12 + 4,					\
	.vtotal = 2400 + 12 + 4 + 26,					\
	.width_mm = 64,							\
	.height_mm = 143,						\
	.type = DRM_MODE_TYPE_DRIVER,					\
}

/* The bootloader leaves the panel at 60 Hz */
static const struct drm_display_mode shoreline_modes[] = {
	SHORELINE_MODE(60),
	SHORELINE_MODE(120),
};

/*
 * A DSI panel has no EDID, but userspace looks there for what a display can do.
 * This one has the modes above, the primaries of P3, and the luminance that
 * Google's driver gives for HDR10: 1000 nits, down to 0.0005. It claims PQ and
 * BT.2020, which are the display controller's to convert.
 */
static const u8 shoreline_edid[] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x1c, 0xec, 0x33, 0x53, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x21, 0x01, 0x04, 0xa0, 0x06, 0x0e, 0x78,
	0x02, 0x0f, 0x91, 0xae, 0x52, 0x43, 0xb0, 0x26,
	0x0f, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0xa4, 0x83,
	0x38, 0x46, 0x40, 0x60, 0x2a, 0x90, 0x20, 0x0c,
	0xc4, 0x00, 0x40, 0x8f, 0x00, 0x00, 0x00, 0x1e,
	0xd2, 0x41, 0x38, 0x46, 0x40, 0x60, 0x2a, 0x90,
	0x20, 0x0c, 0xc4, 0x00, 0x40, 0x8f, 0x00, 0x00,
	0x00, 0x1e, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x50,
	0x69, 0x78, 0x65, 0x6c, 0x20, 0x38, 0x0a, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xf3,
	0x02, 0x03, 0x0f, 0x00, 0xe3, 0x05, 0x80, 0x00,
	0xe6, 0x06, 0x05, 0x01, 0x8a, 0x8a, 0x02, 0x00,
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
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7c,
};

static struct shoreline_panel *to_shoreline_panel(struct drm_panel *panel)
{
	return container_of(panel, struct shoreline_panel, panel);
}

static int shoreline_vrefresh(struct shoreline_panel *priv)
{
	struct drm_connector *connector = priv->connector;

	if (connector && connector->state && connector->state->crtc)
		return drm_mode_vrefresh(&connector->state->crtc->state->mode);

	return 60;
}

static void shoreline_init(struct mipi_dsi_multi_context *ctx)
{
	struct drm_dsc_picture_parameter_set pps;

	drm_dsc_pps_payload_pack(&pps, &shoreline_dsc);
	mipi_dsi_compression_mode_multi(ctx, true);
	mipi_dsi_picture_parameter_set_multi(ctx, &pps);

	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 5);

	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a);
	/* The compression mode packet does not turn the decoder on */
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9d, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x0b, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x0c, 0x00, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x1f, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0xff);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x22, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0xc2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x8c, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0xba);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x01, 0xbd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x81, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x2f, 0xbd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x82, 0xbd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x0f);
	mipi_dsi_msleep(ctx, 115);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x00,
				     0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x00,
				     0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x36, 0xc5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc5, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x3e, 0xc5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc5, 0x98, 0x62);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x46, 0xc5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc5, 0x98, 0x62);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x09, 0x6d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6d, 0xc6, 0xe3, 0x65);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
}

/* Close the registers that 0xf0 0x5a 0x5a opened, also after an error */
static void shoreline_lock_regs(struct mipi_dsi_multi_context *ctx)
{
	struct mipi_dsi_multi_context lock = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&lock, 0xf0, 0xa5, 0xa5);
	if (!ctx->accum_err)
		ctx->accum_err = lock.accum_err;
}

static void shoreline_set_refresh(struct mipi_dsi_multi_context *ctx, int hz)
{
	bool fast = hz == 120;

	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0x60, fast ? 0x00 : 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x0f);

	/* The source and the width of the tearing effect signal */
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0xb9, fast ? 0x31 : 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x10, 0xb9);
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0xb9, fast ? 0x00 : 0x09,
					 fast ? 0x44 : 0x74, 0x00, 0x0c);

	/*
	 * And the ones of its second output. The light sensor below the panel
	 * uses it to measure while the pixels are dark.
	 */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x01, 0xb9);
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0xb9, fast ? 0x31 : 0x04);
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0xb0, 0x00, fast ? 0x26 : 0x1a,
					 0xb9);
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0xb9, fast ? 0x09 : 0x00,
					 fast ? 0x60 : 0x0f, 0x00,
					 fast ? 0x30 : 0x2f);
	shoreline_lock_regs(ctx);
}

static int shoreline_run_at(struct shoreline_panel *priv, int hz)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	shoreline_set_refresh(&ctx, hz);
	priv->panel_hz = ctx.accum_err ? 0 : hz;

	return ctx.accum_err;
}

/* Read once only, as a read that fails can upset the link */
static void shoreline_read_spot_gamma(struct shoreline_panel *priv,
				      struct mipi_dsi_multi_context *ctx)
{
	struct device *dev = &priv->dsi->dev;
	ssize_t ret;

	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x22, 0xd8);
	if (ctx->accum_err)
		return;

	priv->spot_gamma_tried = true;
	ret = mipi_dsi_dcs_read(priv->dsi, 0xd8, priv->spot_gamma,
				sizeof(priv->spot_gamma));
	priv->spot_gamma_valid = ret == sizeof(priv->spot_gamma);
	if (priv->spot_gamma_valid)
		dev_dbg(dev, "Spot colour %5ph\n", priv->spot_gamma);
	else
		dev_warn(dev, "No bright spot: %zd\n", ret);
}

/*
 * The colour of the spot was measured in the factory for each panel. It is kept
 * apart from the register in use, which a reset clears.
 */
static void shoreline_init_spot(struct shoreline_panel *priv)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };
	const u8 *g = priv->spot_gamma;

	mipi_dsi_dcs_write_seq_multi(&ctx, 0xf0, 0x5a, 0x5a);
	if (!priv->spot_gamma_tried)
		shoreline_read_spot_gamma(priv, &ctx);
	if (priv->spot_gamma_valid) {
		mipi_dsi_dcs_write_seq_multi(&ctx, 0xb0, 0x03, 0xd7, 0x66);
		mipi_dsi_dcs_write_var_seq_multi(&ctx, 0x66, g[0], g[1], g[2],
						 g[3], g[4]);
	}
	shoreline_lock_regs(&ctx);

	priv->spot_ready = priv->spot_gamma_valid && !ctx.accum_err;
}

/*
 * Android lights the spot at the full refresh rate only, and so does this. The
 * time limit starts with the light and asking again does not extend it.
 */
static int shoreline_spot_on(struct shoreline_panel *priv)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };
	int ret;

	lockdep_assert_held(&priv->lock);

	if (priv->spot)
		return priv->spot_ok ? 0 : -EIO;
	if (!priv->enabled)
		return -EBUSY;
	if (!priv->spot_ready)
		return -EOPNOTSUPP;
	if (ktime_before(ktime_get(), priv->spot_pause_end))
		return -EAGAIN;

	/*
	 * The spot needs the full rate. The panel shows the picture from its
	 * own memory, so this does not matter to the display controller.
	 */
	if (priv->panel_hz != 120) {
		ret = shoreline_run_at(priv, 120);
		if (ret)
			return ret;
		msleep(20);	/* one frame at 60 Hz */
	}

	/* First, so that nothing that fails below leaves it on */
	priv->spot = true;
	priv->spot_start = ktime_get();
	priv->spot_give_up = 0;
	schedule_delayed_work(&priv->spot_off,
			      msecs_to_jiffies(SHORELINE_SPOT_MAX_MS));

	mipi_dsi_dcs_write_seq_multi(&ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x30);
	priv->spot_ok = !ctx.accum_err;
	if (ctx.accum_err)
		mod_delayed_work(system_percpu_wq, &priv->spot_off, 0);

	return ctx.accum_err;
}

static void shoreline_spot_ended(struct shoreline_panel *priv)
{
	ktime_t now = ktime_get();
	s64 lit_ms = ktime_ms_delta(now, priv->spot_start);

	priv->spot = false;
	priv->spot_ok = false;
	priv->spot_pause_end =
		ktime_add_ms(now, max(2 * lit_ms, SHORELINE_SPOT_PAUSE_MS));
	cancel_delayed_work(&priv->spot_off);
}

/*
 * If the panel does not listen, a reset makes it dark. It stays so until it is
 * enabled from the start. The display controller may do that by itself, when it
 * misses the frame of a later commit. Without one, the display has to be turned
 * off and on. From here it would need the modeset locks, which come before ours.
 */
static int shoreline_spot_off(struct shoreline_panel *priv)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	lockdep_assert_held(&priv->lock);

	if (!priv->spot)
		return 0;

	priv->spot_ok = false;
	mipi_dsi_dcs_write_seq_multi(&ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	if (!ctx.accum_err) {
		shoreline_spot_ended(priv);
		if (priv->panel_hz != priv->hz)
			shoreline_run_at(priv, priv->hz);
		return 0;
	}

	if (!priv->spot_give_up)
		priv->spot_give_up = ktime_add_ms(ktime_get(),
						  SHORELINE_SPOT_GIVE_UP_MS);
	if (ktime_before(ktime_get(), priv->spot_give_up)) {
		mod_delayed_work(system_percpu_wq, &priv->spot_off,
				 msecs_to_jiffies(SHORELINE_SPOT_RETRY_MS));
	} else {
		dev_err(&priv->dsi->dev,
			"The bright spot stays on, so the panel is reset. If it stays dark, turn the display off and on\n");
		gpiod_set_value_cansleep(priv->reset_gpio, 1);
		priv->enabled = false;
		shoreline_spot_ended(priv);
	}

	return ctx.accum_err;
}

static void shoreline_spot_off_work(struct work_struct *work)
{
	struct shoreline_panel *priv =
		container_of(work, struct shoreline_panel, spot_off.work);

	guard(mutex)(&priv->lock);
	shoreline_spot_off(priv);
}

static ssize_t lhbm_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct shoreline_panel *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(priv->spot));
}

/*
 * Turning the spot on returns when it has its full brightness, and fails if it
 * went off before that.
 */
static ssize_t lhbm_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct shoreline_panel *priv = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	scoped_guard(mutex, &priv->lock)
		ret = on ? shoreline_spot_on(priv) : shoreline_spot_off(priv);
	if (ret)
		return ret;
	if (!on)
		return count;

	fsleep(SHORELINE_SPOT_RISE_US);

	guard(mutex)(&priv->lock);

	if (!priv->spot_ok)
		return -EIO;

	return count;
}
static DEVICE_ATTR_RW(lhbm);

static struct attribute *shoreline_attrs[] = {
	&dev_attr_lhbm.attr,
	NULL
};
ATTRIBUTE_GROUPS(shoreline);

static int shoreline_prepare(struct drm_panel *panel)
{
	struct shoreline_panel *priv = to_shoreline_panel(panel);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(shoreline_supplies), priv->supplies);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	gpiod_set_value_cansleep(priv->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	msleep(20);

	return 0;
}

static int shoreline_unprepare(struct drm_panel *panel)
{
	struct shoreline_panel *priv = to_shoreline_panel(panel);

	gpiod_set_value_cansleep(priv->reset_gpio, 1);

	return regulator_bulk_disable(ARRAY_SIZE(shoreline_supplies), priv->supplies);
}

static int shoreline_enable(struct drm_panel *panel)
{
	struct shoreline_panel *priv = to_shoreline_panel(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	guard(mutex)(&priv->lock);

	shoreline_init(&ctx);
	priv->hz = shoreline_vrefresh(priv);
	shoreline_set_refresh(&ctx, priv->hz);
	priv->panel_hz = ctx.accum_err ? 0 : priv->hz;
	if (!ctx.accum_err)
		shoreline_init_spot(priv);
	mipi_dsi_dcs_set_display_on_multi(&ctx);
	priv->enabled = !ctx.accum_err;

	return ctx.accum_err;
}

static int shoreline_disable(struct drm_panel *panel)
{
	struct shoreline_panel *priv = to_shoreline_panel(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	guard(mutex)(&priv->lock);

	shoreline_spot_off(priv);
	/* In reset already */
	if (!priv->enabled)
		return 0;

	/* Whatever came of that, the panel goes to sleep and is reset */
	if (priv->spot)
		shoreline_spot_ended(priv);

	priv->enabled = false;
	mipi_dsi_dcs_set_display_off_multi(&ctx);
	mipi_dsi_msleep(&ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 100);

	/* After an error here, drm_panel would not enable the panel again */
	return 0;
}

static int shoreline_get_modes(struct drm_panel *panel,
			       struct drm_connector *connector)
{
	struct shoreline_panel *priv = to_shoreline_panel(panel);
	const struct drm_edid *drm_edid;
	unsigned int i;

	priv->connector = connector;

	drm_edid = drm_edid_alloc(shoreline_edid, sizeof(shoreline_edid));
	drm_edid_connector_update(connector, drm_edid);
	drm_edid_free(drm_edid);

	for (i = 0; i < ARRAY_SIZE(shoreline_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &shoreline_modes[i]);
		if (!mode)
			return i;

		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.bpc = 8;
	connector->display_info.width_mm = shoreline_modes[0].width_mm;
	connector->display_info.height_mm = shoreline_modes[0].height_mm;

	return i;
}

/*
 * With the panel on, only the refresh rate is new. If it is off, enabling it
 * will do the rest.
 */
static void shoreline_refresh_mode_set(struct drm_bridge *bridge,
				       const struct drm_display_mode *mode,
				       const struct drm_display_mode *adjusted)
{
	struct shoreline_panel *priv =
		container_of(bridge, struct shoreline_refresh, bridge)->priv;

	guard(mutex)(&priv->lock);

	priv->hz = drm_mode_vrefresh(adjusted);
	/* Enabling the panel does it, or turning the spot off */
	if (priv->enabled && !priv->spot)
		shoreline_run_at(priv, priv->hz);
}

static const struct drm_bridge_funcs shoreline_refresh_funcs = {
	.mode_set = shoreline_refresh_mode_set,
};

static const struct drm_panel_funcs shoreline_panel_funcs = {
	.prepare = shoreline_prepare,
	.enable = shoreline_enable,
	.disable = shoreline_disable,
	.unprepare = shoreline_unprepare,
	.get_modes = shoreline_get_modes,
};

static int shoreline_bl_update_status(struct backlight_device *bl)
{
	struct shoreline_panel *priv = bl_get_data(bl);
	u16 level = 0;

	if (!backlight_is_blank(bl))
		level = SHORELINE_LEVEL_MIN + backlight_get_brightness(bl);

	guard(mutex)(&priv->lock);

	/* Enabling the panel sends it */
	if (!priv->enabled)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(priv->dsi, level);
}

static const struct backlight_ops shoreline_bl_ops = {
	.update_status = shoreline_bl_update_status,
};

static int shoreline_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = SHORELINE_LEVEL_DEFAULT - SHORELINE_LEVEL_MIN,
		.max_brightness = SHORELINE_LEVEL_MAX - SHORELINE_LEVEL_MIN,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &dsi->dev;
	struct shoreline_refresh *refresh;
	struct shoreline_panel *priv;
	int ret;

	priv = devm_drm_panel_alloc(dev, struct shoreline_panel, panel,
				    &shoreline_panel_funcs,
				    DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(priv))
		return PTR_ERR(priv);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(shoreline_supplies),
					    shoreline_supplies, &priv->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get the supplies\n");

	/* Keep the image of the bootloader until the panel is prepared */
	priv->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(priv->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->reset_gpio),
				     "Failed to get the reset GPIO\n");

	priv->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, priv);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->hs_rate = 756000000;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;
	dsi->dsc = (struct drm_dsc_config *)&shoreline_dsc;

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &priv->spot_off,
					   shoreline_spot_off_work);
	if (ret)
		return ret;

	refresh = devm_drm_bridge_alloc(dev, struct shoreline_refresh, bridge,
					&shoreline_refresh_funcs);
	if (IS_ERR(refresh))
		return PTR_ERR(refresh);

	refresh->priv = priv;
	refresh->bridge.of_node = dev->of_node;
	ret = devm_drm_bridge_add(dev, &refresh->bridge);
	if (ret)
		return ret;

	priv->panel.prepare_prev_first = true;
	priv->panel.backlight =
		devm_backlight_device_register(dev, dev_name(dev), dev, priv,
					       &shoreline_bl_ops, &props);
	if (IS_ERR(priv->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(priv->panel.backlight),
				     "Failed to register the backlight\n");

	drm_panel_add(&priv->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&priv->panel);
		return dev_err_probe(dev, ret, "Failed to attach to the host\n");
	}

	return 0;
}

static void shoreline_remove(struct mipi_dsi_device *dsi)
{
	struct shoreline_panel *priv = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&priv->panel);
}

static const struct of_device_id shoreline_of_match[] = {
	{ .compatible = "google,shoreline" },
	{ }
};
MODULE_DEVICE_TABLE(of, shoreline_of_match);

static struct mipi_dsi_driver shoreline_driver = {
	.probe = shoreline_probe,
	.remove = shoreline_remove,
	.driver = {
		.name = "panel-google-shoreline",
		.of_match_table = shoreline_of_match,
		.dev_groups = shoreline_groups,
	},
};
module_mipi_dsi_driver(shoreline_driver);

MODULE_DESCRIPTION("Google Shoreline MIPI-DSI panel driver");
MODULE_LICENSE("GPL");
