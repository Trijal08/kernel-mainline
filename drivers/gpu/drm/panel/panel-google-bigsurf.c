// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Bigsurf MIPI-DSI panel of the Pixel 8 (shiba)
 *
 * The command sequences are from Google's panel-google-bigsurf driver,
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
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/* The levels above are the high brightness mode, which is not supported yet */
#define BIGSURF_BRIGHTNESS_MAX		3574
#define BIGSURF_BRIGHTNESS_DEFAULT	1966

/* The bright spot (local high brightness mode) for the fingerprint sensor */
#define BIGSURF_SPOT_MAX_MS		3000
#define BIGSURF_SPOT_RETRY_MS		100
#define BIGSURF_SPOT_GIVE_UP_MS		500	/* since the first failed off */
/* Dark after each light: twice as long as it was lit, but at least this */
#define BIGSURF_SPOT_PAUSE_MS		250
#define BIGSURF_SPOT_RISE_US		40000	/* about 5 frames at 120 Hz */

struct bigsurf_panel {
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
	ktime_t spot_start;
	ktime_t spot_give_up;	/* 0 if no off has failed */
	ktime_t spot_pause_end;
	struct delayed_work spot_off;
};

/* For the host to find by our node, and change the refresh rate through */
struct bigsurf_refresh {
	struct drm_bridge bridge;
	struct bigsurf_panel *priv;
};

static const struct regulator_bulk_data bigsurf_supplies[] = {
	{ .supply = "vddi" },
	{ .supply = "vci" },
	{ .supply = "vddd" },
};

static const struct drm_dsc_config bigsurf_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_count = 2,
	.slice_width = 540,
	.slice_height = 30,
	.pic_width = 1080,
	.pic_height = 2400,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 549,
	.block_pred_enable = true,
	.first_line_bpg_offset = 13,
	.initial_offset = 6144,
	.rc_buf_thresh = {
		14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 4, 10, 54 }, { 5, 10, 54 }, { 5, 11, 54 },
		{ 5, 11, 52 }, { 8, 12, 52 }, { 12, 13, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 709,
	.nfl_bpg_offset = 919,
	.slice_bpg_offset = 868,
	.final_offset = 4336,
	.slice_chunk_size = 540,
	.dsc_version_minor = 1,
	.dsc_version_major = 1,
};

#define BIGSURF_MODE(_hz) {						\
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
static const struct drm_display_mode bigsurf_modes[] = {
	BIGSURF_MODE(60),
	BIGSURF_MODE(120),
};

/*
 * A DSI panel has no EDID, but userspace looks there for what a display can do.
 * This one has the modes above, the primaries of P3 as on the other panel of
 * this phone, and the luminance that Google's driver gives for HDR10: 1000 nits,
 * down to 0.0005. It claims PQ and BT.2020, which are the display controller's
 * to convert.
 */
static const u8 bigsurf_edid[] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x1c, 0xec, 0x33, 0x42, 0x00, 0x00, 0x00, 0x00,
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
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x04,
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

static struct bigsurf_panel *to_bigsurf_panel(struct drm_panel *panel)
{
	return container_of(panel, struct bigsurf_panel, panel);
}

static int bigsurf_vrefresh(struct bigsurf_panel *priv)
{
	struct drm_connector *connector = priv->connector;

	if (connector && connector->state && connector->state->crtc)
		return drm_mode_vrefresh(&connector->state->crtc->state->mode);

	return 60;
}

/*
 * For panels from mass production. The ones before need more settings, here and
 * for the bright spot with each brightness, so on them the spot may look wrong.
 * The revision is not checked.
 */
static void bigsurf_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x1b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x18);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x1c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x2c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x3c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x03,
				     0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x4c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x0b,
				     0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x5c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x6c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x7c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x8c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x9c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x11, 0x11, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0xa4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0xa8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0xb0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x41, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x08);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbb, 0x01, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x18);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbb, 0x01, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x1c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbb, 0x01, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbe, 0x47);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x18);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xd8, 0x38);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc3, 0x00, 0x06, 0x20, 0x0c, 0xff,
				     0x00, 0x06, 0x20, 0x0c, 0xff, 0x00, 0x04,
				     0x63, 0x0c, 0x05, 0xd9, 0x10, 0x04, 0x63,
				     0x0c, 0x05, 0xd9, 0x10, 0x04, 0x63, 0x0c,
				     0x05, 0xd9, 0x10, 0x04, 0x63, 0x0c, 0x05,
				     0xd9, 0x10, 0x04, 0x63, 0x0c, 0x05, 0xd9,
				     0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc5, 0x15, 0x15, 0x15, 0xdd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xe3, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb3, 0x00, 0x00, 0x00, 0x00, 0x60,
				     0x10, 0x70, 0x40, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x60, 0x10, 0x70, 0x40, 0x60, 0x10,
				     0x70, 0x40, 0x60, 0x10, 0x70, 0x40, 0x60,
				     0x10, 0x70, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc7, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbb, 0xb3, 0x07, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc9, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xca, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcc, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x19);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x1a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf4, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x2d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0x44);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf8, 0x01, 0x7b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x2d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf8, 0x01, 0x1d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfe, 0x3c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf9, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x1e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x84);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf5, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0xaa, 0x55, 0xa5, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x09);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0xaa, 0x55, 0xa5, 0x83);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x12);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfe, 0x41);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0xa8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x11, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0xaa, 0x55, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2f, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6d, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_SCANLINE, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON, 0x00, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5a, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x00,
				     0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x00,
				     0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_GAMMA_CURVE, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x81, 0x01, 0x19);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x88, 0x01, 0x02, 0x1c, 0x06, 0xe2,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x90, 0x03, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x91, 0x89, 0x28, 0x00, 0x1e, 0xd2,
				     0x00, 0x02, 0x25, 0x02, 0xc5, 0x00, 0x07,
				     0x03, 0x97, 0x03, 0x64, 0x10, 0xf0);
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);
}

/*
 * Google's driver sends the change from 60 to 120 Hz while the tearing effect
 * signal is high, to avoid a flicker. This one does not wait for that.
 */
static void bigsurf_set_refresh(struct mipi_dsi_multi_context *ctx, int hz)
{
	if (hz == 120) {
		mipi_dsi_dcs_write_seq_multi(ctx, 0x2f, 0x00);
		mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_GAMMA_CURVE, 0x00);
	} else {
		mipi_dsi_dcs_write_seq_multi(ctx, 0x2f, 0x30);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
		mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0xb0);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x41);
	}
}

static int bigsurf_run_at(struct bigsurf_panel *priv, int hz)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	bigsurf_set_refresh(&ctx, hz);
	priv->panel_hz = ctx.accum_err ? 0 : hz;

	return ctx.accum_err;
}

static void bigsurf_init_dimming(struct mipi_dsi_multi_context *ctx)
{
	/* Dim over 32 frames */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb2, 0x19);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb2, 0x20, 0x20);
}

/* The rest of the picture has a brightness of its own while the spot is lit */
static void bigsurf_set_background(struct mipi_dsi_multi_context *ctx, u16 level)
{
	u8 hi = level * 4 >> 8, lo = level * 4 & 0xff;

	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x4c);
	mipi_dsi_dcs_write_var_seq_multi(ctx, 0xdf, hi, lo, hi, lo, hi, lo);
}

/*
 * Android lights the spot at the full refresh rate only, and so does this. The
 * time limit starts with the light and asking again does not extend it.
 *
 * The colour is not set, as the panel is assumed to load that of the factory by
 * itself after a reset. This is not tested. Google's driver reads it once (page 2,
 * 0xd0, 6 bytes) and writes it each time before the light.
 */
static int bigsurf_spot_on(struct bigsurf_panel *priv)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };
	int ret;

	lockdep_assert_held(&priv->lock);

	if (priv->spot)
		return priv->spot_ok ? 0 : -EIO;
	if (!priv->enabled)
		return -EBUSY;
	if (ktime_before(ktime_get(), priv->spot_pause_end))
		return -EAGAIN;

	/*
	 * The spot needs the full rate. The panel shows the picture from its
	 * own memory, so this does not matter to the display controller.
	 */
	if (priv->panel_hz != 120) {
		ret = bigsurf_run_at(priv, 120);
		if (ret)
			return ret;
		msleep(20);	/* one frame at 60 Hz */
	}

	/* First, so that nothing that fails below leaves it on */
	priv->spot = true;
	priv->spot_start = ktime_get();
	priv->spot_give_up = 0;
	schedule_delayed_work(&priv->spot_off,
			      msecs_to_jiffies(BIGSURF_SPOT_MAX_MS));

	mipi_dsi_dcs_write_seq_multi(&ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xc0, 0x75);
	bigsurf_set_background(&ctx,
			       backlight_get_brightness(priv->panel.backlight));
	mipi_dsi_dcs_write_seq_multi(&ctx, 0x87, 0x05);
	priv->spot_ok = !ctx.accum_err;
	if (ctx.accum_err)
		mod_delayed_work(system_percpu_wq, &priv->spot_off, 0);

	return ctx.accum_err;
}

static void bigsurf_spot_ended(struct bigsurf_panel *priv)
{
	ktime_t now = ktime_get();
	s64 lit_ms = ktime_ms_delta(now, priv->spot_start);

	priv->spot = false;
	priv->spot_ok = false;
	priv->spot_pause_end =
		ktime_add_ms(now, max(2 * lit_ms, BIGSURF_SPOT_PAUSE_MS));
	cancel_delayed_work(&priv->spot_off);
}

/*
 * If the panel does not listen, a reset makes it dark. It stays so until it is
 * enabled from the start. The display controller may do that by itself, when it
 * misses the frame of a later commit. Without one, the display has to be turned
 * off and on. From here it would need the modeset locks, which come before ours.
 */
static int bigsurf_spot_off(struct bigsurf_panel *priv)
{
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	lockdep_assert_held(&priv->lock);

	if (!priv->spot)
		return 0;

	priv->spot_ok = false;
	mipi_dsi_dcs_write_seq_multi(&ctx, 0x87, 0x00);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0x2f, 0x00);
	if (!ctx.accum_err) {
		bigsurf_spot_ended(priv);
		if (priv->panel_hz != priv->hz)
			bigsurf_run_at(priv, priv->hz);
		return 0;
	}

	if (!priv->spot_give_up)
		priv->spot_give_up = ktime_add_ms(ktime_get(),
						  BIGSURF_SPOT_GIVE_UP_MS);
	if (ktime_before(ktime_get(), priv->spot_give_up)) {
		mod_delayed_work(system_percpu_wq, &priv->spot_off,
				 msecs_to_jiffies(BIGSURF_SPOT_RETRY_MS));
	} else {
		dev_err(&priv->dsi->dev,
			"The bright spot stays on, so the panel is reset. If it stays dark, turn the display off and on\n");
		gpiod_set_value_cansleep(priv->reset_gpio, 1);
		priv->enabled = false;
		bigsurf_spot_ended(priv);
	}

	return ctx.accum_err;
}

static void bigsurf_spot_off_work(struct work_struct *work)
{
	struct bigsurf_panel *priv =
		container_of(work, struct bigsurf_panel, spot_off.work);

	guard(mutex)(&priv->lock);
	bigsurf_spot_off(priv);
}

static ssize_t lhbm_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct bigsurf_panel *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(priv->spot));
}

/*
 * Turning the spot on returns when it has its full brightness, and fails if it
 * went off before that.
 */
static ssize_t lhbm_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct bigsurf_panel *priv = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	scoped_guard(mutex, &priv->lock)
		ret = on ? bigsurf_spot_on(priv) : bigsurf_spot_off(priv);
	if (ret)
		return ret;
	if (!on)
		return count;

	fsleep(BIGSURF_SPOT_RISE_US);

	guard(mutex)(&priv->lock);

	if (!priv->spot_ok)
		return -EIO;

	return count;
}
static DEVICE_ATTR_RW(lhbm);

static struct attribute *bigsurf_attrs[] = {
	&dev_attr_lhbm.attr,
	NULL
};
ATTRIBUTE_GROUPS(bigsurf);

static int bigsurf_prepare(struct drm_panel *panel)
{
	struct bigsurf_panel *priv = to_bigsurf_panel(panel);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(bigsurf_supplies), priv->supplies);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	gpiod_set_value_cansleep(priv->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	msleep(20);

	return 0;
}

static int bigsurf_unprepare(struct drm_panel *panel)
{
	struct bigsurf_panel *priv = to_bigsurf_panel(panel);

	gpiod_set_value_cansleep(priv->reset_gpio, 1);

	return regulator_bulk_disable(ARRAY_SIZE(bigsurf_supplies), priv->supplies);
}

static int bigsurf_enable(struct drm_panel *panel)
{
	struct bigsurf_panel *priv = to_bigsurf_panel(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	guard(mutex)(&priv->lock);

	bigsurf_init(&ctx);
	priv->hz = bigsurf_vrefresh(priv);
	bigsurf_set_refresh(&ctx, priv->hz);
	bigsurf_init_dimming(&ctx);
	mipi_dsi_dcs_set_display_on_multi(&ctx);
	priv->panel_hz = ctx.accum_err ? 0 : priv->hz;
	priv->enabled = !ctx.accum_err;

	return ctx.accum_err;
}

static int bigsurf_disable(struct drm_panel *panel)
{
	struct bigsurf_panel *priv = to_bigsurf_panel(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };

	guard(mutex)(&priv->lock);

	bigsurf_spot_off(priv);
	/* In reset already */
	if (!priv->enabled)
		return 0;

	/* Whatever came of that, the panel goes to sleep and is reset */
	if (priv->spot)
		bigsurf_spot_ended(priv);

	priv->enabled = false;
	mipi_dsi_dcs_set_display_off_multi(&ctx);
	mipi_dsi_msleep(&ctx, 100);
	mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);

	/* After an error here, drm_panel would not enable the panel again */
	return 0;
}

static int bigsurf_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct bigsurf_panel *priv = to_bigsurf_panel(panel);
	const struct drm_edid *drm_edid;
	unsigned int i;

	priv->connector = connector;

	drm_edid = drm_edid_alloc(bigsurf_edid, sizeof(bigsurf_edid));
	drm_edid_connector_update(connector, drm_edid);
	drm_edid_free(drm_edid);

	for (i = 0; i < ARRAY_SIZE(bigsurf_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &bigsurf_modes[i]);
		if (!mode)
			return i;

		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.bpc = 8;
	connector->display_info.width_mm = bigsurf_modes[0].width_mm;
	connector->display_info.height_mm = bigsurf_modes[0].height_mm;

	return i;
}

/*
 * With the panel on, only the refresh rate is new. If it is off, enabling it
 * will do the rest.
 */
static void bigsurf_refresh_mode_set(struct drm_bridge *bridge,
				     const struct drm_display_mode *mode,
				     const struct drm_display_mode *adjusted)
{
	struct bigsurf_panel *priv =
		container_of(bridge, struct bigsurf_refresh, bridge)->priv;

	guard(mutex)(&priv->lock);

	priv->hz = drm_mode_vrefresh(adjusted);
	/* Enabling the panel does it, or turning the spot off */
	if (priv->enabled && !priv->spot)
		bigsurf_run_at(priv, priv->hz);
}

static const struct drm_bridge_funcs bigsurf_refresh_funcs = {
	.mode_set = bigsurf_refresh_mode_set,
};

static const struct drm_panel_funcs bigsurf_panel_funcs = {
	.prepare = bigsurf_prepare,
	.enable = bigsurf_enable,
	.disable = bigsurf_disable,
	.unprepare = bigsurf_unprepare,
	.get_modes = bigsurf_get_modes,
};

static int bigsurf_bl_update_status(struct backlight_device *bl)
{
	struct bigsurf_panel *priv = bl_get_data(bl);
	struct mipi_dsi_multi_context ctx = { .dsi = priv->dsi };
	u16 level = backlight_get_brightness(bl);

	guard(mutex)(&priv->lock);

	/* Enabling the panel sends it */
	if (!priv->enabled)
		return 0;

	if (priv->spot && level)
		bigsurf_set_background(&ctx, level);
	if (ctx.accum_err)
		return ctx.accum_err;

	return mipi_dsi_dcs_set_display_brightness_large(priv->dsi, level);
}

static const struct backlight_ops bigsurf_bl_ops = {
	.update_status = bigsurf_bl_update_status,
};

static int bigsurf_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = BIGSURF_BRIGHTNESS_DEFAULT,
		.max_brightness = BIGSURF_BRIGHTNESS_MAX,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &dsi->dev;
	struct bigsurf_refresh *refresh;
	struct bigsurf_panel *priv;
	int ret;

	priv = devm_drm_panel_alloc(dev, struct bigsurf_panel, panel,
				    &bigsurf_panel_funcs,
				    DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(priv))
		return PTR_ERR(priv);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(bigsurf_supplies),
					    bigsurf_supplies, &priv->supplies);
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
	dsi->dsc = (struct drm_dsc_config *)&bigsurf_dsc;

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &priv->spot_off,
					   bigsurf_spot_off_work);
	if (ret)
		return ret;

	refresh = devm_drm_bridge_alloc(dev, struct bigsurf_refresh, bridge,
					&bigsurf_refresh_funcs);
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
					       &bigsurf_bl_ops, &props);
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

static void bigsurf_remove(struct mipi_dsi_device *dsi)
{
	struct bigsurf_panel *priv = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&priv->panel);
}

static const struct of_device_id bigsurf_of_match[] = {
	{ .compatible = "google,bigsurf" },
	{ }
};
MODULE_DEVICE_TABLE(of, bigsurf_of_match);

static struct mipi_dsi_driver bigsurf_driver = {
	.probe = bigsurf_probe,
	.remove = bigsurf_remove,
	.driver = {
		.name = "panel-google-bigsurf",
		.of_match_table = bigsurf_of_match,
		.dev_groups = bigsurf_groups,
	},
};
module_mipi_dsi_driver(bigsurf_driver);

MODULE_DESCRIPTION("Google Bigsurf MIPI-DSI panel driver");
MODULE_LICENSE("GPL");
