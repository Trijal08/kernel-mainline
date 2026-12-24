// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Panel of the Google Pixel 9 Pro XL
 *
 * Copyright (c) Google LLC
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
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

struct komodo_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	/* Used to get the current mode, as in panel-novatek-nt35950.c */
	struct drm_connector *connector;
	struct gpio_desc *reset_gpio;
	/* the panel is in its high brightness mode */
	bool hbm;
	/* guards what follows, and sequences that change the refresh rate */
	struct mutex lock;
	struct delayed_work fade_work;
	bool enabled;
	bool fading;
	bool low_power;
	u16 brightness;
};

/*
 * DSC parameters from the vendor driver. The display controller uses the same.
 */
static const struct drm_dsc_config komodo_wqhd_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 672,
	.slice_height = 34,
	.slice_count = 2,
	.simple_422 = false,
	.pic_width = 1344,
	.pic_height = 2992,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 592,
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
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 9,
	.scale_increment_interval = 932,
	.nfl_bpg_offset = 745,
	.slice_bpg_offset = 616,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 672,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

static const struct drm_dsc_config komodo_fhd_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 504,
	.slice_height = 34,
	.slice_count = 2,
	.simple_422 = false,
	.pic_width = 1008,
	.pic_height = 2244,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 508,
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
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 810,
	.nfl_bpg_offset = 745,
	.slice_bpg_offset = 821,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 504,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

/* User space finds the HDR and color properties of the panel in the EDID */
static const u8 komodo_edid[] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x1c, 0xec, 0x4d, 0x4b, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x22, 0x01, 0x04, 0xa0, 0x07, 0x10, 0x78,
	0x03, 0x0f, 0xb1, 0xb0, 0x50, 0x42, 0xb3, 0x23,
	0x0b, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0xa0, 0xd3,
	0x40, 0x92, 0x50, 0xb0, 0x26, 0xb0, 0x50, 0x18,
	0xc4, 0x00, 0x46, 0x9c, 0x00, 0x00, 0x00, 0x1e,
	0x00, 0x00, 0x00, 0xfc, 0x00, 0x50, 0x69, 0x78,
	0x65, 0x6c, 0x20, 0x39, 0x20, 0x50, 0x72, 0x6f,
	0x58, 0x4c, 0x00, 0x00, 0x00, 0xfd, 0x08, 0x01,
	0x78, 0x03, 0x6d, 0x37, 0x01, 0x0a, 0x20, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xe2,
	0x02, 0x03, 0x0f, 0x00, 0xe3, 0x05, 0x80, 0x00,
	0xe6, 0x06, 0x05, 0x01, 0xab, 0x95, 0x01, 0x00,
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
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x51,
};

/* the rate that frames may come in at if it is variable, and no less */
#define KOMODO_MAX_HZ		120

#define KOMODO_WRCTRLD_BCTRL	0x20
#define KOMODO_WRCTRLD_LOW_POWER	0x04
#define KOMODO_WRCTRLD_FADE	0x08
#define KOMODO_WRCTRLD_HBM	0xc0

/* For the host to find by our node, and change the refresh rate through. */
struct komodo_refresh {
	struct drm_bridge bridge;
	struct komodo_panel *ctx;
};

static inline struct komodo_panel *to_komodo_panel(struct drm_panel *panel)
{
	return container_of(panel, struct komodo_panel, panel);
}

/* A mode, and the DSC parameters and DCS commands that it needs */
struct komodo_mode {
	struct drm_display_mode mode;
	const struct drm_dsc_config *dsc;
	u8 image_conf;		/* DCS 0xC3: image-size select */
	u8 depth_conf;		/* DCS 0xF2: bit-depth select */
	/*
	 * Refresh rate the DDIC may fall back to once the host stops sending
	 * frames, or zero to hold the mode's rate. See komodo_set_refresh().
	 */
	u8 idle_hz;
	/* Low power mode with three brightness levels */
	bool low_power;
};

#define KOMODO_MODE(w, hfp, hsa, hbp, h, vfp, vsa, vbp, hz, flags)	\
	.mode = {							\
		.clock = ((w) + (hfp) + (hsa) + (hbp)) *		\
			 ((h) + (vfp) + (vsa) + (vbp)) * (hz) / 1000,	\
		.hdisplay = (w),					\
		.hsync_start = (w) + (hfp),				\
		.hsync_end = (w) + (hfp) + (hsa),			\
		.htotal = (w) + (hfp) + (hsa) + (hbp),			\
		.vdisplay = (h),					\
		.vsync_start = (h) + (vfp),				\
		.vsync_end = (h) + (vfp) + (vsa),			\
		.vtotal = (h) + (vfp) + (vsa) + (vbp),			\
		.width_mm = 70,						\
		.height_mm = 156,					\
		.type = DRM_MODE_TYPE_DRIVER | (flags),			\
	}

/* The resolution also needs other DSC parameters */
static const struct komodo_mode komodo_modes[] = {
	{
		KOMODO_MODE(1344, 80, 24, 42, 2992, 12, 4, 22,
			    120, DRM_MODE_TYPE_PREFERRED),
		.dsc = &komodo_wqhd_dsc, .image_conf = 0x0C, .depth_conf = 0x01,
		.idle_hz = 1,
	}, {
		KOMODO_MODE(1344, 80, 24, 42, 2992, 12, 4, 22, 60, 0),
		.dsc = &komodo_wqhd_dsc, .image_conf = 0x0C, .depth_conf = 0x01,
		.idle_hz = 1,
	}, {
		KOMODO_MODE(1008, 80, 24, 38, 2244, 12, 4, 20, 120, 0),
		.dsc = &komodo_fhd_dsc, .image_conf = 0x0D, .depth_conf = 0x81,
		.idle_hz = 1,
	}, {
		KOMODO_MODE(1008, 80, 24, 38, 2244, 12, 4, 20, 60, 0),
		.dsc = &komodo_fhd_dsc, .image_conf = 0x0D, .depth_conf = 0x81,
		.idle_hz = 1,
	}, {
		KOMODO_MODE(1344, 80, 24, 42, 2992, 12, 4, 22, 30, 0),
		.dsc = &komodo_wqhd_dsc, .image_conf = 0x0C, .depth_conf = 0x01,
		.idle_hz = 1, .low_power = true,
	}, {
		KOMODO_MODE(1008, 80, 24, 38, 2244, 12, 4, 20, 30, 0),
		.dsc = &komodo_fhd_dsc, .image_conf = 0x0D, .depth_conf = 0x81,
		.idle_hz = 1, .low_power = true,
	},
};

/* Panel is already powered and streaming from the bootloader: keep it as-is. */
static int komodo_panel_noop(struct drm_panel *panel)
{
	return 0;
}

/* vendor gs_panel_reset_helper timing: H 5ms, L 5ms, H 10ms */
static void komodo_reset(struct komodo_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 5100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 5100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 10100);
}

/* Hardware-reset the panel before every power-on (the driver owns the DDIC). */
static int komodo_panel_prepare(struct drm_panel *panel)
{
	struct komodo_panel *ctx = to_komodo_panel(panel);

	if (ctx->reset_gpio)
		komodo_reset(ctx);
	return 0;
}

/* Sleep the panel down; the next enable fully re-initialises it. */
static int komodo_panel_disable(struct drm_panel *panel)
{
	struct komodo_panel *ctx = to_komodo_panel(panel);

	scoped_guard(mutex, &ctx->lock)
		ctx->enabled = false;
	cancel_delayed_work_sync(&ctx->fade_work);

	mipi_dsi_dcs_set_display_off(ctx->dsi);
	mipi_dsi_dcs_enter_sleep_mode(ctx->dsi);
	return 0;
}

/* Send a DCS command with inline bytes (cmd + params) to the panel. */
#define km4_feat(dsi, seq...)                                                  \
	mipi_dsi_dcs_write_buffer((dsi), (const u8[]){ seq },                  \
				  sizeof((const u8[]){ seq }))

static const struct komodo_mode *komodo_cur_mode(struct komodo_panel *ctx);
static void komodo_enter_low_power(struct komodo_panel *ctx);

/*
 * The panel lowers its refresh rate by itself when there are no new frames, and
 * returns to the full rate with the next one. TE keeps the rate of the mode.
 * The values are those of the vendor driver.
 */
static void komodo_set_refresh(struct mipi_dsi_device *dsi,
			       const struct komodo_mode *cm, bool vrr)
{
	unsigned int hz = drm_mode_vrefresh(&cm->mode);

	/*
	 * With a variable rate, the TE has 240 Hz, so that a frame waits for 4
	 * ms at most
	 */
	if (vrr) {
		km4_feat(dsi, 0xB9, 0x61);
		km4_feat(dsi, 0xB0, 0x00, 0x08, 0xB9);
		km4_feat(dsi, 0xB9, 0x0B, 0x9B, 0x00, 0x1F, 0x05, 0xAB, 0x00,
			 0x1F);
		km4_feat(dsi, 0xB0, 0x00, 0x01, 0xBD);
		km4_feat(dsi, 0xBD, 0x01);
		km4_feat(dsi, 0xBD, 0x21, 0x41);
		km4_feat(dsi, 0x60, 0x07);
		km4_feat(dsi, 0xF7, 0x0F);
		return;
	}

	/* TE: fixed while the DDIC may idle, changeable otherwise. */
	if (cm->idle_hz) {
		km4_feat(dsi, 0xB9, 0x51);
		km4_feat(dsi, 0xB0, 0x00, 0x08, 0xB9);
		km4_feat(dsi, 0xB9, 0x0B, 0x9A, 0x00, 0x1F, 0x0B, 0x9A, 0x00,
			 0x1F);
		km4_feat(dsi, 0xB0, 0x00, 0x02, 0xB9);
		km4_feat(dsi, 0xB9, hz == 60 ? 0x01 : 0x00);
	} else {
		km4_feat(dsi, 0xB9, 0x04);
		km4_feat(dsi, 0xB0, 0x00, 0x04, 0xB9);
		km4_feat(dsi, 0xB9, 0x0B, 0x9A, 0x00, 0x1F);
	}

	/* Early exit, so a frame after an idle step is not held up by it. */
	km4_feat(dsi, 0xB0, 0x00, 0x01, 0xBD);
	km4_feat(dsi, 0xBD, cm->idle_hz ? 0x01 : 0x81);

	if (!cm->idle_hz) {
		/* Manual: the DDIC scans at one rate and stays there. */
		km4_feat(dsi, 0xBD, 0x21);
		km4_feat(dsi, 0x60, hz == 120 ? 0x00 : 0x01);
		km4_feat(dsi, 0xF7, 0x0F);
		return;
	}

	/* Starting rate. */
	km4_feat(dsi, 0xB0, 0x00, 0x92, 0xBD);
	km4_feat(dsi, 0xBD, 0x00, hz == 60 ? 0x02 : 0x00);
	/* Target rate: 1 Hz, as low as it goes. */
	km4_feat(dsi, 0xB0, 0x00, 0x12, 0xBD);
	km4_feat(dsi, 0xBD, 0x00, 0x00, 0xEE);
	/* The ladder of intermediate rates. */
	km4_feat(dsi, 0xB0, 0x00, 0x9E, 0xBD);
	km4_feat(dsi, 0xBD, 0x00, 0x02, 0x00, 0x06, 0x00, 0x16);
	/* Which rungs of it this mode uses to reach the target. */
	km4_feat(dsi, 0xB0, 0x00, 0xAE, 0xBD);
	if (hz == 60)
		km4_feat(dsi, 0xBD, 0x01, 0x01, 0x03);
	else
		km4_feat(dsi, 0xBD, 0x00, 0x01, 0x03);
	/* Hand the rate over to the DDIC. */
	km4_feat(dsi, 0xBD, 0xA3);
	km4_feat(dsi, 0xF7, 0x0F);
}

/* All that depends on the mode but the resolution, for a panel that is on. */
static void komodo_set_features(struct mipi_dsi_device *dsi,
				const struct komodo_mode *km)
{
	/* unlock */
	km4_feat(dsi, 0xF0, 0x5A, 0x5A);
	/* HBM / IRC (flat default) */
	km4_feat(dsi, 0xB0, 0x02, 0x00, 0x92);
	km4_feat(dsi, 0x92, 0x00, 0x00, 0xFF, 0xD0);
	/* SP / burn-in settings */
	km4_feat(dsi, 0xB0, 0x02, 0xF3, 0x68);
	km4_feat(dsi, 0x68, 0x12, 0x16, 0x0B, 0x22, 0x23, 0x19);
	/* operating mode: HS */
	km4_feat(dsi, 0xF2, 0x01);
	km4_feat(dsi, 0x60, 0x00);
	/*
	 * The vendor driver only sets these two in a mode that is not used here
	 */
	km4_feat(dsi, 0xB0, 0x00, 0x10, 0xBD);
	km4_feat(dsi, 0xBD, 0x00);
	km4_feat(dsi, 0xB0, 0x00, 0x82, 0xBD);
	km4_feat(dsi, 0xBD, 0x00, 0x00, 0x00, 0x00);
	/* manual FI off */
	km4_feat(dsi, 0xB0, 0x00, 0x10, 0xBD);
	km4_feat(dsi, 0xBD, 0x00);
	km4_feat(dsi, 0xB0, 0x00, 0x82, 0xBD);
	km4_feat(dsi, 0xBD, 0x00, 0x00);
	km4_feat(dsi, 0xB0, 0x00, 0x80, 0xBD);
	km4_feat(dsi, 0xBD, 0x16);
	/* TSP sync */
	km4_feat(dsi, 0xB0, 0x00, 0x3C, 0xB9);
	km4_feat(dsi, 0xB9, 0x19, 0x09);
	km4_feat(dsi, 0xB0, 0x00, 0x05, 0xF2);
	km4_feat(dsi, 0xF2, 0xD0);
	km4_feat(dsi, 0xB0, 0x00, 0x41, 0xB9);
	km4_feat(dsi, 0xB9, 0x02);
	/* TE, early exit and the scan rate itself. */
	komodo_set_refresh(dsi, km, false);
	/* lock */
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);
}

/* Set the DSC parameters, the TE and the display on again for the new stream */
static int komodo_panel_enable(struct drm_panel *panel)
{
	struct komodo_panel *ctx = to_komodo_panel(panel);
	static const u8 dsc_en[] = { 0x9D, 0x01 };
	struct drm_dsc_picture_parameter_set pps;
	struct mipi_dsi_device *dsi = ctx->dsi;
	const struct drm_display_mode *mode;
	const struct komodo_mode *km;
	int ret;
	u16 xe;
	u16 ye;

	km = komodo_cur_mode(ctx);
	mode = &km->mode;
	xe = mode->hdisplay - 1;
	ye = mode->vdisplay - 1;

	/*
	 * The panel has just been reset. Set up DSC before leaving sleep mode.
	 */

	/* DSC: enable + PPS (vendor: 0x9D 0x01 + gs_dcs_write_dsc_config()) */
	mipi_dsi_dcs_write_buffer(dsi, dsc_en, sizeof(dsc_en));
	drm_dsc_pps_payload_pack(&pps, km->dsc);
	ret = mipi_dsi_picture_parameter_set(dsi, &pps);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to send DSC PPS: %d\n", ret);

	/* Leave the sleep mode and initialize the panel after its reset */
	km4_feat(dsi, MIPI_DCS_EXIT_SLEEP_MODE);
	msleep(120);
	km4_feat(dsi, MIPI_DCS_SET_TEAR_ON);
	km4_feat(dsi, 0x2A, 0x00, 0x00, xe >> 8, xe & 0xFF);	/* CASET */
	km4_feat(dsi, 0x2B, 0x00, 0x00, ye >> 8, ye & 0xFF);	/* PASET */
	km4_feat(dsi, 0xF0, 0x5A, 0x5A);			/* unlock */
	/* FFC 1368Mbps */
	km4_feat(dsi, 0xB0, 0x00, 0x36, 0xC5);
	km4_feat(dsi, 0xC5, 0x10, 0x10, 0x50, 0x05, 0x4D, 0x31, 0x40,
		 0x00, 0x40, 0x00, 0x40, 0x00, 0x4D, 0x31, 0x40, 0x00,
		 0x40, 0x00, 0x40, 0x00, 0x4D, 0x31, 0x40, 0x00, 0x40,
		 0x00, 0x40, 0x00, 0x4D, 0x31, 0x40, 0x00, 0x40, 0x00,
		 0x40, 0x00);
	/* OPEC enable */
	km4_feat(dsi, 0xB0, 0x00, 0x1D, 0x63);
	km4_feat(dsi, 0x63, 0x02, 0x18);
	/* PMIC FD off */
	km4_feat(dsi, 0xB0, 0x00, 0x13, 0xB1);
	km4_feat(dsi, 0xB1, 0x80);
	/* freq update */
	km4_feat(dsi, 0xF7, 0x0F);
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);			/* lock */

	/*
	 * Resolution / bit-depth config block (per-mode image + depth select)
	 */
	/* unlock */
	km4_feat(dsi, 0xF0, 0x5A, 0x5A);
	km4_feat(dsi, 0xC3, km->image_conf);			/* image size */
	km4_feat(dsi, 0xB0, 0x00, 0x01, 0xF2);
	km4_feat(dsi, 0xF2, km->depth_conf);			/* bit depth */
	/* lock */
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);

	komodo_set_features(dsi, km);

	/* Brightness control on; the backlight picks high brightness later. */
	ctx->hbm = false;
	km4_feat(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, KOMODO_WRCTRLD_BCTRL);

	mipi_dsi_dcs_set_display_on(dsi);

	scoped_guard(mutex, &ctx->lock) {
		ctx->enabled = true;
		ctx->fading = false;
		ctx->low_power = false;
		ctx->brightness = 0;
		if (km->low_power)
			komodo_enter_low_power(ctx);
	}

	return 0;
}

static int komodo_panel_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	struct komodo_panel *ctx = to_komodo_panel(panel);
	const struct drm_edid *drm_edid;
	unsigned int i;

	/* cache for cur_vrefresh() in enable() */
	ctx->connector = connector;

	drm_edid = drm_edid_alloc(komodo_edid, sizeof(komodo_edid));
	drm_edid_connector_update(connector, drm_edid);
	drm_edid_free(drm_edid);
	drm_connector_set_vrr_capable_property(connector, true);

	for (i = 0; i < ARRAY_SIZE(komodo_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev,
					  &komodo_modes[i].mode);
		if (!mode)
			return i ? i : -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = komodo_modes[0].mode.width_mm;
	connector->display_info.height_mm = komodo_modes[0].mode.height_mm;
	/* The DSC parameters are for 8 bits */
	connector->display_info.bpc = 8;

	return ARRAY_SIZE(komodo_modes);
}

/* The descriptor of a mode, or the preferred one if there is none. */
static const struct komodo_mode *
komodo_find_mode(const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(komodo_modes); i++)
		if (drm_mode_match(mode, &komodo_modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS |
				   DRM_MODE_MATCH_CLOCK))
			return &komodo_modes[i];

	return &komodo_modes[0];
}

/*
 * The same for the active mode, which is in the state of the connector while
 * the panel is on.
 */
static const struct komodo_mode *komodo_cur_mode(struct komodo_panel *ctx)
{
	struct drm_connector *conn = ctx->connector;

	if (!conn || !conn->state || !conn->state->crtc ||
	    !conn->state->crtc->state)
		return &komodo_modes[0];

	return komodo_find_mode(&conn->state->crtc->state->adjusted_mode);
}

static void komodo_apply_refresh(struct komodo_panel *ctx)
{
	const struct komodo_mode *km = komodo_cur_mode(ctx);
	struct mipi_dsi_device *dsi = ctx->dsi;
	bool vrr;

	vrr = ctx->connector->state->crtc->state->vrr_enabled &&
	      drm_mode_vrefresh(&km->mode) == KOMODO_MAX_HZ;

	km4_feat(dsi, 0xF0, 0x5A, 0x5A);			/* unlock */
	komodo_set_refresh(dsi, km, vrr);
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);			/* lock */
}

/* Scan at the full rate, whether there are frames or not. TE stays as it is. */
static void komodo_hold_refresh(struct komodo_panel *ctx)
{
	const struct komodo_mode *km = komodo_cur_mode(ctx);
	struct mipi_dsi_device *dsi = ctx->dsi;

	km4_feat(dsi, 0xF0, 0x5A, 0x5A);			/* unlock */
	km4_feat(dsi, 0xBD, 0x21);
	km4_feat(dsi, 0x60, drm_mode_vrefresh(&km->mode) == 120 ? 0x00 : 0x01);
	km4_feat(dsi, 0xF7, 0x0F);
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);			/* lock */
}

/* The levels above 3271 need the high brightness mode */
#define KOMODO_BRIGHTNESS_MAX		4095
#define KOMODO_BRIGHTNESS_DEFAULT	1300
#define KOMODO_BRIGHTNESS_NORMAL_MAX	3271
/* longer than any fade takes */
#define KOMODO_FADE_MS			600

/* what the low power state has to choose from, and up to where to take it */
static const struct {
	u16 max, level;
} komodo_lp_levels[] = {
	{ 240, 0x0b0 },		/* 2 nits */
	{ 686, 0x16d },		/* 10 nits */
	{ U16_MAX, 0x2f6 },	/* 50 nits */
};

static int komodo_write_control(struct komodo_panel *ctx)
{
	u8 val = KOMODO_WRCTRLD_BCTRL;

	if (ctx->hbm)
		val |= KOMODO_WRCTRLD_HBM;
	if (ctx->fading)
		val |= KOMODO_WRCTRLD_FADE;

	return km4_feat(ctx->dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, val);
}

/* Programs a level, and high brightness mode to go with it. */
static int komodo_write_level(struct komodo_panel *ctx, u16 brightness)
{
	bool hbm = brightness > KOMODO_BRIGHTNESS_NORMAL_MAX;
	unsigned int i = 0;
	int ret;

	if (ctx->low_power) {
		while (brightness > komodo_lp_levels[i].max)
			i++;
		if (brightness)
			brightness = komodo_lp_levels[i].level;
	} else if (hbm != ctx->hbm) {
		ctx->hbm = hbm;
		ret = komodo_write_control(ctx);
		if (ret < 0)
			return ret;
	}

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness);
}

/* The longest that the panel takes for a frame with the full rate held. */
#define KOMODO_LP_FRAME_US	33400

static void komodo_enter_low_power(struct komodo_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;

	/* without this, the change is seen */
	komodo_hold_refresh(ctx);
	fsleep(KOMODO_LP_FRAME_US);

	km4_feat(dsi, 0xF0, 0x5A, 0x5A);			/* unlock */
	km4_feat(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
		 KOMODO_WRCTRLD_BCTRL | KOMODO_WRCTRLD_LOW_POWER);
	km4_feat(dsi, 0xB9, 0x51);				/* TE: fixed */
	/* early exit */
	km4_feat(dsi, 0xB0, 0x00, 0xE8, 0xBD);
	km4_feat(dsi, 0xBD, 0x00);
	km4_feat(dsi, 0xB0, 0x00, 0x10, 0xBD);
	km4_feat(dsi, 0xBD, 0x22);
	km4_feat(dsi, 0xB0, 0x00, 0x82, 0xBD);
	km4_feat(dsi, 0xBD, 0x22, 0x22, 0x22, 0x22);
	km4_feat(dsi, 0xF7, 0x0F);
	/* go down to 1 Hz without frames */
	km4_feat(dsi, 0xB0, 0x00, 0x18, 0xBD);
	km4_feat(dsi, 0xBD, 0x04, 0x00, 0x74);
	km4_feat(dsi, 0xB0, 0x00, 0xB8, 0xBD);
	km4_feat(dsi, 0xBD, 0x00, 0x08);
	km4_feat(dsi, 0xB0, 0x00, 0xC8, 0xBD);
	km4_feat(dsi, 0xBD, 0x03);
	km4_feat(dsi, 0xBD, 0xA7);
	km4_feat(dsi, 0xF7, 0x0F);
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);			/* lock */

	ctx->low_power = true;
	ctx->hbm = false;
	ctx->fading = false;
	komodo_write_level(ctx, ctx->brightness);
}

static void komodo_leave_low_power(struct komodo_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;

	km4_feat(dsi, 0xF0, 0x5A, 0x5A);			/* unlock */
	km4_feat(dsi, 0xBD, 0x21);
	km4_feat(dsi, 0xB0, 0x00, 0x01, 0x60);
	km4_feat(dsi, 0x60, 0x00);
	km4_feat(dsi, 0xF7, 0x0F);
	km4_feat(dsi, 0xF0, 0xA5, 0xA5);			/* lock */

	/* well after the frame that this is in has been shown */
	fsleep(KOMODO_LP_FRAME_US + 5000);
	km4_feat(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, KOMODO_WRCTRLD_BCTRL);
	fsleep(KOMODO_LP_FRAME_US);

	ctx->low_power = false;
	komodo_set_features(dsi, komodo_cur_mode(ctx));
	komodo_write_level(ctx, ctx->brightness);
}

/* Only the refresh rate can change while the panel is on */
static void komodo_refresh_mode_set(struct drm_bridge *bridge,
				    const struct drm_display_mode *mode,
				    const struct drm_display_mode *adjusted)
{
	struct komodo_refresh *refresh =
		container_of(bridge, struct komodo_refresh, bridge);
	struct komodo_panel *ctx = refresh->ctx;

	const struct komodo_mode *km = komodo_find_mode(adjusted);

	/* the host wants to know this before it comes to enabling the panel */
	ctx->dsi->dsc = (struct drm_dsc_config *)km->dsc;

	guard(mutex)(&ctx->lock);

	if (!ctx->enabled)
		return;

	if (km->low_power) {
		if (!ctx->low_power)
			komodo_enter_low_power(ctx);
		return;
	}

	if (ctx->low_power)
		komodo_leave_low_power(ctx);

	/* a fade holds the old rate, and sets the new one when it is over */
	if (!ctx->fading)
		komodo_apply_refresh(ctx);
}

static const struct drm_bridge_funcs komodo_refresh_funcs = {
	.mode_set = komodo_refresh_mode_set,
};

static const struct drm_panel_funcs komodo_panel_funcs = {
	.prepare = komodo_panel_prepare,
	.unprepare = komodo_panel_noop,
	.enable = komodo_panel_enable,
	.disable = komodo_panel_disable,
	.get_modes = komodo_panel_get_modes,
};

static void komodo_fade_work(struct work_struct *work)
{
	struct komodo_panel *ctx = container_of(to_delayed_work(work),
						struct komodo_panel, fade_work);

	guard(mutex)(&ctx->lock);
	if (!ctx->enabled || !ctx->fading)
		return;

	ctx->fading = false;
	komodo_write_control(ctx);
	komodo_apply_refresh(ctx);
}

/*
 * The panel must not idle while it fades to another level. High brightness has
 * no fade, because it changes with the content.
 */
static int komodo_bl_update_status(struct backlight_device *bl)
{
	u16 brightness = backlight_get_brightness(bl);
	struct komodo_panel *ctx = bl_get_data(bl);
	bool hbm;
	int ret;

	hbm = brightness > KOMODO_BRIGHTNESS_NORMAL_MAX;

	guard(mutex)(&ctx->lock);

	if (ctx->enabled && !ctx->low_power && !ctx->fading &&
	    ctx->brightness && brightness && brightness != ctx->brightness &&
	    hbm == ctx->hbm) {
		ctx->fading = true;
		komodo_hold_refresh(ctx);
		ret = komodo_write_control(ctx);
		if (ret < 0)
			return ret;
	}

	ret = komodo_write_level(ctx, brightness);
	if (ret < 0)
		return ret;

	ctx->brightness = brightness;
	if (ctx->fading)
		mod_delayed_work(system_wq, &ctx->fade_work,
				 msecs_to_jiffies(KOMODO_FADE_MS));

	return 0;
}

static const struct backlight_ops komodo_bl_ops = {
	.update_status = komodo_bl_update_status,
};

static int komodo_panel_backlight_init(struct komodo_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = KOMODO_BRIGHTNESS_DEFAULT,
		.max_brightness = KOMODO_BRIGHTNESS_MAX,
		/*
		 * measured: the light goes with about the square of the level
		 */
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &komodo_bl_ops, &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);

	ctx->panel.backlight = bl;
	return 0;
}

static int komodo_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct komodo_refresh *refresh;
	struct komodo_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct komodo_panel, panel,
				   &komodo_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	/*
	 * Don't reset the panel before the first prepare, the bootloader left
	 * it on
	 */
	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* Bit rate of a lane, which the host needs for its PLL */
	dsi->hs_rate = 1368000000;
	/* publish the DSC config so the DSIM/DECON can program compression */
	dsi->dsc = (struct drm_dsc_config *)&komodo_wqhd_dsc;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	refresh = devm_drm_bridge_alloc(dev, struct komodo_refresh, bridge,
					&komodo_refresh_funcs);
	if (IS_ERR(refresh))
		return PTR_ERR(refresh);

	refresh->ctx = ctx;
	refresh->bridge.of_node = dev->of_node;
	ret = devm_drm_bridge_add(dev, &refresh->bridge);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &ctx->fade_work,
					   komodo_fade_work);
	if (ret)
		return ret;

	ret = komodo_panel_backlight_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret,
				     "failed to attach to DSI host\n");
	}

	return 0;
}

static void komodo_panel_remove(struct mipi_dsi_device *dsi)
{
	struct komodo_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id komodo_panel_of_match[] = {
	{ .compatible = "google,komodo-panel" },
	{ }
};
MODULE_DEVICE_TABLE(of, komodo_panel_of_match);

static struct mipi_dsi_driver komodo_panel_driver = {
	.probe = komodo_panel_probe,
	.remove = komodo_panel_remove,
	.driver = {
		.name = "panel-google-komodo",
		.of_match_table = komodo_panel_of_match,
	},
};
module_mipi_dsi_driver(komodo_panel_driver);

MODULE_DESCRIPTION("Google komodo (Pixel 9 Pro XL) boot-handoff panel driver");
MODULE_LICENSE("GPL");
