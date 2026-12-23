// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Google Pixel 9 (tokay) TK4C MIPI-DSI panel
 *
 * The command sequence and display parameters are derived from Google's
 * downstream panel-gs-tk4c driver.  Implemented: the normal 60/120 Hz modes,
 * seamless 60 <-> 120 Hz switching through a refresh bridge for the DSIM,
 * DCS brightness with high brightness mode (HBM), and an EDID that tells the
 * display core what the panel can do (primaries, HDR peak, refresh range).
 * The low-power (AOD) modes remain out of scope.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/cleanup.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * Mirror gs_panel: if the bootloader left the panel running (reset line high at
 * probe) and the DDIC still answers, leave it alone on the first enable instead
 * of resetting and re-initialising it. panel_google_tokay.handoff=0 forces the
 * full reset + init for A/B testing.
 */
static bool handoff = true;
module_param(handoff, bool, 0444);
MODULE_PARM_DESC(handoff, "Keep the bootloader's panel state on first enable (default on)");

/*
 * Whether to tell userspace that the refresh rate is variable. The TK4C is a
 * fixed 60/120 Hz panel (Google's driver has no variable or idle mode for it),
 * so this only changes how the display controller counts TE edges. Left off
 * unless you are testing it.
 */
static bool tokay_vrr;
module_param_named(vrr, tokay_vrr, bool, 0444);
MODULE_PARM_DESC(vrr, "advertise variable refresh rate (the panel has no hardware support)");

/* High brightness mode above the normal range; HDR highlights use it. */
static bool tokay_hbm = true;
module_param_named(hbm, tokay_hbm, bool, 0444);
MODULE_PARM_DESC(hbm, "use high brightness mode above the normal brightness range");

struct tokay_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct gpio_desc *reset_gpio;
	/*
	 * TK4C blanks with ALL_PIXELS_OFF rather than a brightness of zero, and
	 * that state latches: only ENTER_NORMAL_MODE or a panel reset leaves it.
	 */
	bool pixel_off;
	/* Reset line was already high at probe: panel running at boot. */
	bool boot_enabled;
	/* Serialises multi-command DSI sequences (enable, refresh, HBM, brightness). */
	struct mutex lock;
	/* Panel is on, for the refresh bridge and backlight to know. */
	bool enabled;
	/* High brightness mode is on. */
	bool hbm;
	/* Refresh rate the host last asked for (0 = not told yet). */
	unsigned int hz;
};

/* Production TK4C PPS configuration (DSC 1.2a, two 540-pixel slices). */
static const struct drm_dsc_config tokay_tk4c_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 540,
	.slice_height = 101,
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
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 2517,
	.nfl_bpg_offset = 246,
	.slice_bpg_offset = 258,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 540,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

static inline struct tokay_panel *to_tokay_panel(struct drm_panel *panel)
{
	return container_of(panel, struct tokay_panel, panel);
}

/*
 * Tracing: every action this driver takes (DSI command, GPIO edge, sleep, DRM
 * callback, mode, backlight write, probe step) logs one line prefixed "tk4c:".
 * Read it back with:  dmesg | grep tk4c:
 */
#define TK4C_LOG(dev, fmt, ...)	dev_info((dev), "tk4c: " fmt, ##__VA_ARGS__)
#define TK4C_ERR(dev, fmt, ...)	dev_err((dev), "tk4c: " fmt, ##__VA_ARGS__)

static const char *tk4c_opname(u8 op)
{
	switch (op) {
	case MIPI_DCS_ENTER_NORMAL_MODE:	return "ENTER_NORMAL_MODE";
	case 0x22:				return "ALL_PIXELS_OFF";
	case MIPI_DCS_SET_COLUMN_ADDRESS:	return "SET_COLUMN_ADDRESS";
	case MIPI_DCS_SET_PAGE_ADDRESS:		return "SET_PAGE_ADDRESS";
	case MIPI_DCS_SET_TEAR_ON:		return "SET_TEAR_ON";
	case MIPI_DCS_SET_DISPLAY_BRIGHTNESS:	return "SET_DISPLAY_BRIGHTNESS";
	case MIPI_DCS_WRITE_CONTROL_DISPLAY:	return "WRITE_CONTROL_DISPLAY";
	default:				return "vendor/other";
	}
}

/* One DCS/generic buffer write, with its opcode, bytes and result. */
static ssize_t tk4c_write(struct mipi_dsi_device *dsi, const u8 *buf, size_t len)
{
	ssize_t ret = mipi_dsi_dcs_write_buffer(dsi, buf, len);

	if (ret < 0)
		TK4C_ERR(&dsi->dev, "DCS write 0x%02x (%s) len %zu [%*ph] FAILED: %zd (HS/LP %s)\n",
			 buf[0], tk4c_opname(buf[0]), len, (int)len, buf, ret,
			 (dsi->mode_flags & MIPI_DSI_MODE_LPM) ? "LP" : "HS");
	else
		TK4C_LOG(&dsi->dev, "DCS write 0x%02x (%s) len %zu [%*ph] -> %zd (%s)\n",
			 buf[0], tk4c_opname(buf[0]), len, (int)len, buf, ret,
			 (dsi->mode_flags & MIPI_DSI_MODE_LPM) ? "LP" : "HS");

	return ret;
}

/* Log the result of one of the mipi_dsi_* helpers and pass it through. */
static int tk4c_log_ret(struct mipi_dsi_device *dsi, const char *what, int ret)
{
	if (ret < 0)
		TK4C_ERR(&dsi->dev, "%s FAILED: %d\n", what, ret);
	else
		TK4C_LOG(&dsi->dev, "%s -> %d\n", what, ret);

	return ret;
}

static void tk4c_msleep(struct mipi_dsi_device *dsi, unsigned int ms)
{
	TK4C_LOG(&dsi->dev, "sleep %u ms\n", ms);
	msleep(ms);
}

#define TOKAY_MODE(hz, flags)						\
	{								\
		.clock = (1080 + 32 + 12 + 16) *			\
			 (2424 + 8 + 2 + 16) * (hz) / 1000,		\
		.hdisplay = 1080,					\
		.hsync_start = 1080 + 32,				\
		.hsync_end = 1080 + 32 + 12,				\
		.htotal = 1080 + 32 + 12 + 16,				\
		.vdisplay = 2424,					\
		.vsync_start = 2424 + 8,				\
		.vsync_end = 2424 + 8 + 2,				\
		.vtotal = 2424 + 8 + 2 + 16,				\
		.width_mm = 65,						\
		.height_mm = 146,					\
		.type = DRM_MODE_TYPE_DRIVER | (flags),			\
	}

/* Keep 60 Hz preferred to match the bootloader-selected TK4C mode. */
/*
 * Which refresh rate to hand out as the preferred mode.  The vendor prefers 60
 * because that is what the bootloader leaves the panel in, but the two rates
 * take different paths through the DDIC's init -- the LTPS select at 0x83 and
 * the FFC tuning differ -- so being able to boot the other one without a
 * rebuild is worth a parameter.
 */
static int tokay_preferred_hz = 60;
module_param_named(preferred_hz, tokay_preferred_hz, int, 0444);
MODULE_PARM_DESC(preferred_hz, "preferred refresh rate, 60 or 120");

static const struct drm_display_mode tokay_modes[] = {
	TOKAY_MODE(60, 0),
	TOKAY_MODE(120, 0),
};

/*
 * A DSI panel has no EDID, and the display core looks there for what a display
 * can do. This one describes the TK4C: its native 1080x2424 timing, DCI-P3
 * primaries with a D65 white (replace them with measured values if you have
 * them -- the display core builds the BT.2020 -> panel matrix from these),
 * 60 to 120 Hz, and an HDR static metadata block. Peak luminance is the 1800
 * nits of the vendor's HBM range, the frame average the 1000 nits it reports,
 * both as the CTA-861 codes 165 and 138. Only SDR and PQ are claimed, and
 * BT.2020 RGB: the display controller converts those, and does not do HLG.
 */
static const u8 tokay_edid[256] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x1c, 0xec, 0x4b, 0x54, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x24, 0x01, 0x04, 0xa0, 0x07, 0x0f, 0x78,
	0x03, 0x0f, 0x91, 0xae, 0x52, 0x43, 0xb0, 0x26,
	0x0f, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x76, 0x41,
	0x38, 0x3c, 0x40, 0x78, 0x1a, 0x90, 0x20, 0x0c,
	0x82, 0x00, 0x41, 0x92, 0x00, 0x00, 0x00, 0x1e,
	0x00, 0x00, 0x00, 0xfc, 0x00, 0x50, 0x69, 0x78,
	0x65, 0x6c, 0x20, 0x39, 0x0a, 0x20, 0x20, 0x20,
	0x20, 0x20, 0x00, 0x00, 0x00, 0xfd, 0x08, 0x3c,
	0x78, 0x93, 0x27, 0x22, 0x01, 0x0a, 0x20, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xea,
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

static int tokay_report_power_mode(struct tokay_panel *ctx, const char *when);

static int tokay_panel_unprepare(struct drm_panel *panel)
{
	struct tokay_panel *ctx = to_tokay_panel(panel);

	TK4C_LOG(&ctx->dsi->dev, "unprepare: nothing to do (reset line and rails left as they are)\n");
	return 0;
}

static void tokay_reset_set(struct tokay_panel *ctx, int val, const char *what)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, val);
	TK4C_LOG(&ctx->dsi->dev, "reset line %s: drove %d, raw readback %d\n",
		 what, val, gpiod_get_raw_value_cansleep(ctx->reset_gpio));
}

/* Downstream TK4C reset timing: skip initial high, low 1 ms, high 1 ms. */
static void tokay_reset(struct tokay_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;

	if (!ctx->reset_gpio) {
		TK4C_LOG(dev, "reset: no reset gpio, skipping\n");
		return;
	}

	TK4C_LOG(dev, "reset: pulse start (low 1 ms, high 1 ms)\n");
	tokay_reset_set(ctx, 0, "assert");
	TK4C_LOG(dev, "sleep 1 ms (reset low)\n");
	usleep_range(1000, 1100);
	tokay_reset_set(ctx, 1, "release");
	TK4C_LOG(dev, "sleep 1 ms (reset high)\n");
	usleep_range(1000, 1100);
	TK4C_LOG(dev, "reset: pulse done\n");
}

static int __tokay_panel_prepare(struct drm_panel *panel)
{
	struct tokay_panel *ctx = to_tokay_panel(panel);

	TK4C_LOG(&ctx->dsi->dev, "prepare: reset-gpio %s, boot_enabled %d, handoff %d\n",
		 ctx->reset_gpio ? "yes" : "none", ctx->boot_enabled, handoff);

	if (ctx->boot_enabled && handoff) {
		/* Baseline: what the bootloader-initialised DDIC reports. */
		tokay_report_power_mode(ctx, "prepare (bootloader state)");
		return 0;
	}

	tokay_reset(ctx);

	return 0;
}

static int __tokay_panel_disable(struct drm_panel *panel)
{
	struct tokay_panel *ctx = to_tokay_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;

	guard(mutex)(&ctx->lock);
	ctx->enabled = false;
	ctx->hbm = false;

	tk4c_log_ret(dsi, "set_display_off", mipi_dsi_dcs_set_display_off(dsi));
	tk4c_msleep(dsi, 120);
	tk4c_log_ret(dsi, "enter_sleep_mode", mipi_dsi_dcs_enter_sleep_mode(dsi));

	return 0;
}

/*
 * ALL_PIXELS_OFF.  Not in the kernel's DCS list, which skips from
 * ENTER_INVERT_MODE (0x21) to SET_GAMMA_CURVE (0x26); the vendor driver sends
 * it as a raw 0x22 too.  MIPI_DCS_ENTER_NORMAL_MODE (0x13) is what leaves it.
 */
#define TK4C_DCS_ALL_PIXELS_OFF		0x22

#define tk4c_cmd(dsi, seq...)						\
	tk4c_write((dsi), (const u8[]){ seq }, sizeof((const u8[]){ seq }))

static int tokay_cur_vrefresh(struct tokay_panel *ctx)
{
	struct drm_connector *conn = ctx->connector;

	if (conn && conn->state && conn->state->crtc &&
	    conn->state->crtc->state)
		return drm_mode_vrefresh(&conn->state->crtc->state->adjusted_mode);

	dev_warn(&ctx->dsi->dev, "tk4c: no connector/crtc state yet, assuming 60 Hz\n");
	return 60;
}

/*
 * Read the DDIC's own view of its state (DCS 0x0A).  Everything else this
 * driver knows is inferred from writes, which DSI does not acknowledge -- so a
 * panel that is dark while the link and DECON look healthy cannot be told
 * apart from one that never came out of blanking.  This asks it directly.
 *
 * Diagnostic only: a controller without a read path returns an error, which is
 * logged and otherwise ignored.
 */
static int tokay_report_power_mode(struct tokay_panel *ctx, const char *when)
{
	struct device *dev = &ctx->dsi->dev;
	u8 mode = 0;
	int ret;

	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	if (ret < 0) {
		dev_info(dev, "%s: power mode unreadable (%d)\n", when, ret);
		return ret;
	}

	/*
	 * Only bit 2 has a constant in the DSI core, and the meaning of the
	 * rest moved between DCS revisions, so report the byte and decode the
	 * one bit that matters here.
	 */
	dev_info(dev, "%s: power mode 0x%02x: booster %d idle %d partial %d sleep-out %d normal %d display %d\n",
		 when, mode, !!(mode & BIT(7)), !!(mode & BIT(6)), !!(mode & BIT(5)),
		 !!(mode & BIT(4)), !!(mode & BIT(3)), !!(mode & BIT(2)));
	return 0;
}

/*
 * Which panel is actually fitted.
 *
 * Pixel 9 ships three different tokay panels -- tk4a, tk4b and tk4c -- each
 * with its own init sequence downstream, and the board's connector node lists
 * more than one of them. This driver knows only tk4c, so on a unit carrying
 * another DDIC every vendor-specific register below lands somewhere else,
 * which looks exactly like a healthy link driving a panel that never lights.
 * Nothing had ever checked.
 *
 * 0xD6 is the Samsung DDIC id. Downstream reads it from its *common* code
 * (gs_panel_read_slsi_ddic_id), not from any one panel's driver, so it is safe
 * to ask before knowing what we are talking to -- it just needs the level-2
 * key first. 0xDB is the build code; downstream does not read it over DCS at
 * all, it takes the value the bootloader passes in panel_extinfo, and 0xDB is
 * where the bootloader got it. tk4c's own init varies by the revision encoded
 * there and this driver implements only one of them.
 *
 * Diagnostic: everything here is logged and then ignored.
 */
static void tokay_report_ddic_id(struct tokay_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	u8 id[5] = { };
	u8 build = 0;
	int ret;

	tk4c_cmd(dsi, 0xF0, 0x5A, 0x5A);

	ret = mipi_dsi_dcs_read(dsi, 0xD6, id, sizeof(id));
	if (ret != (int)sizeof(id))
		dev_info(dev, "DDIC id unreadable (%d)\n", ret);
	else
		dev_info(dev, "DDIC id %*phN\n", (int)sizeof(id), id);

	ret = mipi_dsi_dcs_read(dsi, 0xDB, &build, sizeof(build));
	if (ret != (int)sizeof(build)) {
		dev_info(dev, "build code unreadable (%d)\n", ret);
	} else {
		/*
		 * tk4c's own decode. A different panel may lay the field out
		 * differently, so the raw byte is the thing to trust.
		 */
		u8 rev = ((build & 0xe0) >> 3) | ((build & 0x0c) >> 2);

		dev_info(dev, "build code 0x%02x (tk4c decode: rev %u)\n",
			 build, rev);
	}

	tk4c_cmd(dsi, 0xF0, 0xA5, 0xA5);
}

/* The vendor's tk4c_change_frequency(): 0x83 selects 60 (0x08) or 120 Hz (0x00). */
static void tokay_send_frequency(struct tokay_panel *ctx, unsigned int hz)
{
	struct mipi_dsi_device *dsi = ctx->dsi;

	TK4C_LOG(&dsi->dev, "frequency select (%u Hz -> 0x83 = 0x%02x)\n",
		 hz, hz == 60 ? 0x08 : 0x00);
	tk4c_cmd(dsi, 0xF0, 0x5A, 0x5A);
	tk4c_cmd(dsi, 0x83, hz == 60 ? 0x08 : 0x00);
	tk4c_cmd(dsi, 0xF7, 0x2F);
	tk4c_cmd(dsi, 0xF0, 0xA5, 0xA5);
}

/*
 * The vendor's tk4c_set_hbm_mode() with the IRC left on: FGZ is off in both
 * states, 0xBD selects the HBM configuration. HBM only changes what the
 * brightness levels above the normal range mean.
 */
static void tokay_set_hbm(struct tokay_panel *ctx, bool on)
{
	struct mipi_dsi_device *dsi = ctx->dsi;

	TK4C_LOG(&dsi->dev, "hbm %s\n", on ? "on" : "off");
	tk4c_cmd(dsi, 0xF0, 0x5A, 0x5A);
	tk4c_cmd(dsi, 0xB0, 0x00, 0x61, 0x68);
	tk4c_cmd(dsi, 0x68, 0xB0, 0x2C, 0x6A, 0x80, 0x00, 0x00, 0x00, 0x00);
	tk4c_cmd(dsi, 0xB0, 0x00, 0x01, 0xBD);
	tk4c_cmd(dsi, 0xBD, on ? 0x80 : 0x81);
	tk4c_cmd(dsi, 0xB0, 0x00, 0x2E, 0xBD);
	tk4c_cmd(dsi, 0xBD, 0x00, on ? 0x01 : 0x02);
	tk4c_cmd(dsi, 0xF7, 0x2F);
	tk4c_cmd(dsi, 0xF0, 0xA5, 0xA5);
	ctx->hbm = on;
}

static int __tokay_panel_enable(struct drm_panel *panel)
{
	struct tokay_panel *ctx = to_tokay_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct drm_dsc_picture_parameter_set pps;
	int ret, hz;

	guard(mutex)(&ctx->lock);

	/* the refresh bridge hears of the rate first; the connector state is the fallback */
	hz = ctx->hz ?: tokay_cur_vrefresh(ctx);
	TK4C_LOG(&dsi->dev, "enable: %d Hz, handoff %d, boot_enabled %d, pixel_off %d\n",
		 hz, handoff, ctx->boot_enabled, ctx->pixel_off);

	if (ctx->boot_enabled && handoff) {
		ctx->boot_enabled = false;	/* first enable only */

		if (!tokay_report_power_mode(ctx, "enable (handoff check)")) {
			/*
			 * DDIC answered: keep the bootloader's state, as
			 * gs_panel does. Only undo a latched ALL_PIXELS_OFF.
			 */
			tokay_report_ddic_id(ctx);
			tk4c_cmd(dsi, MIPI_DCS_ENTER_NORMAL_MODE);
			ctx->pixel_off = false;
			ctx->hbm = false;
			/* the bootloader's rate need not be the one asked for */
			tokay_send_frequency(ctx, hz);
			ctx->enabled = true;
			TK4C_LOG(&dsi->dev, "handoff: kept bootloader panel state, skipped reset and init\n");
			return 0;
		}

		dev_warn(&dsi->dev, "tk4c: handoff: DDIC not answering, falling back to reset + full init\n");
		tokay_reset(ctx);
	}

	TK4C_LOG(&dsi->dev, "enable: full init start\n");

	/* bring-up: sleep-out sent in HS is ignored; try LP */
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = tk4c_log_ret(dsi, "exit_sleep_mode (LP)", mipi_dsi_dcs_exit_sleep_mode(dsi));
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (ret < 0)
		return ret;
	tk4c_msleep(dsi, 120);

	/*
	 * Identify the panel before any tk4c-specific register goes out, so a
	 * mismatched DDIC is named rather than guessed at. It has to come after
	 * sleep-out: a read as the first command after the reset pulse gets no
	 * answer and the DSIM never recovers from that BTA.
	 */
	TK4C_LOG(&dsi->dev, "enable: step DDIC id read\n");
	tokay_report_ddic_id(ctx);

	/*
	 * The bootloader blanks this panel with ALL_PIXELS_OFF, and that state
	 * survives sleep-out: the DDIC keeps running and keeps raising TE, so
	 * the link and DECON's trigger look healthy while the panel emits
	 * nothing whatever is scanned out to it.  Take it out of that state
	 * before anything else; it is a no-op if we were never in it.
	 */
	tk4c_cmd(dsi, MIPI_DCS_ENTER_NORMAL_MODE);
	ctx->pixel_off = false;
	TK4C_LOG(&dsi->dev, "enable: pixel_off cleared\n");

	/* TK4C normal-mode init, retaining MTP-programmed TE/FGZ values. */
	TK4C_LOG(&dsi->dev, "enable: step TE on + address window\n");
	tk4c_cmd(dsi, MIPI_DCS_SET_TEAR_ON);
	tk4c_cmd(dsi, MIPI_DCS_SET_COLUMN_ADDRESS,
		 0x00, 0x00, 0x04, 0x37);
	tk4c_cmd(dsi, MIPI_DCS_SET_PAGE_ADDRESS,
		 0x00, 0x00, 0x09, 0x77);

	/* FFC-off setup for the 756 Mbps link. */
	TK4C_LOG(&dsi->dev, "enable: step FFC setup\n");
	tk4c_cmd(dsi, 0xF0, 0x5A, 0x5A);
	tk4c_cmd(dsi, 0xFC, 0x5A, 0x5A);
	tk4c_cmd(dsi, 0xB0, 0x00, 0x3A, 0xC5);
	tk4c_cmd(dsi, 0xC5, 0x6C, 0x5C);
	tk4c_cmd(dsi, 0xB0, 0x00, 0x36, 0xC5);
	tk4c_cmd(dsi, 0xC5, 0x10);
	tk4c_cmd(dsi, 0xF0, 0xA5, 0xA5);
	tk4c_cmd(dsi, 0xFC, 0xA5, 0xA5);

	/* Select 60 or 120 Hz and latch the LTPS update. */
	TK4C_LOG(&dsi->dev, "enable: step frequency select\n");
	tokay_send_frequency(ctx, hz);

	TK4C_LOG(&dsi->dev, "enable: step DSC (%ux%u, %u slices, bpp %u)\n",
		 tokay_tk4c_dsc.pic_width, tokay_tk4c_dsc.pic_height,
		 tokay_tk4c_dsc.slice_count, tokay_tk4c_dsc.bits_per_pixel >> 4);
	ret = tk4c_log_ret(dsi, "compression_mode(DSC on)", mipi_dsi_compression_mode(dsi, true));

	drm_dsc_pps_payload_pack(&pps, &tokay_tk4c_dsc);
	print_hex_dump(KERN_INFO, "tk4c: PPS payload: ", DUMP_PREFIX_OFFSET, 16, 1,
		       &pps, sizeof(pps), false);
	ret = tk4c_log_ret(dsi, "picture_parameter_set(PPS)", mipi_dsi_picture_parameter_set(dsi, &pps));

	TK4C_LOG(&dsi->dev, "enable: step DSC enable, wrctrld, display on\n");
	tk4c_cmd(dsi, 0x9D, 0x01);
	tk4c_cmd(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);

	ret = tk4c_log_ret(dsi, "set_display_on", mipi_dsi_dcs_set_display_on(dsi));
	if (ret < 0)
		return ret;

	tokay_report_power_mode(ctx, "after display-on");
	ctx->hbm = false;
	ctx->enabled = true;
	TK4C_LOG(&dsi->dev, "enable: full init done\n");

	return 0;
}

static int tokay_panel_get_modes(struct drm_panel *panel,
				 struct drm_connector *connector)
{
	struct tokay_panel *ctx = to_tokay_panel(panel);
	const struct drm_edid *drm_edid;
	unsigned int i;

	ctx->connector = connector;

	drm_edid = drm_edid_alloc(tokay_edid, sizeof(tokay_edid));
	drm_edid_connector_update(connector, drm_edid);
	drm_edid_free(drm_edid);
	/* a no-op unless the DSIM found our refresh bridge and attached the property */
	drm_connector_set_vrr_capable_property(connector, tokay_vrr);

	for (i = 0; i < ARRAY_SIZE(tokay_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &tokay_modes[i]);
		if (!mode)
			return i ? i : -ENOMEM;

		if (drm_mode_vrefresh(mode) == tokay_preferred_hz)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		TK4C_LOG(&ctx->dsi->dev, "get_modes: added %s (%d Hz, clock %d kHz)%s\n",
			 mode->name, drm_mode_vrefresh(mode), mode->clock,
			 (mode->type & DRM_MODE_TYPE_PREFERRED) ? " [preferred]" : "");
	}

	connector->display_info.bpc = 8;
	connector->display_info.width_mm = tokay_modes[0].width_mm;
	connector->display_info.height_mm = tokay_modes[0].height_mm;

	TK4C_LOG(&ctx->dsi->dev,
		 "get_modes: %zu modes, bpc 8, %ux%u mm, preferred_hz %d, edid %s, vrr %d, range %u-%u Hz, hdr peak code %u\n",
		 ARRAY_SIZE(tokay_modes), connector->display_info.width_mm,
		 connector->display_info.height_mm, tokay_preferred_hz,
		 connector->edid_blob_ptr ? "set" : "none", tokay_vrr,
		 connector->display_info.monitor_range.min_vfreq,
		 connector->display_info.monitor_range.max_vfreq,
		 connector->display_info.hdr_sink_metadata.hdmi_type1.max_cll);

	return ARRAY_SIZE(tokay_modes);
}

/* Entry/exit trace with return code and elapsed time for each DRM callback. */
#define TOKAY_TRACED(name)							\
static int name(struct drm_panel *panel)					\
{										\
	struct tokay_panel *ctx = to_tokay_panel(panel);			\
	ktime_t t0 = ktime_get();						\
	int ret;								\
										\
	TK4C_LOG(&ctx->dsi->dev, #name ": begin\n");				\
	ret = __##name(panel);							\
	TK4C_LOG(&ctx->dsi->dev, #name ": end ret %d (%lld us)\n", ret,		\
		 ktime_us_delta(ktime_get(), t0));				\
	return ret;								\
}

TOKAY_TRACED(tokay_panel_prepare)
TOKAY_TRACED(tokay_panel_enable)
TOKAY_TRACED(tokay_panel_disable)

/* For the DSIM to find by our node, and change the refresh rate through. */
struct tokay_refresh {
	struct drm_bridge bridge;
	struct tokay_panel *ctx;
};

/*
 * With the panel on, only the refresh rate is new: send it and be done, no
 * modeset. With it off, remember it for enable() to use.
 */
static void tokay_refresh_mode_set(struct drm_bridge *bridge,
				   const struct drm_display_mode *mode,
				   const struct drm_display_mode *adjusted)
{
	struct tokay_refresh *refresh =
		container_of(bridge, struct tokay_refresh, bridge);
	struct tokay_panel *ctx = refresh->ctx;
	unsigned int hz = drm_mode_vrefresh(adjusted);

	guard(mutex)(&ctx->lock);

	if (hz != 60 && hz != 120) {
		dev_warn(&ctx->dsi->dev, "tk4c: refresh bridge: ignoring %u Hz\n", hz);
		return;
	}

	ctx->hz = hz;
	TK4C_LOG(&ctx->dsi->dev, "refresh bridge: mode_set %u Hz (panel %s)\n", hz,
		 ctx->enabled ? "on, switching live" : "off, enable() will apply it");

	if (ctx->enabled)
		tokay_send_frequency(ctx, hz);
}

static const struct drm_bridge_funcs tokay_refresh_funcs = {
	.mode_set = tokay_refresh_mode_set,
};

static const struct drm_panel_funcs tokay_panel_funcs = {
	.prepare = tokay_panel_prepare,
	.unprepare = tokay_panel_unprepare,
	.enable = tokay_panel_enable,
	.disable = tokay_panel_disable,
	.get_modes = tokay_panel_get_modes,
};

#define TOKAY_BRIGHTNESS_MAX		4095
#define TOKAY_BRIGHTNESS_DEFAULT	1290
/* Up to here the panel gives 1200 nits; the levels above are its HBM, to 1800. */
#define TOKAY_BRIGHTNESS_NORMAL_MAX	3427

static int __tokay_bl_update_status(struct backlight_device *bl)
{
	struct tokay_panel *ctx = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	/*
	 * Blank with ALL_PIXELS_OFF instead of a brightness of zero, as the
	 * vendor driver does, and take the panel back out of it on the way up --
	 * the state latches, so writing a non-zero brightness while in it would
	 * leave the panel dark with nothing to say why.
	 */
	if (!brightness) {
		if (!ctx->pixel_off) {
			TK4C_LOG(&ctx->dsi->dev, "backlight: brightness 0 -> blank with ALL_PIXELS_OFF\n");
			tk4c_cmd(ctx->dsi, TK4C_DCS_ALL_PIXELS_OFF);
			ctx->pixel_off = true;
		}
		return 0;
	}

	if (ctx->pixel_off) {
		TK4C_LOG(&ctx->dsi->dev, "backlight: leaving ALL_PIXELS_OFF with ENTER_NORMAL_MODE\n");
		tk4c_cmd(ctx->dsi, MIPI_DCS_ENTER_NORMAL_MODE);
		ctx->pixel_off = false;
	}

	/* HBM on before the levels that need it, off after they are gone */
	if (tokay_hbm && ctx->enabled && !ctx->hbm &&
	    brightness > TOKAY_BRIGHTNESS_NORMAL_MAX)
		tokay_set_hbm(ctx, true);

	ret = tk4c_log_ret(ctx->dsi, "set_display_brightness_large",
			   mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness));

	if (ctx->enabled && ctx->hbm && brightness <= TOKAY_BRIGHTNESS_NORMAL_MAX)
		tokay_set_hbm(ctx, false);

	return ret;
}

static int tokay_bl_update_status(struct backlight_device *bl)
{
	struct tokay_panel *ctx = bl_get_data(bl);
	int ret;

	guard(mutex)(&ctx->lock);

	TK4C_LOG(&ctx->dsi->dev, "backlight: update_status brightness %u pixel_off %d\n",
		 backlight_get_brightness(bl), ctx->pixel_off);
	ret = __tokay_bl_update_status(bl);
	TK4C_LOG(&ctx->dsi->dev, "backlight: update_status ret %d pixel_off %d\n",
		 ret, ctx->pixel_off);

	return ret;
}

static const struct backlight_ops tokay_bl_ops = {
	.update_status = tokay_bl_update_status,
};

static int tokay_panel_backlight_init(struct tokay_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = TOKAY_BRIGHTNESS_DEFAULT,
		.max_brightness = tokay_hbm ? TOKAY_BRIGHTNESS_MAX :
						TOKAY_BRIGHTNESS_NORMAL_MAX,
	};
	struct backlight_device *bl;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &tokay_bl_ops, &props);
	if (IS_ERR(bl)) {
		TK4C_ERR(dev, "backlight register FAILED: %ld\n", PTR_ERR(bl));
		return PTR_ERR(bl);
	}

	ctx->panel.backlight = bl;
	TK4C_LOG(dev, "backlight registered (max %d, default %d)\n",
		 TOKAY_BRIGHTNESS_MAX, TOKAY_BRIGHTNESS_DEFAULT);
	return 0;
}

static int tokay_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct tokay_refresh *refresh;
	struct tokay_panel *ctx;
	int ret;

	TK4C_LOG(dev, "probe: begin (preferred_hz %d, handoff %d)\n",
		 tokay_preferred_hz, handoff);

	ctx = devm_drm_panel_alloc(dev, struct tokay_panel, panel,
				   &tokay_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	TK4C_LOG(dev, "probe: drm_panel allocated\n");

	/* GPIOD_ASIS: sample what the bootloader left before we drive anything. */
	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");
	if (ctx->reset_gpio) {
		ctx->boot_enabled =
			gpiod_get_raw_value_cansleep(ctx->reset_gpio) > 0;
		gpiod_direction_output_raw(ctx->reset_gpio, ctx->boot_enabled);
		TK4C_LOG(dev, "reset line %s at probe (panel %s at boot)\n",
			 ctx->boot_enabled ? "high" : "low",
			 ctx->boot_enabled ? "enabled" : "not enabled");
	}

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->hs_rate = 756000000;
	dsi->dsc = (struct drm_dsc_config *)&tokay_tk4c_dsc;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;
	TK4C_LOG(dev, "probe: dsi lanes %u, format %d, hs_rate %lu Hz, mode_flags 0x%lx, dsc %s\n",
		 dsi->lanes, dsi->format, dsi->hs_rate, dsi->mode_flags,
		 dsi->dsc ? "set" : "none");

	ctx->panel.prepare_prev_first = true;

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	/* the DSIM looks for this by our node when it attaches us */
	refresh = devm_drm_bridge_alloc(dev, struct tokay_refresh, bridge,
					&tokay_refresh_funcs);
	if (IS_ERR(refresh))
		return PTR_ERR(refresh);

	refresh->ctx = ctx;
	refresh->bridge.of_node = dev->of_node;
	ret = devm_drm_bridge_add(dev, &refresh->bridge);
	if (ret)
		return ret;
	TK4C_LOG(dev, "probe: refresh bridge registered\n");

	ret = tokay_panel_backlight_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register backlight\n");

	drm_panel_add(&ctx->panel);
	TK4C_LOG(dev, "probe: drm_panel_add done\n");

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}
	TK4C_LOG(dev, "probe: attached to DSI host, done\n");

	return 0;
}

static void tokay_panel_remove(struct mipi_dsi_device *dsi)
{
	struct tokay_panel *ctx = mipi_dsi_get_drvdata(dsi);

	TK4C_LOG(&dsi->dev, "remove: detach and drm_panel_remove\n");
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id tokay_panel_of_match[] = {
	{ .compatible = "google,gs-tk4c" },
	{ }
};
MODULE_DEVICE_TABLE(of, tokay_panel_of_match);

static struct mipi_dsi_driver tokay_panel_driver = {
	.probe = tokay_panel_probe,
	.remove = tokay_panel_remove,
	.driver = {
		.name = "panel-google-tokay-tk4c",
		.of_match_table = tokay_panel_of_match,
	},
};
module_mipi_dsi_driver(tokay_panel_driver);

MODULE_DESCRIPTION("Google Tokay TK4C MIPI-DSI panel driver");
MODULE_LICENSE("GPL");
